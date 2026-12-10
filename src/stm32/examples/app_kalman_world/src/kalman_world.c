/*
 * kalman_world.c — World-frame Frontnet Kalman filter STM32 companion app.
 *
 * 1. Sends NanoCockpit-compatible !STA (state_msg_t + CRC32, 40 B) over UART1
 *    to the AI-deck GAP8 at 50 Hz (115200 bps).
 * 2. Receives 16 B filtered world pose (x, y, z, phi) from the laptop server
 *    over Crazyradio CRTP AppChannel.
 * 3. Two-stage flight FSM:
 *      - kfWorld.fly (0->1): takeoff & hold locked world point (hoverX, hoverY,
 *        hoverZ, hoverYaw) in ST_HOVER; (1->0): smooth vertical land.
 *      - frontnet.enable_control (0->1 while hovering): switch to ST_TRACK
 *        (Frontnet Option A world-frame target + clamped world velocity,
 *        velMax = 0.25 m/s, yawMax = 25 deg/s, fixed hoverZ); (1->0): pause
 *        tracking and hold current point in ST_HOVER.
 *      - kfWorld.estop (1): immediate motor cut (ST_STOP).
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "app_channel.h"
#include "commander.h"
#include "crc32.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "uart1.h"
#include "usec_time.h"

#define DEBUG_MODULE "KFWORLD"

#define LOOP_MS               20      /* 50 Hz */
#define DT                    (LOOP_MS / 1000.0f)
#define UART_GAP8_BAUDRATE    115200
#define UART_STATE_MSG_HEADER "!STA"

#define STALE_MS              750     /* Frontnet FRONTNET_INFERENCE_TIMEOUT */
#define TAKEOFF_RATE          0.40f   /* m/s */
#define LAND_RATE             0.40f   /* m/s */
#define LAND_CUT_Z            0.12f   /* m */
#define STOP_CYCLES           25      /* 0.5 s */

#define TRACK_PRIORITY        COMMANDER_PRIORITY_EXTRX

#define PI_F                  3.14159265358979323846f
#define DEG2RAD               (PI_F / 180.0f)
#define RAD2DEG               (180.0f / PI_F)

/* Matches src/gap/lib/uart_protocol.h :: state_msg_t (32 bytes) */
typedef struct {
  uint32_t timestamp; /* STM32 FreeRTOS ticks [ms] */
  int16_t  x;         /* position [mm]             */
  int16_t  y;
  int16_t  z;
  int16_t  vx;        /* velocity [mm/s]           */
  int16_t  vy;
  int16_t  vz;
  int16_t  ax;        /* acceleration [mm/s^2]     */
  int16_t  ay;
  int16_t  az;
  int32_t  quat;      /* compressed quaternion     */
  int16_t  rateRoll;  /* angular velocity [mrad/s] */
  int16_t  ratePitch;
  int16_t  rateYaw;
} __attribute__((packed)) state_msg_t;

typedef struct {
  char        header[4]; /* "!STA" */
  state_msg_t state;
  uint32_t    checksum;  /* CRC32 over header + state (36 bytes) */
} __attribute__((packed)) sta_uart_packet_t;

/* 16-byte / 20-byte stamped filtered world pose received over Crazyradio AppChannel */
typedef struct {
  float x;
  float y;
  float z;
  float phi;
} __attribute__((packed)) filtered_pose_t;

typedef struct {
  float    x;
  float    y;
  float    z;
  float    phi;
  uint32_t src_ts_ms;
} __attribute__((packed)) filtered_pose_stamped_t;

_Static_assert(sizeof(state_msg_t) == 32, "state_msg_t must be 32 bytes");
_Static_assert(sizeof(sta_uart_packet_t) == 40, "sta_uart_packet_t must be 40 bytes");
_Static_assert(sizeof(filtered_pose_t) == 16, "filtered_pose_t must be 16 bytes");
_Static_assert(sizeof(filtered_pose_stamped_t) == 20, "filtered_pose_stamped_t must be 20 bytes");

/* Placed in 4-byte aligned DMA-reachable SRAM (not task stack / CCM) */
static sta_uart_packet_t txPacket __attribute__((aligned(4)));

/* Params */
static uint8_t fly           = 0;      /* kfWorld.fly: 0->1 takeoff & hover, 1->0 land           */
static uint8_t enableControl = 0;      /* frontnet.enable_control: 0->1 track, 1->0 hover        */
static uint8_t estop         = 0;      /* kfWorld.estop: 1 -> immediate motor stop               */

static float   hoverZ        = 0.80f;  /* fixed hover altitude [m]                               */
static float   desiredDist   = 1.50f;  /* standoff distance in front of subject [m]              */
static float   tauLin        = 1.00f;  /* Frontnet linear time constant eta [s]                  */
static float   tauAng        = 0.50f;  /* Frontnet yaw time constant rotation_tau [s]            */
static float   velMax        = 0.25f;  /* horizontal speed clamp [m/s] (same as app_trackmin)    */
static float   yawMax        = 25.0f;  /* yaw rate clamp [deg/s] (same as app_trackmin)          */

/* Logs */
static uint8_t  lState   = 0;
static uint8_t  lFresh   = 0;
static float    lFiltX   = 0.0f;
static float    lFiltY   = 0.0f;
static float    lFiltZ   = 0.0f;
static float    lFiltPhi = 0.0f;
static float    lVx      = 0.0f;
static float    lVy      = 0.0f;
static float    lYawCmd  = 0.0f;
static float    lZTgt    = 0.0f;
static uint32_t lRxCnt   = 0;
static uint32_t lTxCnt   = 0;
static uint16_t lRttMs   = 0;
static uint16_t lCmdUs   = 0;
static uint32_t lEchoTs  = 0;

enum { ST_IDLE = 0, ST_TAKEOFF, ST_HOVER, ST_TRACK, ST_LAND, ST_STOP };

static float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

static float normalizeAngle(float alpha)
{
  alpha = fmodf(alpha, 2.0f * PI_F);
  if (alpha > PI_F) {
    alpha -= 2.0f * PI_F;
  } else if (alpha < -PI_F) {
    alpha += 2.0f * PI_F;
  }
  return alpha;
}

static void sendHoverSetpoint(float xAbs, float yAbs, float zAbs, float yawDeg)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));

  sp.mode.x   = modeAbs; sp.position.x   = xAbs;
  sp.mode.y   = modeAbs; sp.position.y   = yAbs;
  sp.mode.z   = modeAbs; sp.position.z   = zAbs;
  sp.mode.yaw = modeAbs; sp.attitude.yaw = yawDeg;

  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

static void sendWorldSetpoint(float vx, float vy, float yawRateDps, float zAbs)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));

  sp.velocity_body = false;               /* world (cf/odom) frame */
  sp.mode.x   = modeVelocity; sp.velocity.x       = vx;
  sp.mode.y   = modeVelocity; sp.velocity.y       = vy;
  sp.mode.z   = modeAbs;      sp.position.z       = zAbs;
  sp.mode.yaw = modeVelocity; sp.attitudeRate.yaw = yawRateDps;

  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

static void sendStop(void)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

void appMain(void)
{
  DEBUG_PRINT("kfWorld: 50Hz !STA TX + 16B AppChannel RX + hover-first Frontnet ctrl\n");

  if (!uart1Test()) {
    uart1Init(UART_GAP8_BAUDRATE);
  }

  const logVarId_t idX         = logGetVarId("stateEstimateZ", "x");
  const logVarId_t idY         = logGetVarId("stateEstimateZ", "y");
  const logVarId_t idZ         = logGetVarId("stateEstimateZ", "z");
  const logVarId_t idVx        = logGetVarId("stateEstimateZ", "vx");
  const logVarId_t idVy        = logGetVarId("stateEstimateZ", "vy");
  const logVarId_t idVz        = logGetVarId("stateEstimateZ", "vz");
  const logVarId_t idAx        = logGetVarId("stateEstimateZ", "ax");
  const logVarId_t idAy        = logGetVarId("stateEstimateZ", "ay");
  const logVarId_t idAz        = logGetVarId("stateEstimateZ", "az");
  const logVarId_t idQuat      = logGetVarId("stateEstimateZ", "quat");
  const logVarId_t idRateRoll  = logGetVarId("stateEstimateZ", "rateRoll");
  const logVarId_t idRatePitch = logGetVarId("stateEstimateZ", "ratePitch");
  const logVarId_t idRateYaw   = logGetVarId("stateEstimateZ", "rateYaw");

  const logVarId_t idEstX      = logGetVarId("stateEstimate", "x");
  const logVarId_t idEstY      = logGetVarId("stateEstimate", "y");
  const logVarId_t idEstZ      = logGetVarId("stateEstimate", "z");
  const logVarId_t idEstYaw    = logGetVarId("stateEstimate", "yaw");

  memcpy(txPacket.header, UART_STATE_MSG_HEADER, sizeof(txPacket.header));

  uint8_t  rxBuf[APPCHANNEL_MTU];
  bool     hasRx     = false;
  uint32_t rxTick    = 0;
  float    hoverX    = 0.0f;
  float    hoverY    = 0.0f;
  float    hoverYaw  = 0.0f;
  float    zTgt      = 0.0f;
  int      state     = ST_IDLE;
  int      stopCount = 0;

  TickType_t wake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&wake, M2T(LOOP_MS));
    const uint32_t now = (uint32_t)xTaskGetTickCount();

    /* ---- 1. Forward STM32 !STA to GAP8 over UART1 at 50 Hz ---- */
    taskENTER_CRITICAL();
    txPacket.state.timestamp = now;
    txPacket.state.x         = (int16_t)logGetInt(idX);
    txPacket.state.y         = (int16_t)logGetInt(idY);
    txPacket.state.z         = (int16_t)logGetInt(idZ);
    txPacket.state.vx        = (int16_t)logGetInt(idVx);
    txPacket.state.vy        = (int16_t)logGetInt(idVy);
    txPacket.state.vz        = (int16_t)logGetInt(idVz);
    txPacket.state.ax        = (int16_t)logGetInt(idAx);
    txPacket.state.ay        = (int16_t)logGetInt(idAy);
    txPacket.state.az        = (int16_t)logGetInt(idAz);
    txPacket.state.quat      = (int32_t)logGetUint(idQuat);
    txPacket.state.rateRoll  = (int16_t)logGetInt(idRateRoll);
    txPacket.state.ratePitch = (int16_t)logGetInt(idRatePitch);
    txPacket.state.rateYaw   = (int16_t)logGetInt(idRateYaw);
    taskEXIT_CRITICAL();

    txPacket.checksum = crc32CalculateBuffer(
      &txPacket,
      sizeof(txPacket.header) + sizeof(txPacket.state)
    );

    uart1SendDmaIfAvailable(sizeof(txPacket), (uint8_t *)&txPacket);
    lTxCnt++;

    /* ---- 2. Drain 16 B / 20 B stamped filtered world pose packets over AppChannel ---- */
    bool     gotStampedRx = false;
    uint32_t echoTsMs     = 0;
    size_t   rxLen;
    while ((rxLen = appchannelReceiveDataPacket(rxBuf, sizeof(rxBuf), 0)) > 0) {
      if (rxLen == sizeof(filtered_pose_stamped_t)) {
        filtered_pose_stamped_t pose;
        memcpy(&pose, rxBuf, sizeof(pose));
        lFiltX       = pose.x;
        lFiltY       = pose.y;
        lFiltZ       = pose.z;
        lFiltPhi     = pose.phi;
        rxTick       = now;
        hasRx        = true;
        echoTsMs     = pose.src_ts_ms;
        gotStampedRx = (pose.src_ts_ms != 0);
        lRxCnt++;
      } else if (rxLen == sizeof(filtered_pose_t)) {
        filtered_pose_t pose;
        memcpy(&pose, rxBuf, sizeof(pose));
        lFiltX   = pose.x;
        lFiltY   = pose.y;
        lFiltZ   = pose.z;
        lFiltPhi = pose.phi;
        rxTick   = now;
        hasRx    = true;
        lRxCnt++;
      }
    }

    const bool fresh = hasRx && ((now - rxTick) < M2T(STALE_MS));
    lFresh = fresh ? 1 : 0;

    /* ---- 3. Frontnet world-frame target + velocity control (Option A) ---- */
    const float droneX      = logGetFloat(idEstX);
    const float droneY      = logGetFloat(idEstY);
    const float droneZ      = logGetFloat(idEstZ);
    const float droneYawDeg = logGetFloat(idEstYaw);
    const float droneYawRad = droneYawDeg * DEG2RAD;

    float vx = 0.0f, vy = 0.0f, yawCmd = 0.0f;
    if (fresh) {
      const uint64_t tCmd0 = usecTimestamp();
      const float xTgt = lFiltX + desiredDist * cosf(lFiltPhi);
      const float yTgt = lFiltY + desiredDist * sinf(lFiltPhi);

      const float invTauLin = 1.0f / fmaxf(tauLin, 0.05f);
      vx = (xTgt - droneX) * invTauLin;
      vy = (yTgt - droneY) * invTauLin;

      const float speed = sqrtf(vx * vx + vy * vy);
      if (speed > velMax && speed > 1e-6f) {
        const float scale = velMax / speed;
        vx *= scale;
        vy *= scale;
      }

      const float dxSub = lFiltX - droneX;
      const float dySub = lFiltY - droneY;
      if ((dxSub * dxSub + dySub * dySub) > 0.01f) {
        const float yawTgt = atan2f(dySub, dxSub);
        const float yawErr = normalizeAngle(yawTgt - droneYawRad);
        const float yawRateDps = (yawErr / fmaxf(tauAng, 0.05f)) * RAD2DEG;
        yawCmd = clampf(yawRateDps, -yawMax, yawMax);
      }
      const uint64_t dtUs = usecTimestamp() - tCmd0;
      lCmdUs = (dtUs > 65535u) ? 65535u : (uint16_t)dtUs;
    }

    /* ---- 4. Two-stage Flight FSM: Takeoff -> Hover-at-point -> Track -> Land ---- */
    if (estop) {
      fly = 0;
      enableControl = 0;
      estop = 0;
      stopCount = STOP_CYCLES;
      state = ST_STOP;
    }

    float cmdVx = 0.0f, cmdVy = 0.0f, cmdYaw = 0.0f;

    switch (state) {
      case ST_IDLE:
        enableControl = 0; /* cannot arm tracking while grounded */
        if (fly) {
          hoverX   = droneX;
          hoverY   = droneY;
          hoverYaw = droneYawDeg;
          zTgt     = droneZ;
          state    = ST_TAKEOFF;
        }
        break;

      case ST_TAKEOFF:
        zTgt += TAKEOFF_RATE * DT;
        if (zTgt >= hoverZ) {
          zTgt = hoverZ;
          state = ST_HOVER;
        }
        sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        if (!fly) {
          enableControl = 0;
          state = ST_LAND;
        }
        break;

      case ST_HOVER:
        zTgt = hoverZ;
        if (!fly) {
          enableControl = 0;
          state = ST_LAND;
          sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        } else if (enableControl) {
          state = ST_TRACK;
          sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        } else {
          sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        }
        break;

      case ST_TRACK:
        zTgt = hoverZ; /* fixed hover altitude; filt_z ignored */
        if (!fly) {
          hoverX        = droneX;
          hoverY        = droneY;
          hoverYaw      = droneYawDeg;
          enableControl = 0;
          state         = ST_LAND;
          sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        } else if (!enableControl) {
          hoverX   = droneX;
          hoverY   = droneY;
          hoverYaw = droneYawDeg;
          state    = ST_HOVER;
          sendHoverSetpoint(hoverX, hoverY, zTgt, hoverYaw);
        } else {
          cmdVx  = fresh ? vx : 0.0f;
          cmdVy  = fresh ? vy : 0.0f;
          cmdYaw = fresh ? yawCmd : 0.0f;
          sendWorldSetpoint(cmdVx, cmdVy, cmdYaw, zTgt);
        }
        break;

      case ST_LAND:
        enableControl = 0;
        zTgt -= LAND_RATE * DT;
        sendHoverSetpoint(hoverX, hoverY, zTgt > 0.0f ? zTgt : 0.0f, hoverYaw);
        if (zTgt <= LAND_CUT_Z) {
          stopCount = STOP_CYCLES;
          state = ST_STOP;
        }
        break;

      case ST_STOP:
        sendStop();
        if (--stopCount <= 0) {
          fly = 0;
          enableControl = 0;
          state = ST_IDLE;
        }
        break;
    }

    if (gotStampedRx) {
      const uint32_t doneMs = (uint32_t)xTaskGetTickCount();
      const uint32_t rtt    = doneMs - echoTsMs;
      lRttMs  = (rtt > 65535u) ? 65535u : (uint16_t)rtt;
      lEchoTs = echoTsMs;
    }

    lState  = (uint8_t)state;
    /* Log computed clamped world commands even in ST_IDLE for grounded verification */
    lVx     = fresh ? vx : 0.0f;
    lVy     = fresh ? vy : 0.0f;
    lYawCmd = fresh ? yawCmd : 0.0f;
    lZTgt   = (state == ST_IDLE) ? hoverZ : zTgt;
  }
}

PARAM_GROUP_START(frontnet)
PARAM_ADD(PARAM_UINT8, enable_control, &enableControl)
PARAM_GROUP_STOP(frontnet)

PARAM_GROUP_START(kfWorld)
PARAM_ADD(PARAM_UINT8, fly,         &fly)
PARAM_ADD(PARAM_UINT8, estop,       &estop)
PARAM_ADD(PARAM_FLOAT, hoverZ,      &hoverZ)
PARAM_ADD(PARAM_FLOAT, desiredDist, &desiredDist)
PARAM_ADD(PARAM_FLOAT, tauLin,      &tauLin)
PARAM_ADD(PARAM_FLOAT, tauAng,      &tauAng)
PARAM_ADD(PARAM_FLOAT, velMax,      &velMax)
PARAM_ADD(PARAM_FLOAT, yawMax,      &yawMax)
PARAM_GROUP_STOP(kfWorld)

LOG_GROUP_START(kfWorld)
LOG_ADD(LOG_UINT8,  state,  &lState)
LOG_ADD(LOG_UINT8,  fresh,  &lFresh)
LOG_ADD(LOG_FLOAT,  x,      &lFiltX)
LOG_ADD(LOG_FLOAT,  y,      &lFiltY)
LOG_ADD(LOG_FLOAT,  z,      &lFiltZ)
LOG_ADD(LOG_FLOAT,  phi,    &lFiltPhi)
LOG_ADD(LOG_FLOAT,  vx,     &lVx)
LOG_ADD(LOG_FLOAT,  vy,     &lVy)
LOG_ADD(LOG_FLOAT,  yawCmd, &lYawCmd)
LOG_ADD(LOG_FLOAT,  zTgt,   &lZTgt)
LOG_ADD(LOG_UINT32, rxCnt,  &lRxCnt)
LOG_ADD(LOG_UINT32, txCnt,  &lTxCnt)
LOG_ADD(LOG_UINT16, rttMs,  &lRttMs)
LOG_ADD(LOG_UINT16, cmdUs,  &lCmdUs)
LOG_ADD(LOG_UINT32, echoTs, &lEchoTs)
LOG_GROUP_STOP(kfWorld)
