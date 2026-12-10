/*
 * gap8_kf.c — Onboard GAP8 Kalman Filter + Full-Cycle Timing & FPS STM32 App.
 *
 * No server / Wi-Fi inference:
 *  - Sends 24 B drone pose ("\x90\x19\x08\x33" + ts, x, y, z, yaw) to GAP8 over UART1.
 *  - Receives 44 B filtered world pose + GAP8 timing & FPS ("\x90\x19\x08\x34") from GAP8 over UART1.
 *  - Computes velocity commands (vx, vy, yawCmd) and measures per-stage, full-cycle
 *    latency (camera capture -> Frontnet -> 1:1 KF -> UART -> STM32 velocity commands) and FPS.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "commander.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "uart1.h"
#include "usec_time.h"

#define DEBUG_MODULE            "GAPKF"
#define LOOP_MS                 20
#define DT                      (LOOP_MS / 1000.0f)
#define UART_GAP8_BAUDRATE      115200
#define UART_POSE_MAGIC_HEADER  "\x90\x19\x08\x33"
#define UART_KF_MAGIC_HEADER    "\x90\x19\x08\x34"

/* 44 bytes * 10 bits/byte * 1e6 / 115200 bps = 3819 us */
#define UART_KF_WIRE_US         3819u

#define STALE_MS                750
#define TAKEOFF_RATE            0.40f
#define LAND_RATE               0.40f
#define LAND_CUT_Z              0.12f
#define STOP_CYCLES             25
#define TRACK_PRIORITY          COMMANDER_PRIORITY_EXTRX

#define PI_F                    3.14159265f
#define DEG2RAD_F               0.01745329252f
#define RAD2DEG_F               57.2957795f

typedef struct {
  uint32_t timestamp;
  float    x;
  float    y;
  float    z;
  float    yaw;
} __attribute__((packed)) drone_pose_stamped_t;

typedef struct {
  uint8_t              header[4];
  drone_pose_stamped_t pose;
} __attribute__((packed)) uart_pose_packet_t;

typedef struct {
  uint8_t  header[4];
  uint32_t src_ts_ms;
  float    x;
  float    y;
  float    z;
  float    phi;
  uint32_t crop_us;
  uint32_t cnn_us;
  uint32_t kf_us;
  uint32_t gap_proc_us;
  float    gap_fps;
} __attribute__((packed)) gap_kf_packet_t;

_Static_assert(sizeof(uart_pose_packet_t) == 24, "uart_pose_packet_t must be 24 bytes");
_Static_assert(sizeof(gap_kf_packet_t) == 44, "gap_kf_packet_t must be 44 bytes");

static uart_pose_packet_t txPkt __attribute__((aligned(4)));

/* Params */
static uint8_t  fly           = 0;
static uint8_t  enableControl = 0;
static uint8_t  estop         = 0;
static uint16_t txPeriodMs    = 33;    /* ~30 Hz default matching GAP8 camera rate */
static uint8_t  useDma        = 1;

static float    hoverZ        = 0.80f;
static float    desiredDist   = 1.50f;
static float    velMax        = 0.25f;
static float    yawMax        = 25.0f;

/* Logs */
static uint8_t  lState       = 0;
static uint8_t  lFresh       = 0;
static float    lFiltX       = 0.0f, lFiltY = 0.0f, lFiltZ = 0.0f, lFiltPhi = 0.0f;
static float    lVx          = 0.0f, lVy    = 0.0f, lYawCmd = 0.0f, lZTgt   = 0.0f;
static uint32_t lRxCnt       = 0,    lTxCnt = 0;
static uint16_t lRttMs       = 0,    lCmdUs = 0;
static uint32_t lCropUs      = 0,    lCnnUs = 0,    lKfUs  = 0,     lGapProcUs = 0;
static uint32_t lFullCycleUs = 0;
static float    lFullCycleMs = 0.0f;
static float    lGapFps      = 0.0f;
static float    lStmFps      = 0.0f;

enum { ST_IDLE = 0, ST_TAKEOFF, ST_HOVER, ST_TRACK, ST_LAND, ST_STOP };

static float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

static float wrapPi(float a)
{
  while (a >  PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}

static void sendHover(float xAbs, float yAbs, float zAbs, float yawDeg)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x = modeAbs; sp.position.x = xAbs;
  sp.mode.y = modeAbs; sp.position.y = yAbs;
  sp.mode.z = modeAbs; sp.position.z = zAbs;
  sp.mode.yaw = modeAbs; sp.attitude.yaw = yawDeg;
  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

static void sendWorldVel(float vx, float vy, float yawRateDps, float zAbs)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.velocity_body = false;
  sp.mode.x = modeVelocity; sp.velocity.x = vx;
  sp.mode.y = modeVelocity; sp.velocity.y = vy;
  sp.mode.z = modeAbs;      sp.position.z = zAbs;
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
  DEBUG_PRINT("gap8_kf: 24B UART1 TX + 44B GAP8 KF UART1 RX\n");

  if (!uart1Test()) {
    uart1Init(UART_GAP8_BAUDRATE);
  }

  /* Drain any stale bytes from UART1 RX queue */
  uint8_t dummy;
  while (uart1GetDataWithTimeout(&dummy, 0)) {}

  const logVarId_t idX   = logGetVarId("stateEstimate", "x");
  const logVarId_t idY   = logGetVarId("stateEstimate", "y");
  const logVarId_t idZ   = logGetVarId("stateEstimate", "z");
  const logVarId_t idYaw = logGetVarId("stateEstimate", "yaw");

  memcpy(txPkt.header, UART_POSE_MAGIC_HEADER, sizeof(txPkt.header));

  /* Sliding-window UART1 RX parser state for 44 B gap_kf_packet_t */
  uint8_t  rxBuf[sizeof(gap_kf_packet_t)];
  uint8_t  rxIdx          = 0;
  bool     hasRx          = false;
  uint32_t rxTick         = 0;
  uint32_t lastTxMs       = 0;
  uint32_t stmFpsWinStart = 0;
  uint32_t stmFpsWinCnt   = 0;

  float    hoverX = 0.0f, hoverY = 0.0f, hoverYaw = 0.0f, zTgt = 0.0f;
  int      state = ST_IDLE, stopCount = 0;

  TickType_t wake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&wake, M2T(LOOP_MS));
    const uint32_t now = (uint32_t)xTaskGetTickCount();

    const float dx     = logGetFloat(idX);
    const float dy     = logGetFloat(idY);
    const float dz     = logGetFloat(idZ);
    const float yawDeg = logGetFloat(idYaw);
    const float yawRad = yawDeg * DEG2RAD_F;

    /* 1. Throttled 24 B UART1 TX (default ~30 Hz, tunable via kfWorld.txPeriodMs) */
    const uint16_t pMs = txPeriodMs < 10 ? 10 : txPeriodMs;
    if ((now - lastTxMs) >= M2T(pMs)) {
      lastTxMs             = now;
      txPkt.pose.timestamp = now;
      txPkt.pose.x         = dx;
      txPkt.pose.y         = dy;
      txPkt.pose.z         = dz;
      txPkt.pose.yaw       = yawRad;
      if (useDma) {
        uart1SendDmaIfAvailable(sizeof(txPkt), (uint8_t *)&txPkt);
      } else {
        uart1SendData(sizeof(txPkt), (uint8_t *)&txPkt);
      }
      lTxCnt++;
    }

    /* 2. Non-blocking 44 B UART1 RX from GAP8 (sliding-window header match) */
    bool     gotNewRx = false;
    uint64_t rxDoneUs = 0;
    uint8_t  byte;
    while (uart1GetDataWithTimeout(&byte, 0)) {
      if (rxIdx < 4) {
        if (byte == (uint8_t)UART_KF_MAGIC_HEADER[rxIdx]) {
          rxBuf[rxIdx++] = byte;
        } else {
          rxIdx = (byte == (uint8_t)UART_KF_MAGIC_HEADER[0]) ? 1 : 0;
          if (rxIdx == 1) {
            rxBuf[0] = byte;
          }
        }
      } else {
        rxBuf[rxIdx++] = byte;
        if (rxIdx == sizeof(gap_kf_packet_t)) {
          gap_kf_packet_t pkt;
          memcpy(&pkt, rxBuf, sizeof(pkt));
          rxIdx = 0;

          rxDoneUs   = usecTimestamp();
          lFiltX     = pkt.x;
          lFiltY     = pkt.y;
          lFiltZ     = pkt.z;
          lFiltPhi   = pkt.phi;
          lCropUs    = pkt.crop_us;
          lCnnUs     = pkt.cnn_us;
          lKfUs      = pkt.kf_us;
          lGapProcUs = pkt.gap_proc_us;
          lGapFps    = pkt.gap_fps;
          rxTick     = now;
          hasRx      = true;
          gotNewRx   = true;
          lRxCnt++;

          if (pkt.src_ts_ms != 0) {
            const uint32_t rtt = now - pkt.src_ts_ms;
            lRttMs = (rtt > 65535u) ? 65535u : (uint16_t)rtt;
          }

          if (stmFpsWinStart == 0) {
            stmFpsWinStart = now;
            stmFpsWinCnt   = 0;
          }
          stmFpsWinCnt++;
          const uint32_t winMs = now - stmFpsWinStart;
          if (winMs >= M2T(1000)) {
            lStmFps        = (float)stmFpsWinCnt * 1000.0f / (float)T2M(winMs);
            stmFpsWinCnt   = 0;
            stmFpsWinStart = now;
          }
        }
      }
    }

    const bool fresh = hasRx && ((now - rxTick) < M2T(STALE_MS));
    lFresh = fresh ? 1 : 0;

    if (estop) {
      fly = 0; enableControl = 0; estop = 0;
      stopCount = STOP_CYCLES;
      state = ST_STOP;
    }

    /* 3. Velocity command calculation & full-cycle timing */
    float vx = 0.0f, vy = 0.0f, yawCmd = 0.0f;
    if (fresh && (state == ST_TRACK || gotNewRx)) {
      const uint64_t tCmd0 = usecTimestamp();
      const float xTgt = lFiltX + desiredDist * cosf(lFiltPhi);
      const float yTgt = lFiltY + desiredDist * sinf(lFiltPhi);
      vx = clampf(xTgt - dx, -velMax, velMax);
      vy = clampf(yTgt - dy, -velMax, velMax);
      const float dxs = lFiltX - dx, dys = lFiltY - dy;
      if ((dxs * dxs + dys * dys) > 0.01f) {
        const float err = wrapPi(atan2f(dys, dxs) - yawRad);
        yawCmd = clampf(err * 2.0f * RAD2DEG_F, -yawMax, yawMax);
      }
      const uint64_t tCmd1 = usecTimestamp();
      const uint64_t cmdDtUs = tCmd1 - tCmd0;
      lCmdUs = (cmdDtUs > 65535u) ? 65535u : (uint16_t)cmdDtUs;

      if (gotNewRx) {
        const uint32_t stmRxToCmdUs = (uint32_t)(tCmd1 - rxDoneUs);
        lFullCycleUs = lGapProcUs + UART_KF_WIRE_US + stmRxToCmdUs;
        lFullCycleMs = (float)lFullCycleUs / 1000.0f;
      }
    }

    float cmdVx = 0.0f, cmdVy = 0.0f, cmdYaw = 0.0f;

    /* 4. Minimal FSM — setpoints sent ONLY per active state */
    switch (state) {
      case ST_IDLE:
        enableControl = 0;
        if (fly) {
          hoverX = dx; hoverY = dy; hoverYaw = yawDeg; zTgt = dz;
          state = ST_TAKEOFF;
        }
        break;

      case ST_TAKEOFF:
        zTgt += TAKEOFF_RATE * DT;
        if (zTgt >= hoverZ) { zTgt = hoverZ; state = ST_HOVER; }
        sendHover(hoverX, hoverY, zTgt, hoverYaw);
        if (!fly) { enableControl = 0; state = ST_LAND; }
        break;

      case ST_HOVER:
        zTgt = hoverZ;
        if (!fly) { enableControl = 0; state = ST_LAND; }
        else if (enableControl) { state = ST_TRACK; }
        sendHover(hoverX, hoverY, zTgt, hoverYaw);
        break;

      case ST_TRACK:
        zTgt = hoverZ;
        if (!fly) {
          hoverX = dx; hoverY = dy; hoverYaw = yawDeg;
          enableControl = 0; state = ST_LAND;
          sendHover(hoverX, hoverY, zTgt, hoverYaw);
        } else if (!enableControl) {
          hoverX = dx; hoverY = dy; hoverYaw = yawDeg;
          state = ST_HOVER;
          sendHover(hoverX, hoverY, zTgt, hoverYaw);
        } else {
          if (fresh) {
            cmdVx  = vx;
            cmdVy  = vy;
            cmdYaw = yawCmd;
          }
          sendWorldVel(cmdVx, cmdVy, cmdYaw, zTgt);
        }
        break;

      case ST_LAND:
        enableControl = 0;
        zTgt -= LAND_RATE * DT;
        sendHover(hoverX, hoverY, zTgt > 0.0f ? zTgt : 0.0f, hoverYaw);
        if (zTgt <= LAND_CUT_Z) { stopCount = STOP_CYCLES; state = ST_STOP; }
        break;

      case ST_STOP:
        sendStop();
        if (--stopCount <= 0) { fly = 0; enableControl = 0; state = ST_IDLE; }
        break;
    }

    lState = (uint8_t)state;
    if (!fresh) {
      lVx = 0.0f; lVy = 0.0f; lYawCmd = 0.0f;
    } else if (state == ST_TRACK || gotNewRx) {
      lVx = vx; lVy = vy; lYawCmd = yawCmd;
    }
    lZTgt = zTgt;
  }
}

PARAM_GROUP_START(frontnet)
PARAM_ADD(PARAM_UINT8, enable_control, &enableControl)
PARAM_GROUP_STOP(frontnet)

PARAM_GROUP_START(kfWorld)
PARAM_ADD(PARAM_UINT8,  fly,         &fly)
PARAM_ADD(PARAM_UINT8,  estop,       &estop)
PARAM_ADD(PARAM_UINT16, txPeriodMs,  &txPeriodMs)
PARAM_ADD(PARAM_UINT8,  useDma,      &useDma)
PARAM_ADD(PARAM_FLOAT,  hoverZ,      &hoverZ)
PARAM_ADD(PARAM_FLOAT,  desiredDist, &desiredDist)
PARAM_ADD(PARAM_FLOAT,  velMax,      &velMax)
PARAM_ADD(PARAM_FLOAT,  yawMax,      &yawMax)
PARAM_GROUP_STOP(kfWorld)

LOG_GROUP_START(kfGap)
LOG_ADD(LOG_UINT8,  state,     &lState)
LOG_ADD(LOG_UINT8,  fresh,     &lFresh)
LOG_ADD(LOG_FLOAT,  x,         &lFiltX)
LOG_ADD(LOG_FLOAT,  y,         &lFiltY)
LOG_ADD(LOG_FLOAT,  z,         &lFiltZ)
LOG_ADD(LOG_FLOAT,  phi,       &lFiltPhi)
LOG_ADD(LOG_FLOAT,  vx,        &lVx)
LOG_ADD(LOG_FLOAT,  vy,        &lVy)
LOG_ADD(LOG_FLOAT,  yawCmd,    &lYawCmd)
LOG_ADD(LOG_FLOAT,  gapFps,    &lGapFps)
LOG_ADD(LOG_FLOAT,  stmFps,    &lStmFps)
LOG_ADD(LOG_UINT32, cropUs,    &lCropUs)
LOG_ADD(LOG_UINT32, cnnUs,     &lCnnUs)
LOG_ADD(LOG_UINT32, kfUs,      &lKfUs)
LOG_ADD(LOG_UINT32, gapProcUs, &lGapProcUs)
LOG_ADD(LOG_UINT16, cmdUs,     &lCmdUs)
LOG_ADD(LOG_UINT32, fullUs,    &lFullCycleUs)
LOG_ADD(LOG_FLOAT,  fullMs,    &lFullCycleMs)
LOG_ADD(LOG_UINT16, rttMs,     &lRttMs)
LOG_ADD(LOG_UINT32, rxCnt,     &lRxCnt)
LOG_ADD(LOG_UINT32, txCnt,     &lTxCnt)
LOG_GROUP_STOP(kfGap)
