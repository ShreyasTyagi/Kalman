/*
 * tracking_min3d.c — Frontnet point follower.
 *
 * Design premise: the STM32 stabilizer saturates when a noisy inference gets
 * amplified into an aggressive setpoint. The fix is not more filtering, it is
 * hard, low velocity clamps — velMax / yawMax cap how hard any single bad
 * frame can hit the controller. Turn them DOWN if it still saturates.
 *
 * inf_z is a constant offset, not a height signal (measured: ~+0.33 m at
 * every tested position). It is LOGGED ONLY and never touches control.
 * Height is nailed to hoverZ. This is why the drone will not climb to the
 * roof.
 *
 * One switch: track.enable.  0->1 takeoff, 1->0 land.
 * One filter:  a single EMA (alpha).
 *
 *   velocity.x = clamp(distKp * (inf_x - desiredDist), velMax)
 *   velocity.y = clamp(latKp  * inf_y,                 velMax)
 *   yaw rate   = clamp(yawKp  * atan2(inf_y, max(inf_x, bearFloor)), yawMax)
 *   z          = hoverZ
 */

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "commander.h"
#include "debug.h"
#include "log.h"
#include "param.h"

#define DEBUG_MODULE "TRK"

#define LOOP_MS      20
#define DT           (LOOP_MS / 1000.0f)
#define STALE_MS     250
#define TAKEOFF_RATE 0.40f
#define LAND_RATE    0.40f
#define LAND_CUT_Z   0.12f
#define STOP_CYCLES  25

#define TRACK_PRIORITY COMMANDER_PRIORITY_EXTRX

/* ================================================================== */

typedef struct {
  uint32_t timestamp;
  float x, y, z, phi;
} inference_stamped_t;

static volatile float    inf_x = 0.0f, inf_y = 0.0f, inf_z = 0.0f, inf_phi = 0.0f;
static volatile uint32_t inf_tick = 0;

void inference_stamped_callback(const inference_stamped_t *inf)
{
  inf_x   = inf->x;
  inf_y   = inf->y;
  inf_z   = inf->z;
  inf_phi = inf->phi;
  inf_tick = xTaskGetTickCount();
}

/* ================================================================== */
/* Params                                                              */
/* ================================================================== */

static uint8_t enable      = 0;

static float   hoverZ      = 0.80f;
static float   alpha       = 0.30f;  /* single smoothing knob          */

static float   desiredDist = 1.50f;
static float   distKp      = 0.60f;
static float   latKp       = 0.80f;

/* THE anti-saturation levers. Lower = the STM32 can't be shoved as hard
 * by any one frame. Start low, raise only if tracking feels dead. */
static float   velMax      = 0.25f;  /* m/s, both horizontal axes      */
static float   yawMax      = 25.0f;  /* deg/s                          */

static float   yawKp       = 30.0f;
static float   bearFloor   = 0.80f;  /* floors atan2 denom near contact */

/* ================================================================== */
/* Logs                                                                */
/* ================================================================== */

static uint8_t lState  = 0;
static uint8_t lFresh  = 0;
static uint8_t lSatXY  = 0;   /* a horizontal velocity axis is clamped  */
static uint8_t lSatYaw = 0;   /* yaw is clamped                         */

static float   lInfX   = 0.0f;   /* raw — ground truth channel */
static float   lInfY   = 0.0f;
static float   lInfZ   = 0.0f;   /* logged, NEVER controls (constant offset) */
static float   lInfPhi = 0.0f;

static float   lX      = 0.0f;   /* filtered */
static float   lY      = 0.0f;
static float   lBear   = 0.0f;
static float   lVx     = 0.0f;
static float   lVy     = 0.0f;
static float   lYawCmd = 0.0f;
static float   lZTgt   = 0.0f;

/* ================================================================== */

static float clampf(float v, float lo, float hi)
{
  return v < lo ? lo : (v > hi ? hi : v);
}

/* clamp and report whether the clamp actually bit */
static float clampSat(float v, float lim, uint8_t *sat)
{
  if (v >  lim) { *sat = 1; return  lim; }
  if (v < -lim) { *sat = 1; return -lim; }
  return v;
}

static void sendSetpoint(float vx, float vy, float yawRateDps, float zAbs)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));

  sp.velocity_body = true;
  sp.mode.x = modeVelocity;   sp.velocity.x = vx;
  sp.mode.y = modeVelocity;   sp.velocity.y = vy;
  sp.mode.z = modeAbs;        sp.position.z = zAbs;
  sp.mode.yaw = modeVelocity; sp.attitudeRate.yaw = yawRateDps;

  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

static void sendStop(void)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  commanderSetSetpoint(&sp, TRACK_PRIORITY);
}

/* ================================================================== */

enum { ST_IDLE = 0, ST_TAKEOFF, ST_TRACK, ST_LAND, ST_STOP };

void appMain(void)
{
  DEBUG_PRINT("tracking: clamp-limited point follower\n");

  logVarId_t idZ = logGetVarId("stateEstimate", "z");

  float xF = 0.0f, yF = 0.0f;
  bool  filtInit = false;
  float zTgt = 0.0f;
  int   state = ST_IDLE;
  int   stopCount = 0;

  TickType_t wake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&wake, M2T(LOOP_MS));
    const uint32_t now = xTaskGetTickCount();

    taskENTER_CRITICAL();
    const float sx = inf_x, sy = inf_y, sz = inf_z, sphi = inf_phi;
    const uint32_t stick = inf_tick;
    taskEXIT_CRITICAL();

    lInfX = sx; lInfY = sy; lInfZ = sz; lInfPhi = sphi;

    const bool fresh = (now - stick) < M2T(STALE_MS);
    lFresh = fresh ? 1 : 0;

    /* ---- one EMA ---- */
    if (fresh) {
      if (!filtInit) { xF = sx; yF = sy; filtInit = true; }
      else { xF += alpha * (sx - xF); yF += alpha * (sy - yF); }
    } else {
      filtInit = false;
    }
    lX = xF; lY = yF;

    /* ---- control: P then hard clamp ---- */
    float vx = 0.0f, vy = 0.0f, yawCmd = 0.0f;
    uint8_t satXY = 0, satYaw = 0;
    if (fresh && filtInit) {
      vx = clampSat(distKp * (xF - desiredDist), velMax, &satXY);
      vy = clampSat(latKp  * yF,                 velMax, &satXY);
      const float bear = atan2f(yF, fmaxf(xF, bearFloor));
      lBear  = bear;
      yawCmd = clampSat(yawKp * bear, yawMax, &satYaw);
    }
    lVx = vx; lVy = vy; lYawCmd = yawCmd;
    lSatXY = satXY; lSatYaw = satYaw;

    /* ---- state ---- */
    switch (state) {

      case ST_IDLE:
        if (enable) { zTgt = logGetFloat(idZ); state = ST_TAKEOFF; }
        break;

      case ST_TAKEOFF:
        zTgt += TAKEOFF_RATE * DT;
        if (zTgt >= hoverZ) { zTgt = hoverZ; state = ST_TRACK; }
        sendSetpoint(0.0f, 0.0f, 0.0f, zTgt);
        if (!enable) state = ST_LAND;
        break;

      case ST_TRACK:
        zTgt = hoverZ;                     /* constant. inf_z ignored. */
        sendSetpoint(vx, vy, yawCmd, zTgt);
        if (!enable) state = ST_LAND;
        break;

      case ST_LAND:
        zTgt -= LAND_RATE * DT;
        sendSetpoint(0.0f, 0.0f, 0.0f, zTgt > 0.0f ? zTgt : 0.0f);
        if (zTgt <= LAND_CUT_Z) { stopCount = STOP_CYCLES; state = ST_STOP; }
        break;

      case ST_STOP:
        sendStop();
        if (--stopCount <= 0) state = ST_IDLE;
        break;
    }

    lState = (uint8_t)state;
    lZTgt  = zTgt;
  }
}

/* ================================================================== */

PARAM_GROUP_START(track)
PARAM_ADD(PARAM_UINT8, enable,      &enable)
PARAM_ADD(PARAM_FLOAT, hoverZ,      &hoverZ)
PARAM_ADD(PARAM_FLOAT, alpha,       &alpha)
PARAM_ADD(PARAM_FLOAT, desiredDist, &desiredDist)
PARAM_ADD(PARAM_FLOAT, distKp,      &distKp)
PARAM_ADD(PARAM_FLOAT, latKp,       &latKp)
PARAM_ADD(PARAM_FLOAT, velMax,      &velMax)
PARAM_ADD(PARAM_FLOAT, yawMax,      &yawMax)
PARAM_ADD(PARAM_FLOAT, yawKp,       &yawKp)
PARAM_ADD(PARAM_FLOAT, bearFloor,   &bearFloor)
PARAM_GROUP_STOP(track)

LOG_GROUP_START(track)
LOG_ADD(LOG_UINT8, state,   &lState)
LOG_ADD(LOG_UINT8, fresh,   &lFresh)
LOG_ADD(LOG_UINT8, satXY,   &lSatXY)
LOG_ADD(LOG_UINT8, satYaw,  &lSatYaw)
LOG_ADD(LOG_FLOAT, inf_x,   &lInfX)
LOG_ADD(LOG_FLOAT, inf_y,   &lInfY)
LOG_ADD(LOG_FLOAT, inf_z,   &lInfZ)
LOG_ADD(LOG_FLOAT, phi,     &lInfPhi)
LOG_ADD(LOG_FLOAT, x,       &lX)
LOG_ADD(LOG_FLOAT, y,       &lY)
LOG_ADD(LOG_FLOAT, bear,    &lBear)
LOG_ADD(LOG_FLOAT, vx,      &lVx)
LOG_ADD(LOG_FLOAT, vy,      &lVy)
LOG_ADD(LOG_FLOAT, yawCmd,  &lYawCmd)
LOG_ADD(LOG_FLOAT, zTgt,    &lZTgt)
LOG_GROUP_STOP(track)
