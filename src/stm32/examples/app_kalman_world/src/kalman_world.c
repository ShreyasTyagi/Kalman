/*
 * kalman_world.c — World-frame Kalman filter STM32 companion app.
 *
 * 1. Sends NanoCockpit-compatible !STA (state_msg_t + CRC32, 40 B) over UART1
 *    to the AI-deck GAP8 at 50 Hz (115200 bps).
 * 2. Receives 16 B filtered world pose (x, y, z, phi) from the laptop server
 *    over Crazyradio CRTP AppChannel and exposes it via Crazyflie logs.
 */

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "app_channel.h"
#include "crc32.h"
#include "debug.h"
#include "log.h"
#include "uart1.h"

#define DEBUG_MODULE "KFWORLD"

#define STATE_FWD_PERIOD_MS   20      /* 50 Hz */
#define UART_GAP8_BAUDRATE    115200
#define UART_STATE_MSG_HEADER "!STA"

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

/* 16-byte filtered world pose received over Crazyradio AppChannel */
typedef struct {
  float x;
  float y;
  float z;
  float phi;
} __attribute__((packed)) filtered_pose_t;

_Static_assert(sizeof(state_msg_t) == 32, "state_msg_t must be 32 bytes");
_Static_assert(sizeof(sta_uart_packet_t) == 40, "sta_uart_packet_t must be 40 bytes");
_Static_assert(sizeof(filtered_pose_t) == 16, "filtered_pose_t must be 16 bytes");

/* Placed in regular DMA-reachable SRAM (not task stack / CCM) */
static sta_uart_packet_t txPacket;

/* Logs */
static float    lFiltX   = 0.0f;
static float    lFiltY   = 0.0f;
static float    lFiltZ   = 0.0f;
static float    lFiltPhi = 0.0f;
static uint32_t lRxCnt   = 0;
static uint32_t lTxCnt   = 0;

void appMain(void)
{
  DEBUG_PRINT("kfWorld: 50Hz !STA UART1 TX + 16B AppChannel RX\n");

  if (!uart1Test()) {
    uart1Init(UART_GAP8_BAUDRATE);
  } else {
    uart1SetBaudrate(UART_GAP8_BAUDRATE);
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

  memcpy(txPacket.header, UART_STATE_MSG_HEADER, sizeof(txPacket.header));

  uint8_t rxBuf[APPCHANNEL_MTU];
  TickType_t wake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&wake, M2T(STATE_FWD_PERIOD_MS));

    taskENTER_CRITICAL();
    txPacket.state.timestamp = (uint32_t)xTaskGetTickCount();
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

    size_t rxLen;
    while ((rxLen = appchannelReceiveDataPacket(rxBuf, sizeof(rxBuf), 0)) > 0) {
      if (rxLen == sizeof(filtered_pose_t)) {
        filtered_pose_t pose;
        memcpy(&pose, rxBuf, sizeof(pose));
        lFiltX   = pose.x;
        lFiltY   = pose.y;
        lFiltZ   = pose.z;
        lFiltPhi = pose.phi;
        lRxCnt++;
      }
    }
  }
}

LOG_GROUP_START(kfWorld)
LOG_ADD(LOG_FLOAT,  x,     &lFiltX)
LOG_ADD(LOG_FLOAT,  y,     &lFiltY)
LOG_ADD(LOG_FLOAT,  z,     &lFiltZ)
LOG_ADD(LOG_FLOAT,  phi,   &lFiltPhi)
LOG_ADD(LOG_UINT32, rxCnt, &lRxCnt)
LOG_ADD(LOG_UINT32, txCnt, &lTxCnt)
LOG_GROUP_STOP(kfWorld)
