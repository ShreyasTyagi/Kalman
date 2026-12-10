/*
 * state_tx_min.c — Stage 4A ultra-minimal STM32 -> GAP8 state sender.
 *
 * Stripped of all flight control, trigonometry, critical sections, and CRC32
 * lookup tables. Reverses original Frontnet's 24-byte binary UART packet
 * ("\x90\x19\x08\x33" + uint32_t timestamp + float x, y, z, yaw_rad) and
 * exposes live Crazyflie params to tweak TX period (Hz) and DMA vs polling.
 */

#include <stdint.h>
#include <string.h>

#include "stm32fxxx.h"

#include "FreeRTOS.h"
#include "task.h"

#include "app.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "uart1.h"

#define DEBUG_MODULE            "STXMIN"
#define UART_GAP8_BAUDRATE      115200
#define UART_POSE_MAGIC_HEADER  "\x90\x19\x08\x33"
#define DEG2RAD_F               0.01745329252f

/* Reversed 20-byte Frontnet stamped pose payload (matches GAP8 receiver) */
typedef struct {
  uint32_t timestamp; /* STM32 FreeRTOS ticks [ms] */
  float    x;         /* world X [m]               */
  float    y;         /* world Y [m]               */
  float    z;         /* world Z [m]               */
  float    yaw;       /* world yaw [rad]           */
} __attribute__((packed)) drone_pose_stamped_t;

typedef struct {
  uint8_t              header[4]; /* "\x90\x19\x08\x33" */
  drone_pose_stamped_t pose;      /* 20 B               */
} __attribute__((packed)) uart_pose_packet_t;

_Static_assert(sizeof(drone_pose_stamped_t) == 20, "drone_pose_stamped_t must be 20 bytes");
_Static_assert(sizeof(uart_pose_packet_t) == 24, "uart_pose_packet_t must be 24 bytes");

/* 4-byte aligned in regular DMA-reachable SRAM (never CCM stack) */
static uart_pose_packet_t txPkt __attribute__((aligned(4)));

/* Live tunable parameters (tweakable over Crazyradio without reflashing) */
static uint16_t periodMs = 20; /* 20 ms = 50 Hz; 33 = 30 Hz; 50 = 20 Hz; 100 = 10 Hz */
static uint8_t  useDma   = 1;  /* 1 = DMA1_Stream3 TX, 0 = direct register polling   */

/* Minimal telemetry counters */
static uint32_t lTxCnt  = 0;
static uint32_t lLastTs = 0;

void appMain(void)
{
  DEBUG_PRINT("stateTxMin: 24B reversed UART1 TX started\n");

  if (!uart1Test()) {
    uart1Init(UART_GAP8_BAUDRATE);
  }
  /* TX-only link: disable UART1 RX interrupt so floating RX1 noise never fires ISRs */
  USART_ITConfig(UART1_TYPE, USART_IT_RXNE, DISABLE);

  const logVarId_t idX   = logGetVarId("stateEstimate", "x");
  const logVarId_t idY   = logGetVarId("stateEstimate", "y");
  const logVarId_t idZ   = logGetVarId("stateEstimate", "z");
  const logVarId_t idYaw = logGetVarId("stateEstimate", "yaw");

  memcpy(txPkt.header, UART_POSE_MAGIC_HEADER, sizeof(txPkt.header));

  TickType_t wake = xTaskGetTickCount();

  while (1) {
    uint16_t p = periodMs;
    if (p < 10) {
      p = 10; /* cap at <= 100 Hz */
    }
    vTaskDelayUntil(&wake, M2T(p));

    const uint32_t now = (uint32_t)xTaskGetTickCount();
    txPkt.pose.timestamp = now;
    txPkt.pose.x         = logGetFloat(idX);
    txPkt.pose.y         = logGetFloat(idY);
    txPkt.pose.z         = logGetFloat(idZ);
    txPkt.pose.yaw       = logGetFloat(idYaw) * DEG2RAD_F;

    if (useDma) {
      uart1SendDmaIfAvailable(sizeof(txPkt), (uint8_t *)&txPkt);
    } else {
      uart1SendData(sizeof(txPkt), (uint8_t *)&txPkt);
    }

    lTxCnt++;
    lLastTs = now;
  }
}

PARAM_GROUP_START(stateTx)
PARAM_ADD(PARAM_UINT16, periodMs, &periodMs)
PARAM_ADD(PARAM_UINT8,  useDma,   &useDma)
PARAM_GROUP_STOP(stateTx)

LOG_GROUP_START(stateTx)
LOG_ADD(LOG_UINT32, txCnt,  &lTxCnt)
LOG_ADD(LOG_UINT32, lastTs, &lLastTs)
LOG_GROUP_STOP(stateTx)
