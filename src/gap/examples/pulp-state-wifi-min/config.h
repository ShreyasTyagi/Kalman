/*
 * config.h — Minimal GAP8 configuration for pulp-state-wifi-min.
 */

#ifndef __CONFIG_H__
#define __CONFIG_H__

/* Keep JTAG printf silent during untethered flight/bench runs unless debugging */
// #define VERBOSE
#define NETWORK_VERBOSE             (0)

#define SOC_VOLTAGE                 (1200)
#define SOC_FREQ_FC                 (246000000)
#define SOC_FREQ_CL                 (175000000)
#define BOARD                       (0)

/* Himax camera settings (used only when INFERENCE_ENABLE == 1) */
#define HIMAX_FORMAT                (2)
#define HIMAX_ANA                   (0)
#define HIMAX_FQCY                  (6000000)
#define HIMAX_SYS_DIV               (0)
#define HIMAX_REG_DIV               (0)
#define HIMAX_ORIENTATION           (0x03)
#define HIMAX_AE                    (0)
#define HIMAX_INTEGRATION_MS        (10.0f)
#define HIMAX_AGAIN                 (0x10)
#define HIMAX_DGAIN                 (0x0100)
#define HIMAX_FRAME_RATE            (30.0f)

#define CAMERA_BUFFERS              (2)
#define CAMERA_CROP_TOP             (1)
#define CAMERA_CROP_LEFT            (1)
#define CAMERA_CROP_RIGHT           (1)
#define CAMERA_CROP_BOTTOM          (1)

/* Unidirectional 30 MHz GAP8 -> NINA SPI */
// #define CPX_SPI_BIDIRECTIONAL

/* AI-deck 1.1 GPIO pad definitions */
#define GPIO_LED         PI_GPIO_A2_PAD_14_A2
#define GPIO_GAP8_RTT    PI_GPIO_A3_PAD_15_B1
#define GPIO_NINA_RTT    PI_GPIO_A18_PAD_32_A13
#define GPIO_I2C_SDA     PI_GPIO_A15_PAD_29_B34
#define GPIO_I2C_SCL     PI_GPIO_A16_PAD_30_D1
#define GPIO_TIMER0_CH0  PI_GPIO_A17_PAD_31_B11
#define GPIO_UART_RX     PI_GPIO_A24_PAD_38_B6
#define GPIO_UART_TX     PI_GPIO_A25_PAD_39_A7

#define HIMAX_WIDTH   (162)
#define HIMAX_HEIGHT  (162)
#define HIMAX_BPP     (1)

#define CAMERA_CAPTURE_WIDTH   (HIMAX_WIDTH)
#define CAMERA_CAPTURE_HEIGHT  (HIMAX_HEIGHT - CAMERA_CROP_BOTTOM)
#define CAMERA_CAPTURE_BPP     (HIMAX_BPP)

#define CAMERA_CROP_WIDTH      (CAMERA_CAPTURE_WIDTH - CAMERA_CROP_LEFT - CAMERA_CROP_RIGHT)
#define CAMERA_CROP_HEIGHT     (CAMERA_CAPTURE_HEIGHT - CAMERA_CROP_TOP)
#define CAMERA_CROP_BPP        (1)

#endif // __CONFIG_H__
