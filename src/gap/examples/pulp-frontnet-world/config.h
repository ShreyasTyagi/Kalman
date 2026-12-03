/*
 * config.h — GAP8 configuration for pulp-frontnet-world.
 * Based on src/gap/examples/pulp-frontnet/config.h.
 */

#ifndef __CONFIG_H__
#define __CONFIG_H__

/************************** GENERAL SETTINGS **************************/
#define VERBOSE

// Enable debug prints in coroutine.h
// #define CO_VERBOSE

// Enable debug prints in queue.c
// #define QUEUE_VERBOSE

// Enable CPX debug prints
// #define CPX_VERBOSE

// Enable CPX SPI debug prints
// #define CPX_SPI_VERBOSE

// Disable network debug prints
#define NETWORK_VERBOSE (0)

/**************************** SOC SETTINGS ****************************/
#define SOC_VOLTAGE                 (1200)
#define SOC_FREQ_FC                 (246000000)
#define SOC_FREQ_CL                 (175000000)

// Target board: 0 = AI-deck, 1 = GAPuino/lab
#define BOARD                       (0)

/*************************** HIMAX SETTINGS ***************************/
// Frame resolution selection: 2 = HALF (162x162)
#define HIMAX_FORMAT                (2)

// Clock mode selection: 0 = MCLK mode
#define HIMAX_ANA                   (0)

// Himax clock frequency (AI-deck MCLK mode)
#define HIMAX_FQCY                  (6000000)

// Himax clock dividers: 0 = div /1
#define HIMAX_SYS_DIV               (0)
#define HIMAX_REG_DIV               (0)

// Himax image orientation
#define HIMAX_ORIENTATION           (0x03)

// Himax auto-exposure: 0 = disabled
#define HIMAX_AE                    (0)

// Himax manual exposure settings
#define HIMAX_INTEGRATION_MS        (10.0f)
#define HIMAX_AGAIN                 (0x10)
#define HIMAX_DGAIN                 (0x0100)

// Himax desired frame rate [Hz]
#define HIMAX_FRAME_RATE            (30.0f)

/************************** CAMERA SETTINGS ***************************/
#define CAMERA_BUFFERS              (2)

#if HIMAX_FORMAT == 0 || HIMAX_FORMAT == 1
#define CAMERA_CROP_TOP             (2)
#define CAMERA_CROP_LEFT            (2)
#define CAMERA_CROP_RIGHT           (2)
#define CAMERA_CROP_BOTTOM          (2)
#else
#define CAMERA_CROP_TOP             (1)
#define CAMERA_CROP_LEFT            (1)
#define CAMERA_CROP_RIGHT           (1)
#define CAMERA_CROP_BOTTOM          (1)
#endif

/**************************** CPX SETTINGS ****************************/
// Keep unidirectional (GAP8->ESP32 @ 30 MHz); return path uses Crazyradio.
// #define CPX_SPI_BIDIRECTIONAL

/*************************** GPIO SETTINGS ****************************/
#define GPIO_LED         PI_GPIO_A2_PAD_14_A2
#define GPIO_GAP8_RTT    PI_GPIO_A3_PAD_15_B1
#define GPIO_NINA_RTT    PI_GPIO_A18_PAD_32_A13
#define GPIO_I2C_SDA     PI_GPIO_A15_PAD_29_B34
#define GPIO_I2C_SCL     PI_GPIO_A16_PAD_30_D1
#define GPIO_TIMER0_CH0  PI_GPIO_A17_PAD_31_B11
#define GPIO_UART_RX     PI_GPIO_A24_PAD_38_B6
#define GPIO_UART_TX     PI_GPIO_A25_PAD_39_A7

/*************************** HIMAX CHECKS *****************************/
#if BOARD == 0
    #if HIMAX_ANA == 0
        #if SOC_FREQ_FC % HIMAX_FQCY != 0
            #error Desired HIMAX_FQCY cannot be generated from the current SOC_FREQ_FC
        #endif
    #elif HIMAX_ANA == 1
        #define HIMAX_FQCY    12000000
        #define HIMAX_SYS_DIV 1
        #define HIMAX_REG_DIV 1
    #endif
#elif BOARD == 1
    #if HIMAX_ANA == 0
        #define HIMAX_FQCY    10000000
    #elif HIMAX_ANA == 1
        #define HIMAX_FQCY    10000000
        #define HIMAX_SYS_DIV 1
        #define HIMAX_REG_DIV 1
    #endif
    #undef GPIO_NINA_RTT
    #undef GPIO_GAP8_RTT
    #define GPIO_NINA_RTT PI_GPIO_A17_PAD_31_B11
    #define GPIO_GAP8_RTT PI_GPIO_A4_PAD_16_A44
#endif

#if HIMAX_FORMAT == 0
    #define HIMAX_WIDTH   (324)
    #define HIMAX_HEIGHT  (324)
#elif HIMAX_FORMAT == 1
    #define HIMAX_WIDTH   (324)
    #define HIMAX_HEIGHT  (244)
#elif HIMAX_FORMAT == 2
    #define HIMAX_WIDTH   (162)
    #define HIMAX_HEIGHT  (162)
#elif HIMAX_FORMAT == 3
    #define HIMAX_WIDTH   (162)
    #define HIMAX_HEIGHT  (122)
#endif

#define HIMAX_BPP  (1)

#define CAMERA_CAPTURE_WIDTH   (HIMAX_WIDTH)
#define CAMERA_CAPTURE_HEIGHT  (HIMAX_HEIGHT - CAMERA_CROP_BOTTOM)
#define CAMERA_CAPTURE_BPP     (HIMAX_BPP)

#define CAMERA_CROP_WIDTH      (CAMERA_CAPTURE_WIDTH - CAMERA_CROP_LEFT - CAMERA_CROP_RIGHT)
#define CAMERA_CROP_HEIGHT     (CAMERA_CAPTURE_HEIGHT - CAMERA_CROP_TOP)
#define CAMERA_CROP_BPP        (1)

#endif // __CONFIG_H__
