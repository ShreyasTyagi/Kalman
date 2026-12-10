/*
 * main.c — Reversed 24-byte Frontnet UART receiver + CPX Wi-Fi sender for GAP8.
 *
 * Modes (selected at build time via Makefile `INFERENCE=0|1`):
 *  - INFERENCE=0 (default, Step 3): State-only UART -> CPX Wi-Fi forwarder.
 *    No camera, no cluster, no CNN. Sends 24 B `state_wifi_packet_t` over Wi-Fi
 *    immediately on each 24 B UART packet from STM32 (plus 1 boot-alive packet).
 *  - INFERENCE=1: Same 24 B sliding-window UART receiver + 30 Hz onboard Frontnet,
 *    sending 36 B `pose_inference_packet_t` (20 B pose + 16 B inf) over Wi-Fi.
 */

#include "config.h"
#include "coroutine.h"
#include "cpx/cpx.h"
#include "debug.h"
#include "soc.h"
#include "time.h"
#include "trace.h"
#include "uart.h"

#if INFERENCE_ENABLE
#include "camera.h"
#include "cluster.h"
#include "mem.h"
#include "network.h"
#endif

#include <pmsis.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define UART_POSE_MAGIC_HEADER "\x90\x19\x08\x33"

/* 20-byte drone pose sent by STM32 after the 4-byte magic header */
typedef struct {
    uint32_t timestamp; /* STM32 FreeRTOS ticks [ms] */
    float    x;         /* world X [m]               */
    float    y;         /* world Y [m]               */
    float    z;         /* world Z [m]               */
    float    yaw;       /* world yaw [rad]           */
} __attribute__((packed)) drone_pose_stamped_t;

/* INFERENCE=0 Wi-Fi payload: 24 bytes (4-byte multiple for CPX SPI) */
typedef struct {
    uint32_t             rx_seq; /* GAP8 UART valid packet counter (0 = boot-alive) */
    drone_pose_stamped_t pose;   /* 20 B                                            */
} __attribute__((packed)) state_wifi_packet_t;

/* INFERENCE=1 Wi-Fi payload: 44 bytes (4-byte multiple for CPX SPI) */
typedef struct {
    drone_pose_stamped_t pose;        /* 20 B: STM32 pose latched at camera capture */
    float                x;           /*  4 B: Frontnet x [m]                       */
    float                y;           /*  4 B: Frontnet y [m]                       */
    float                z;           /*  4 B: Frontnet z [m]                       */
    float                phi;         /*  4 B: Frontnet phi [rad]                   */
    uint32_t             gap_cnn_us;  /*  4 B: camera_callback -> CPX TX [us]       */
    uint32_t             pose_age_us; /*  4 B: UART RX -> camera_callback [us]      */
} __attribute__((packed)) pose_inference_packet_t;

_Static_assert(sizeof(drone_pose_stamped_t) == 20, "drone_pose_stamped_t must be 20 bytes");
_Static_assert(sizeof(state_wifi_packet_t) == 24, "state_wifi_packet_t must be 24 bytes");
_Static_assert(sizeof(pose_inference_packet_t) == 44, "pose_inference_packet_t must be 44 bytes");

static uart_t       uart;
static cpx_t        cpx;
static cpx_send_req_t *cpx_req;
static PI_FC_L1 co_fn_ctx_t uart_rx_ctx;

/* L2 DMA buffers for GAP8 UDMA UART RX (4-byte aligned, fixed bounds) */
static PI_L2 uint8_t              rx_hdr[4]   __attribute__((aligned(4)));
static PI_L2 uint8_t              rx_byte[4]  __attribute__((aligned(4)));
static PI_L2 drone_pose_stamped_t rx_pose_buf __attribute__((aligned(4)));

static PI_FC_L1 drone_pose_stamped_t latest_pose;
static PI_FC_L1 uint32_t             uart_rx_seq = 0;

#if INFERENCE_ENABLE
static PI_FC_L1 uint32_t latest_pose_rx_us = 0;
static PI_FC_L1 bool     has_latest_pose   = false;

static camera_t     camera;
static pi_device_t  cluster;
static void        *l2_buffer;
static size_t       l2_buffer_size;

typedef struct {
    frame_t             *camera_frame;
    pi_task_t           *frame_done;
    uint32_t             cap_us;
    uint32_t             pose_age_us;
    drone_pose_stamped_t cap_pose;
} inference_args_t;

static PI_FC_L1 co_fn_ctx_t inference_ctx;
CO_FN_DECLARE(inference_task);

CO_FN_BEGIN(camera_callback, frame_t *, camera_frame)
{
    static PI_FC_L1 bool camera_started = false;
    static PI_FC_L1 inference_args_t inference_args;
    static PI_FC_L1 co_event_t frame_done;
    static PI_FC_L1 co_event_t inference_done;
    static PI_FC_L1 uint32_t cap_us;
    static PI_FC_L1 uint32_t pose_age_us;
    static PI_FC_L1 drone_pose_stamped_t cap_pose;

    cap_us      = time_get_us();
    cap_pose    = latest_pose;
    pose_age_us = has_latest_pose ? (cap_us - latest_pose_rx_us) : 0;

    if (camera_started) {
        while (!co_event_is_done(&inference_done)) {
            CO_WAIT(&inference_done);
        }
    }
    camera_started = true;

    inference_args = (inference_args_t){
        .camera_frame = camera_frame,
        .frame_done   = co_event_init(&frame_done),
        .cap_us       = cap_us,
        .pose_age_us  = pose_age_us,
        .cap_pose     = cap_pose,
    };
    co_fn_push_start(&inference_ctx, inference_task, &inference_args, co_event_init(&inference_done));
    CO_WAIT(&frame_done);
}
CO_FN_END()

CO_FN_BEGIN(inference_task, inference_args_t *, inference_args)
{
    static PI_FC_L1 frame_t *camera_frame;
    static PI_FC_L1 pi_task_t *frame_done;
    static PI_FC_L1 uint32_t task_cap_us;
    static PI_FC_L1 uint32_t task_pose_age_us;
    static PI_FC_L1 drone_pose_stamped_t task_cap_pose;
    static PI_FC_L1 co_event_t network_done;
    static PI_FC_L1 co_event_t cpx_tx_done;
    static PI_FC_L1 float network_output[NETWORK_OUTPUT_COUNT];

    camera_frame     = inference_args->camera_frame;
    frame_done       = inference_args->frame_done;
    task_cap_us      = inference_args->cap_us;
    task_pose_age_us = inference_args->pose_age_us;
    task_cap_pose    = inference_args->cap_pose;

    network_run_async(camera_frame->buffer, l2_buffer, l2_buffer, l2_buffer_size, 0, &cluster, frame_done, co_event_init(&network_done));
    CO_WAIT(&network_done);
    network_dequantize_output(l2_buffer, network_output);

    pose_inference_packet_t *pkt = (pose_inference_packet_t *)cpx_req->payload;
    pkt->pose        = task_cap_pose;
    pkt->x           = network_output[0];
    pkt->y           = network_output[1];
    pkt->z           = network_output[2];
    pkt->phi         = network_output[3];
    pkt->gap_cnn_us  = time_get_us() - task_cap_us;
    pkt->pose_age_us = task_pose_age_us;

    cpx_send_req_set_head_length(cpx_req, sizeof(pose_inference_packet_t));
    cpx_send_async(&cpx, cpx_req, co_event_init(&cpx_tx_done));
    CO_WAIT(&cpx_tx_done);
}
CO_FN_END()
#endif /* INFERENCE_ENABLE */

/* Fixed-size 4-byte sliding-window UART receiver (zero buffer overflow risk) */
CO_FN_BEGIN(pose_uart_rx_task, void *, arg)
{
    static PI_FC_L1 co_event_t uart_done;
#if !INFERENCE_ENABLE
    static PI_FC_L1 co_event_t cpx_done;

    /* Send 1 boot-alive packet (rx_seq=0, timestamp=0) once CPX is ready */
    state_wifi_packet_t *boot_pkt = (state_wifi_packet_t *)cpx_req->payload;
    memset(boot_pkt, 0, sizeof(*boot_pkt));
    cpx_send_req_set_head_length(cpx_req, sizeof(state_wifi_packet_t));
    cpx_send_async(&cpx, cpx_req, co_event_init(&cpx_done));
    CO_WAIT(&cpx_done);
#endif

    while (true) {
        uart_read_async(&uart, rx_hdr, 4, co_event_init(&uart_done));
        CO_WAIT(&uart_done);

        while (memcmp(rx_hdr, UART_POSE_MAGIC_HEADER, 4) != 0) {
            uart_read_async(&uart, rx_byte, 1, co_event_init(&uart_done));
            CO_WAIT(&uart_done);
            rx_hdr[0] = rx_hdr[1];
            rx_hdr[1] = rx_hdr[2];
            rx_hdr[2] = rx_hdr[3];
            rx_hdr[3] = rx_byte[0];
        }

        uart_read_async(&uart, &rx_pose_buf, sizeof(drone_pose_stamped_t), co_event_init(&uart_done));
        CO_WAIT(&uart_done);

        latest_pose = rx_pose_buf;
#if INFERENCE_ENABLE
        latest_pose_rx_us = time_get_us();
        has_latest_pose   = true;
#endif
        uart_rx_seq++;

#if !INFERENCE_ENABLE
        state_wifi_packet_t *pkt = (state_wifi_packet_t *)cpx_req->payload;
        pkt->rx_seq = uart_rx_seq;
        pkt->pose   = latest_pose;

        cpx_send_req_set_head_length(cpx_req, sizeof(state_wifi_packet_t));
        cpx_send_async(&cpx, cpx_req, co_event_init(&cpx_done));
        CO_WAIT(&cpx_done);
#endif
    }
}
CO_FN_END()

static void main_task(void)
{
    soc_init();
    uart_init(&uart);

    cpx_init(&cpx);
#if INFERENCE_ENABLE
    cpx_req = cpx_send_req_alloc(sizeof(pose_inference_packet_t));
#else
    cpx_req = cpx_send_req_alloc(sizeof(state_wifi_packet_t));
#endif
    cpx_req->header = CPX_HEADER_INIT(CPX_T_WIFI_HOST, CPX_F_APP);

#if INFERENCE_ENABLE
    camera_init(&camera, camera_callback);
    camera_init_frames_alloc(&camera);
    cluster_init(&cluster);
    mem_init();
    network_init();

    l2_buffer_size = NETWORK_L2_BUFFER_SIZE;
    l2_buffer = pi_l2_malloc(l2_buffer_size);
    if (!l2_buffer) {
        pmsis_exit(-1);
    }
#endif

    trace_init();

    cpx_start(&cpx);
    co_fn_push_start(&uart_rx_ctx, pose_uart_rx_task, NULL, NULL);
#if INFERENCE_ENABLE
    camera_start(&camera);
#endif

    while (true) {
        pi_yield();
    }
}

int main(void)
{
    return pmsis_kickoff((void *)main_task);
}
