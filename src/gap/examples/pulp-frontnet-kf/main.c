/*
 * main.c — Onboard Frontnet + 1:1 Server Kalman Filter on GAP8 (AI-deck 1.1).
 *
 * No Wi-Fi/server inference streaming:
 *  1. Receives 24 B drone pose ("\x90\x19\x08\x33" + ts, x, y, z, yaw) from STM32 over UART1.
 *  2. Captures Himax camera frames and latches latest_pose at capture.
 *  3. Runs onboard INT8 PULP-Frontnet CNN + dequantization.
 *  4. Runs exact 1:1 world-frame transform + Frontnet Kalman filter on GAP8.
 *  5. Sends 44 B filtered world pose + per-stage GAP8 timing & FPS over UART1 to STM32.
 */

#include "config.h"
#include "camera.h"
#include "cluster.h"
#include "coroutine.h"
#include "debug.h"
#include "frontnet_kf.h"
#include "soc.h"
#include "time.h"
#include "trace.h"
#include "uart.h"

#include "mem.h"
#include "network.h"

#include <pmsis.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define UART_POSE_MAGIC_HEADER "\x90\x19\x08\x33"
#define UART_KF_MAGIC_HEADER   "\x90\x19\x08\x34"

/* 20-byte drone pose sent by STM32 after the 4-byte magic header */
typedef struct {
    uint32_t timestamp; /* STM32 FreeRTOS ticks [ms] */
    float    x;         /* world X [m]               */
    float    y;         /* world Y [m]               */
    float    z;         /* world Z [m]               */
    float    yaw;       /* world yaw [rad]           */
} __attribute__((packed)) drone_pose_stamped_t;

/* 44-byte filtered world pose + timing packet sent by GAP8 to STM32 over UART1 */
typedef struct {
    uint8_t  header[4];   /* "\x90\x19\x08\x34"                                */
    uint32_t src_ts_ms;   /* echoed STM32 timestamp latched at capture [ms]    */
    float    x;           /* filtered world X [m]                              */
    float    y;           /* filtered world Y [m]                              */
    float    z;           /* filtered world Z [m]                              */
    float    phi;         /* filtered world yaw [rad]                          */
    uint32_t crop_us;     /* camera capture done -> crop done [us]             */
    uint32_t cnn_us;      /* Frontnet CNN + dequantize [us]                    */
    uint32_t kf_us;       /* world transform + 1:1 KF [us]                     */
    uint32_t gap_proc_us; /* total GAP8 time: capture -> crop -> CNN -> KF [us]*/
    float    gap_fps;     /* frames processed per second on GAP8 (incl. KF)    */
} __attribute__((packed)) gap_kf_packet_t;

_Static_assert(sizeof(drone_pose_stamped_t) == 20, "drone_pose_stamped_t must be 20 bytes");
_Static_assert(sizeof(gap_kf_packet_t) == 44, "gap_kf_packet_t must be 44 bytes");

static uart_t       uart;
static camera_t     camera;
static pi_device_t  cluster;
static void        *l2_buffer;
static size_t       l2_buffer_size;

static PI_FC_L1 co_fn_ctx_t uart_rx_ctx;
static PI_FC_L1 co_fn_ctx_t inference_ctx;

/* L2 DMA buffers for GAP8 UDMA UART RX/TX (4-byte aligned) */
static PI_L2 uint8_t              rx_hdr[4]   __attribute__((aligned(4)));
static PI_L2 uint8_t              rx_byte[4]  __attribute__((aligned(4)));
static PI_L2 drone_pose_stamped_t rx_pose_buf __attribute__((aligned(4)));
static PI_L2 gap_kf_packet_t      tx_kf_pkt   __attribute__((aligned(4)));

static PI_FC_L1 drone_pose_stamped_t latest_pose;
static PI_FC_L1 frontnet_kf_t        kf;

/* GAP8 FPS measurement state (1-second window including KF) */
static PI_FC_L1 uint32_t fps_win_start_us = 0;
static PI_FC_L1 uint32_t fps_win_count    = 0;
static PI_FC_L1 uint32_t prev_kf_done_us  = 0;
static PI_FC_L1 float    gap_fps          = 0.0f;
static PI_FC_L1 bool     fps_win_ready    = false;

typedef struct {
    frame_t             *camera_frame;
    pi_task_t           *frame_done;
    uint32_t             frame_cap_us;
    uint32_t             crop_us;
    drone_pose_stamped_t cap_pose;
} inference_args_t;

CO_FN_DECLARE(inference_task);

CO_FN_BEGIN(camera_callback, frame_t *, camera_frame)
{
    static PI_FC_L1 bool camera_started = false;
    static PI_FC_L1 inference_args_t inference_args;
    static PI_FC_L1 co_event_t frame_done;
    static PI_FC_L1 co_event_t inference_done;
    static PI_FC_L1 uint32_t frame_cap_us;
    static PI_FC_L1 uint32_t crop_us;
    static PI_FC_L1 drone_pose_stamped_t cap_pose;

    frame_cap_us = camera_frame->frame_timestamp;
    crop_us      = time_get_us() - frame_cap_us;
    cap_pose     = latest_pose;

    if (camera_started) {
        while (!co_event_is_done(&inference_done)) {
            CO_WAIT(&inference_done);
        }
    }
    camera_started = true;

    inference_args = (inference_args_t){
        .camera_frame = camera_frame,
        .frame_done   = co_event_init(&frame_done),
        .frame_cap_us = frame_cap_us,
        .crop_us      = crop_us,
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
    static PI_FC_L1 uint32_t task_frame_cap_us;
    static PI_FC_L1 uint32_t task_crop_us;
    static PI_FC_L1 drone_pose_stamped_t task_cap_pose;
    static PI_FC_L1 co_event_t network_done;
    static PI_FC_L1 co_event_t uart_tx_done;
    static PI_FC_L1 float network_output[NETWORK_OUTPUT_COUNT];
    static PI_FC_L1 uint32_t t_cnn0, cnn_us;
    static PI_FC_L1 uint32_t t_kf0, t_kf_done, kf_us;
    static PI_FC_L1 uint32_t gap_proc_us;
    static PI_FC_L1 kf_pose_t subject_pose;
    static PI_FC_L1 kf_odom_t odom;

    camera_frame      = inference_args->camera_frame;
    frame_done        = inference_args->frame_done;
    task_frame_cap_us = inference_args->frame_cap_us;
    task_crop_us      = inference_args->crop_us;
    task_cap_pose     = inference_args->cap_pose;

    t_cnn0 = time_get_us();
    network_run_async(camera_frame->buffer, l2_buffer, l2_buffer, l2_buffer_size, 0, &cluster, frame_done, co_event_init(&network_done));
    CO_WAIT(&network_done);
    network_dequantize_output(l2_buffer, network_output);
    cnn_us = time_get_us() - t_cnn0;

    t_kf0 = time_get_us();
    compute_subject_pose_in_odom_frame(
        task_cap_pose.x, task_cap_pose.y, task_cap_pose.z, task_cap_pose.yaw,
        network_output[0], network_output[1], network_output[2], network_output[3],
        &subject_pose
    );
    frontnet_kf_update(&kf, &subject_pose, task_frame_cap_us, &odom);
    t_kf_done = time_get_us();
    kf_us       = t_kf_done - t_kf0;
    gap_proc_us = t_kf_done - task_frame_cap_us;

    /* 1-second windowed FPS including Frontnet + Kalman filter */
    if (fps_win_start_us == 0) {
        fps_win_start_us = task_frame_cap_us;
        fps_win_count    = 0;
    }
    fps_win_count++;
    uint32_t win_dt_us = t_kf_done - fps_win_start_us;
    if (win_dt_us >= 1000000u) {
        gap_fps          = (float)fps_win_count * 1000000.0f / (float)win_dt_us;
        fps_win_count    = 0;
        fps_win_start_us = t_kf_done;
        fps_win_ready    = true;
    } else if (!fps_win_ready && prev_kf_done_us != 0) {
        uint32_t inst_dt = t_kf_done - prev_kf_done_us;
        if (inst_dt > 0) {
            gap_fps = 1000000.0f / (float)inst_dt;
        }
    }
    prev_kf_done_us = t_kf_done;

    memcpy(tx_kf_pkt.header, UART_KF_MAGIC_HEADER, 4);
    tx_kf_pkt.src_ts_ms   = task_cap_pose.timestamp;
    tx_kf_pkt.x           = odom.x;
    tx_kf_pkt.y           = odom.y;
    tx_kf_pkt.z           = odom.z;
    tx_kf_pkt.phi         = odom.yaw;
    tx_kf_pkt.crop_us     = task_crop_us;
    tx_kf_pkt.cnn_us      = cnn_us;
    tx_kf_pkt.kf_us       = kf_us;
    tx_kf_pkt.gap_proc_us = gap_proc_us;
    tx_kf_pkt.gap_fps     = gap_fps;

    uart_write_async(&uart, &tx_kf_pkt, sizeof(tx_kf_pkt), co_event_init(&uart_tx_done));
    CO_WAIT(&uart_tx_done);
}
CO_FN_END()

/* Fixed-size 4-byte sliding-window UART receiver */
CO_FN_BEGIN(pose_uart_rx_task, void *, arg)
{
    static PI_FC_L1 co_event_t uart_done;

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
    }
}
CO_FN_END()

static void main_task(void)
{
    soc_init();
    uart_init(&uart);
    frontnet_kf_init(&kf);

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

    trace_init();

    co_fn_push_start(&uart_rx_ctx, pose_uart_rx_task, NULL, NULL);
    camera_start(&camera);

    while (true) {
        pi_yield();
    }
}

int main(void)
{
    return pmsis_kickoff((void *)main_task);
}
