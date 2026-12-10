/*
 * main.c — PULP-Frontnet world-frame telemetry app for GAP8 (AI-deck 1.1).
 *
 * 1. Receives STM32 !STA (state_msg_t, 32 B) over UART1 and updates latest_state.
 * 2. Runs onboard INT8 PULP-Frontnet inference on each Himax camera frame (~30 fps).
 * 3. When inference finishes, packages latest_state (32 B) + raw inference
 *    (x, y, z, phi, 16 B) into a 48 B CPX_F_APP packet and sends it over
 *    unidirectional CPX SPI -> NINA ESP32 -> Wi-Fi to the laptop server.
 */

#include "config.h"
#include "camera.h"
#include "cluster.h"
#include "coroutine.h"
#include "cpx/cpx.h"
#include "debug.h"
#include "soc.h"
#include "time.h"
#include "trace.h"
#include "uart.h"
#include "uart_protocol.h"

#include "mem.h"
#include "network.h"

#include <pmsis.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* 56-byte CPX_F_APP payload sent to Wi-Fi host after each inference */
typedef struct world_inference_packet_s {
    state_msg_t state;       /* 32 B: STM32 !STA latched at camera capture (includes timestamp) */
    float       x;           /*  4 B: raw Frontnet inference x [m]                              */
    float       y;           /*  4 B: raw Frontnet inference y [m]                              */
    float       z;           /*  4 B: raw Frontnet inference z [m]                              */
    float       phi;         /*  4 B: raw Frontnet inference phi [rad]                          */
    uint32_t    gap_cnn_us;  /*  4 B: camera_callback -> CPX TX [us]                            */
    uint32_t    pose_age_us; /*  4 B: UART RX -> camera_callback [us]                           */
} __attribute__((packed)) world_inference_packet_t;

_Static_assert(sizeof(state_msg_t) == 32, "state_msg_t must be 32 bytes");
_Static_assert(sizeof(world_inference_packet_t) == 56, "world_inference_packet_t must be 56 bytes");
_Static_assert((sizeof(world_inference_packet_t) % 4) == 0, "CPX SPI payload must be 4-byte multiple");

static uart_t uart;
static uart_protocol_t uart_protocol;
static camera_t camera;
static cpx_t cpx;
static cpx_send_req_t *cpx_req;
static pi_device_t cluster;

static PI_FC_L1 state_msg_t latest_state;
static PI_FC_L1 uint32_t    latest_state_rx_us = 0;
static PI_FC_L1 bool        has_latest_state   = false;

static void *l2_buffer;
static size_t l2_buffer_size;

typedef struct inference_args_s {
    frame_t    *camera_frame;
    pi_task_t  *frame_done;
    uint32_t    cap_us;
    uint32_t    pose_age_us;
    state_msg_t cap_state;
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
    static PI_FC_L1 state_msg_t cap_state;

    cap_us      = time_get_us();
    cap_state   = latest_state;
    pose_age_us = has_latest_state ? (cap_us - latest_state_rx_us) : 0;

    if (camera_started) {
        // Wait until previous inference + CPX TX has completed before starting a new one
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
        .cap_state    = cap_state,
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
    static PI_FC_L1 state_msg_t task_cap_state;
    static PI_FC_L1 co_event_t network_done;
    static PI_FC_L1 co_event_t cpx_tx_done;
    static PI_FC_L1 float network_output[NETWORK_OUTPUT_COUNT];

    camera_frame     = inference_args->camera_frame;
    frame_done       = inference_args->frame_done;
    task_cap_us      = inference_args->cap_us;
    task_pose_age_us = inference_args->pose_age_us;
    task_cap_state   = inference_args->cap_state;

    trace_set(TRACE_USER_0, true);
    network_run_async(camera_frame->buffer, l2_buffer, l2_buffer, l2_buffer_size, 0, &cluster, frame_done, co_event_init(&network_done));
    CO_WAIT(&network_done);

    network_dequantize_output(l2_buffer, network_output);
    trace_set(TRACE_USER_0, false);

    // Package STM32 state latched at capture + CNN output + GAP8 timing (56 B CPX packet)
    world_inference_packet_t *pkt = (world_inference_packet_t *)cpx_req->payload;
    pkt->state       = task_cap_state;
    pkt->x           = network_output[0];
    pkt->y           = network_output[1];
    pkt->z           = network_output[2];
    pkt->phi         = network_output[3];
    pkt->gap_cnn_us  = time_get_us() - task_cap_us;
    pkt->pose_age_us = task_pose_age_us;

    cpx_send_req_set_head_length(cpx_req, sizeof(world_inference_packet_t));
    cpx_send_async(&cpx, cpx_req, co_event_init(&cpx_tx_done));
    CO_WAIT(&cpx_tx_done);
}
CO_FN_END()

CO_FN_BEGIN(uart_callback, uart_msg_t *, message)
{
    if (memcmp(message->header, UART_STATE_MSG_HEADER, UART_HEADER_LENGTH) == 0) {
        latest_state       = message->state;
        latest_state_rx_us = time_get_us();
        has_latest_state   = true;
    }
}
CO_FN_END()

static void main_task(void) {
    soc_init();

    uart_init(&uart);
    uart_protocol_init(&uart_protocol, &uart, uart_callback);

    camera_init(&camera, camera_callback);
    camera_init_frames_alloc(&camera);

    cpx_init(&cpx);
    cpx_req = cpx_send_req_alloc(sizeof(world_inference_packet_t));
    cpx_req->header = CPX_HEADER_INIT(CPX_T_WIFI_HOST, CPX_F_APP);

    cluster_init(&cluster);

    mem_init();
    network_init();

    l2_buffer_size = NETWORK_L2_BUFFER_SIZE;
    l2_buffer = pi_l2_malloc(l2_buffer_size);
    VERBOSE_PRINT("Network:\t\t\t%s, %dB @ L2, 0x%08x\n", l2_buffer ? "OK" : "Failed", l2_buffer_size, l2_buffer);
    if (!l2_buffer) {
        pmsis_exit(-1);
    }

    memory_dump(&cluster);

    trace_init();

    VERBOSE_PRINT("\n\t *** Initialization done ***\n\n");

    uart_protocol_start(&uart_protocol);
    camera_start(&camera);
    cpx_start(&cpx);

    while (true) {
        pi_yield();
    }

    pmsis_exit(0);
}

int main(void) {
    VERBOSE_PRINT("\n\n\t *** PMSIS Kickoff ***\n\n");

    return pmsis_kickoff((void *)main_task);
}
