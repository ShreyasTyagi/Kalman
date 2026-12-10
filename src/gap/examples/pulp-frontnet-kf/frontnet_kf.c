/*
 * frontnet_kf.c — Exact 1:1 C port of server/frontnet_kf.py and
 * compute_subject_pose_in_odom_frame() from server/kalman_server.py.
 */

#include "frontnet_kf.h"

#include <math.h>

#define KF_PI_F 3.14159265358979323846f

static float normalize_angle(float alpha)
{
    alpha = fmodf(alpha, 2.0f * KF_PI_F);

    if (alpha > KF_PI_F) {
        alpha -= 2.0f * KF_PI_F;
    } else if (alpha < -KF_PI_F) {
        alpha += 2.0f * KF_PI_F;
    }

    return alpha;
}

static void kf_d1_update(kf_d1_t *kf, float x_new, float dt)
{
    const float q_vv = kf->q_vv * (dt * dt);

    const float x_    = kf->state.x + kf->state.v * dt;
    const float v_    = kf->state.v;
    const float p_xx_ = kf->state.p_xx + 2.0f * kf->state.p_xv * dt + kf->state.p_vv * (dt * dt);
    const float p_xv_ = kf->state.p_xv + kf->state.p_vv * dt;
    const float p_vv_ = kf->state.p_vv + q_vv;

    float y = x_new - x_;
    const float s = kf->r_xx + p_xx_;

    if (kf->angle) {
        y = normalize_angle(y);
    }

    kf->state.x    = x_ + y * p_xx_ / s;
    kf->state.v    = v_ + y * p_xv_ / s;
    kf->state.p_xx = p_xx_ - p_xx_ * p_xx_ / s;
    kf->state.p_xv = p_xv_ - p_xx_ * p_xv_ / s;
    kf->state.p_vv = p_vv_ - p_xv_ * p_xv_ / s;
}

void frontnet_kf_init(frontnet_kf_t *kf)
{
    *kf = (frontnet_kf_t){
        .bypass_filter   = false,
        .has_last_update = false,
        .last_update_us  = 0,
        .x = {
            .angle = false,
            .r_xx  = 0.012f,
            .q_vv  = 16.0f,
            .state = {.x = 0.0f, .v = 0.0f, .p_xx = 100.0f, .p_xv = 0.0f, .p_vv = 10.0f},
        },
        .y = {
            .angle = false,
            .r_xx  = 0.012f,
            .q_vv  = 16.0f,
            .state = {.x = 0.0f, .v = 0.0f, .p_xx = 100.0f, .p_xv = 0.0f, .p_vv = 10.0f},
        },
        .z = {
            .angle = false,
            .r_xx  = 0.024f,
            .q_vv  = 6.0f,
            .state = {.x = 0.0f, .v = 0.0f, .p_xx = 100.0f, .p_xv = 0.0f, .p_vv = 10.0f},
        },
        .phi = {
            .angle = true,
            .r_xx  = 0.080f,
            .q_vv  = 16.0f,
            .state = {.x = 0.0f, .v = 0.0f, .p_xx = 10.0f, .p_xv = 0.0f, .p_vv = 10.0f},
        },
    };
}

void compute_subject_pose_in_odom_frame(
    float drone_x, float drone_y, float drone_z, float drone_yaw,
    float inf_x, float inf_y, float inf_z, float inf_phi,
    kf_pose_t *out_pose)
{
    const float cos_y = cosf(drone_yaw);
    const float sin_y = sinf(drone_yaw);

    out_pose->x   = drone_x + cos_y * inf_x - sin_y * inf_y;
    out_pose->y   = drone_y + sin_y * inf_x + cos_y * inf_y;
    out_pose->z   = drone_z + inf_z;
    out_pose->yaw = drone_yaw + inf_phi + KF_PI_F;
}

void frontnet_kf_update(
    frontnet_kf_t *kf,
    const kf_pose_t *subject_pose,
    uint32_t timestamp_us,
    kf_odom_t *out_odom)
{
    if (kf->bypass_filter) {
        out_odom->x    = subject_pose->x;
        out_odom->y    = subject_pose->y;
        out_odom->z    = subject_pose->z;
        out_odom->yaw  = subject_pose->yaw;
        out_odom->vx   = 0.0f;
        out_odom->vy   = 0.0f;
        out_odom->vz   = 0.0f;
        out_odom->vyaw = 0.0f;
        return;
    }

    float dt = 0.0f;
    if (kf->has_last_update) {
        dt = (float)(timestamp_us - kf->last_update_us) * 1e-6f;
    }

    kf_d1_update(&kf->x, subject_pose->x, dt);
    kf_d1_update(&kf->y, subject_pose->y, dt);
    kf_d1_update(&kf->z, subject_pose->z, dt);
    kf_d1_update(&kf->phi, subject_pose->yaw, dt);

    kf->last_update_us  = timestamp_us;
    kf->has_last_update = true;

    out_odom->x    = kf->x.state.x;
    out_odom->y    = kf->y.state.x;
    out_odom->z    = kf->z.state.x;
    out_odom->yaw  = kf->phi.state.x;
    out_odom->vx   = kf->x.state.v;
    out_odom->vy   = kf->y.state.v;
    out_odom->vz   = kf->z.state.v;
    out_odom->vyaw = kf->phi.state.v;
}
