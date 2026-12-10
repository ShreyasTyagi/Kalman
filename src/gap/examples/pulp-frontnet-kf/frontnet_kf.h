/*
 * frontnet_kf.h — Exact 1:1 C port of server/frontnet_kf.py and
 * compute_subject_pose_in_odom_frame() from server/kalman_server.py
 * (originally from idsia-robotics/nanocockpit).
 */

#ifndef __FRONTNET_KF_H__
#define __FRONTNET_KF_H__

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x;    /* Position [m] or [rad] */
    float v;    /* Velocity [m/s] or [rad/s] */
    float p_xx; /* Position variance */
    float p_vv; /* Velocity variance */
    float p_xv; /* Position-velocity covariance */
} kf_d1_state_t;

typedef struct {
    bool          angle; /* Normalize innovation to [-pi, pi] */
    float         r_xx;  /* Observation noise variance */
    float         q_vv;  /* Process noise variance (acceleration) */
    kf_d1_state_t state; /* Current state estimate */
} kf_d1_t;

typedef struct {
    kf_d1_t  x;
    kf_d1_t  y;
    kf_d1_t  z;
    kf_d1_t  phi;
    bool     bypass_filter;
    bool     has_last_update;
    uint32_t last_update_us;
} frontnet_kf_t;

typedef struct {
    float x;
    float y;
    float z;
    float yaw;
} kf_pose_t;

typedef struct {
    float x;
    float y;
    float z;
    float yaw;
    float vx;
    float vy;
    float vz;
    float vyaw;
} kf_odom_t;

void frontnet_kf_init(frontnet_kf_t *kf);

void compute_subject_pose_in_odom_frame(
    float drone_x, float drone_y, float drone_z, float drone_yaw,
    float inf_x, float inf_y, float inf_z, float inf_phi,
    kf_pose_t *out_pose
);

void frontnet_kf_update(
    frontnet_kf_t *kf,
    const kf_pose_t *subject_pose,
    uint32_t timestamp_us,
    kf_odom_t *out_odom
);

#endif /* __FRONTNET_KF_H__ */
