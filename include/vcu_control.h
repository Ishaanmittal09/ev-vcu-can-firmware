#ifndef EV_VCU_CONTROL_H
#define EV_VCU_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "can_protocol.h"

/* Timing & Safety Thresholds */
#define VCU_BLINK_PERIOD_MS       300U   /* Indicator 300ms ON / 300ms OFF */
#define VCU_MOTOR_TX_PERIOD_MS    100U   /* Cyclic 10Hz CAN 0x306 interval */
#define VCU_RX_TIMEOUT_MS        1000U   /* Failsafe Neutral if RX stale > 1s */

#define VCU_FWD_SPEED_KMPH          5U
#define VCU_REV_SPEED_KMPH          3U

#define VCU_FALL_TILT_DEG          30    /* |Roll| or |Pitch| > 30 deg -> Fallen */
#define VCU_AUTO_ROLL_ON_DEG       10    /* Leaning turn threshold */
#define VCU_AUTO_ROLL_OFF_DEG       5    /* Upright hysteresis threshold */
#define VCU_AUTO_YAW_ON_DEG        15    /* Upright turn relative yaw delta */
#define VCU_AUTO_YAW_STABLE_DEG     2    /* Max per-step yaw delta when straight */

typedef enum {
    IND_MODE_OFF = 0,
    IND_MODE_LEFT,
    IND_MODE_RIGHT,
    IND_MODE_HAZARD
} vcu_ind_mode_t;

/* Callback invoked whenever the VCU emits an outbound CAN frame (0x305 or 0x306). */
typedef void (*vcu_can_tx_cb_t)(const can_frame_t *frame, void *user_ctx);

typedef struct {
    /* Latest decoded vehicle inputs */
    veh_status1_t   status1;
    veh_status2_t   status2;
    bool            has_status1;
    bool            has_status2;
    uint32_t        last_rx_ms;

    /* Rising-edge detectors */
    bool            prev_start_pressed;
    vcu_ind_switch_t prev_ind_switch;

    /* Riding & safety interlocks */
    vcu_ride_mode_t selected_mode;        /* Forward or Reverse */
    bool            sidestand_immobilized;
    bool            vehicle_fallen;
    bool            comm_timeout;

    /* Actuator outputs (for change-only event TX on 0x305) */
    bool            horn_on;
    vcu_lamp_cmd_t  lamp_cmd;

    /* Indicator & 300ms blink state */
    vcu_ind_mode_t  ind_mode;
    bool            ind_is_auto;
    bool            blink_phase_on;
    uint32_t        blink_last_ms;
    bool            left_lamp_on;
    bool            right_lamp_on;

    /* Relative yaw tracking (no fixed zero offset) */
    bool            yaw_initialized;
    int16_t         ref_yaw_deg;
    int16_t         prev_yaw_deg;
    uint8_t         straight_samples;

    /* Cyclic motoring TX state (0x306 @ 10 Hz) */
    motor_request_t last_motor_req;
    uint32_t        last_motor_tx_ms;
    bool            motor_tx_initialized;

    /* Outbound CAN TX hook */
    vcu_can_tx_cb_t tx_cb;
    void           *tx_ctx;
} vcu_state_t;

/* Circular angle difference wrapped into [-180, +180] degrees. */
int16_t vcu_wrap_angle_180(int32_t diff_deg);

/* Initialize VCU state machine (zero dynamic allocation). */
void vcu_init(vcu_state_t *vcu, vcu_can_tx_cb_t tx_cb, void *tx_ctx);

/* Feed an incoming raw CAN frame (0x300 or 0x301) at timestamp `now_ms`. */
bool vcu_on_can_rx(vcu_state_t *vcu, const can_frame_t *frame, uint32_t now_ms);

/* Run one deterministic VCU update step at timestamp `now_ms` (e.g., every 10-50 ms). */
void vcu_step(vcu_state_t *vcu, uint32_t now_ms);

#endif /* EV_VCU_CONTROL_H */
