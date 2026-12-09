#include "vcu_control.h"

#include <string.h>

static int16_t abs_i16(int16_t v) {
    return (v < 0) ? (int16_t)(-v) : v;
}

int16_t vcu_wrap_angle_180(int32_t diff_deg) {
    while (diff_deg > 180) {
        diff_deg -= 360;
    }
    while (diff_deg < -180) {
        diff_deg += 360;
    }
    return (int16_t)diff_deg;
}

static void emit_frame(const vcu_state_t *vcu, const can_frame_t *frame) {
    if (vcu->tx_cb != NULL) {
        vcu->tx_cb(frame, vcu->tx_ctx);
    }
}

static void emit_veh_req(const vcu_state_t *vcu, vcu_cmd_type_t cmd, uint8_t value) {
    can_frame_t f;
    if (can_encode_veh_request(cmd, value, &f)) {
        emit_frame(vcu, &f);
    }
}

static void set_indicator_lamps(vcu_state_t *vcu, bool left_on, bool right_on) {
    if (!left_on && !right_on) {
        if (vcu->left_lamp_on || vcu->right_lamp_on) {
            emit_veh_req(vcu, VCU_CMD_INDICATOR, (uint8_t)IND_CMD_DISABLE_BOTH);
            vcu->left_lamp_on  = false;
            vcu->right_lamp_on = false;
        }
        return;
    }

    if (left_on != vcu->left_lamp_on) {
        emit_veh_req(vcu, VCU_CMD_INDICATOR,
                     (uint8_t)(left_on ? IND_CMD_LEFT_ON : IND_CMD_LEFT_OFF));
        vcu->left_lamp_on = left_on;
    }
    if (right_on != vcu->right_lamp_on) {
        emit_veh_req(vcu, VCU_CMD_INDICATOR,
                     (uint8_t)(right_on ? IND_CMD_RIGHT_ON : IND_CMD_RIGHT_OFF));
        vcu->right_lamp_on = right_on;
    }
}

void vcu_init(vcu_state_t *vcu, vcu_can_tx_cb_t tx_cb, void *tx_ctx) {
    if (vcu == NULL) {
        return;
    }
    memset(vcu, 0, sizeof(*vcu));
    vcu->selected_mode = RIDE_MODE_FORWARD;
    vcu->tx_cb         = tx_cb;
    vcu->tx_ctx        = tx_ctx;
}

bool vcu_on_can_rx(vcu_state_t *vcu, const can_frame_t *frame, uint32_t now_ms) {
    if (vcu == NULL || frame == NULL) {
        return false;
    }

    if (frame->id == CAN_ID_VEH_STATUS_1) {
        veh_status1_t s1;
        if (!can_decode_status1(frame, &s1)) {
            return false;
        }
        vcu->status1     = s1;
        vcu->has_status1 = true;
        vcu->last_rx_ms  = now_ms;
        return true;
    }

    if (frame->id == CAN_ID_VEH_STATUS_2) {
        veh_status2_t s2;
        if (!can_decode_status2(frame, &s2)) {
            return false;
        }
        vcu->status2     = s2;
        vcu->has_status2 = true;
        vcu->last_rx_ms  = now_ms;

        if (!vcu->yaw_initialized) {
            vcu->ref_yaw_deg     = s2.yaw_deg;
            vcu->prev_yaw_deg    = s2.yaw_deg;
            vcu->yaw_initialized = true;
        }
        return true;
    }

    return false;
}

static void update_horn_and_brake(vcu_state_t *vcu) {
    /* 1. Horn Control: active only while horn button is pressed */
    bool want_horn = vcu->status1.horn_pressed;
    if (want_horn != vcu->horn_on) {
        vcu->horn_on = want_horn;
        emit_veh_req(vcu, VCU_CMD_HORN, want_horn ? 1U : 0U);
    }

    /* 2. Brake Indication: active if left, right, or both brake levers pressed */
    vcu_lamp_cmd_t want_lamp = (vcu->status1.brakes != BRAKE_NONE) ? LAMP_BRAKE_ON : LAMP_OFF;
    if (want_lamp != vcu->lamp_cmd) {
        vcu->lamp_cmd = want_lamp;
        emit_veh_req(vcu, VCU_CMD_TAIL_BRAKE, (uint8_t)want_lamp);
    }
}

static void update_safety_states(vcu_state_t *vcu, uint32_t now_ms) {
    /* RX Watchdog (> 1000 ms stale -> failsafe Neutral) */
    if ((vcu->has_status1 || vcu->has_status2) &&
        ((uint32_t)(now_ms - vcu->last_rx_ms) > VCU_RX_TIMEOUT_MS)) {
        vcu->comm_timeout = true;
    } else {
        vcu->comm_timeout = false;
    }

    /* 5. Sidestand Safety: immobilize upon reaching standstill if engaged */
    if (vcu->status1.sidestand_engaged) {
        if (vcu->status2.speed_kmph == 0U) {
            vcu->sidestand_immobilized = true;
        }
    } else {
        vcu->sidestand_immobilized = false;
    }

    /* 6. Fallen Vehicle Safety: tilt > 30 deg from upright */
    bool fallen_now = (abs_i16(vcu->status2.roll_deg) > VCU_FALL_TILT_DEG) ||
                      (abs_i16(vcu->status2.pitch_deg) > VCU_FALL_TILT_DEG);
    vcu->vehicle_fallen = fallen_now;
}

static void update_indicators(vcu_state_t *vcu, uint32_t now_ms) {
    vcu_ind_mode_t prev_mode = vcu->ind_mode;

    /* 6. Fallen vehicle overrides indicators to Hazard Lights */
    if (vcu->vehicle_fallen) {
        vcu->ind_mode    = IND_MODE_HAZARD;
        vcu->ind_is_auto = false;
    } else {
        /* Clear hazard once vehicle is upright again and re-zero yaw reference */
        if (vcu->ind_mode == IND_MODE_HAZARD) {
            vcu->ind_mode = IND_MODE_OFF;
            if (vcu->yaw_initialized) {
                vcu->ref_yaw_deg = vcu->status2.yaw_deg;
            }
        }

        /* 3. Manual Indicator Control (rising edge on switch) */
        vcu_ind_switch_t sw = vcu->status1.ind_switch;
        if (sw != vcu->prev_ind_switch) {
            if (sw == IND_SW_LEFT) {
                vcu->ind_mode    = IND_MODE_LEFT;
                vcu->ind_is_auto = false;
            } else if (sw == IND_SW_RIGHT) {
                vcu->ind_mode    = IND_MODE_RIGHT;
                vcu->ind_is_auto = false;
            } else if (sw == IND_SW_CENTER) {
                vcu->ind_mode    = IND_MODE_OFF;
                vcu->ind_is_auto = false;
                if (vcu->yaw_initialized) {
                    vcu->ref_yaw_deg = vcu->status2.yaw_deg;
                }
            }
        }
        vcu->prev_ind_switch = sw;

        /* 7. Automatic Turn Indicator (IMU Roll + Relative Yaw, no fixed zero) */
        if (vcu->has_status2 && vcu->yaw_initialized) {
            int16_t roll      = vcu->status2.roll_deg;
            int16_t yaw       = vcu->status2.yaw_deg;
            int16_t yaw_delta = vcu_wrap_angle_180((int32_t)yaw - (int32_t)vcu->ref_yaw_deg);
            int16_t yaw_step  = vcu_wrap_angle_180((int32_t)yaw - (int32_t)vcu->prev_yaw_deg);

            if (vcu->ind_mode == IND_MODE_OFF) {
                if (roll <= -VCU_AUTO_ROLL_ON_DEG || yaw_delta <= -VCU_AUTO_YAW_ON_DEG) {
                    vcu->ind_mode         = IND_MODE_LEFT;
                    vcu->ind_is_auto      = true;
                    vcu->straight_samples = 0U;
                } else if (roll >= VCU_AUTO_ROLL_ON_DEG || yaw_delta >= VCU_AUTO_YAW_ON_DEG) {
                    vcu->ind_mode         = IND_MODE_RIGHT;
                    vcu->ind_is_auto      = true;
                    vcu->straight_samples = 0U;
                }
            } else if (vcu->ind_is_auto) {
                /* Auto-deactivate when upright and yaw has stabilized */
                if (abs_i16(roll) <= VCU_AUTO_ROLL_OFF_DEG &&
                    abs_i16(yaw_step) <= VCU_AUTO_YAW_STABLE_DEG) {
                    if (vcu->straight_samples < 255U) {
                        vcu->straight_samples++;
                    }
                    if (vcu->straight_samples >= 2U) {
                        vcu->ind_mode         = IND_MODE_OFF;
                        vcu->ind_is_auto      = false;
                        vcu->ref_yaw_deg      = yaw;
                        vcu->straight_samples = 0U;
                    }
                } else {
                    vcu->straight_samples = 0U;
                }
            }
            vcu->prev_yaw_deg = yaw;
        }
    }

    /* Non-blocking 300ms ON / 300ms OFF blinker */
    if (vcu->ind_mode == IND_MODE_OFF) {
        vcu->blink_phase_on = false;
        set_indicator_lamps(vcu, false, false);
        return;
    }

    if (prev_mode != vcu->ind_mode) {
        /* Immediately turn lamp ON when entering an active mode */
        vcu->blink_phase_on = true;
        vcu->blink_last_ms  = now_ms;
    } else if ((uint32_t)(now_ms - vcu->blink_last_ms) >= VCU_BLINK_PERIOD_MS) {
        vcu->blink_phase_on = !vcu->blink_phase_on;
        vcu->blink_last_ms  = now_ms;
    }

    bool want_left  = vcu->blink_phase_on &&
                      (vcu->ind_mode == IND_MODE_LEFT || vcu->ind_mode == IND_MODE_HAZARD);
    bool want_right = vcu->blink_phase_on &&
                      (vcu->ind_mode == IND_MODE_RIGHT || vcu->ind_mode == IND_MODE_HAZARD);
    set_indicator_lamps(vcu, want_left, want_right);
}

static void update_motoring(vcu_state_t *vcu, uint32_t now_ms) {
    /* 4. Start-button rising edge toggles Forward <-> Reverse */
    if (vcu->status1.start_pressed && !vcu->prev_start_pressed) {
        vcu->selected_mode = (vcu->selected_mode == RIDE_MODE_FORWARD)
                                 ? RIDE_MODE_REVERSE
                                 : RIDE_MODE_FORWARD;
    }
    vcu->prev_start_pressed = vcu->status1.start_pressed;

    motor_request_t req;
    if (vcu->vehicle_fallen || vcu->sidestand_immobilized || vcu->comm_timeout ||
        !vcu->has_status1) {
        req.ride_mode         = RIDE_MODE_NEUTRAL;
        req.target_speed_kmph = 0U;
    } else {
        req.ride_mode = vcu->selected_mode;
        if (vcu->status1.throttle > 0) {
            req.target_speed_kmph = (vcu->selected_mode == RIDE_MODE_FORWARD)
                                        ? VCU_FWD_SPEED_KMPH
                                        : VCU_REV_SPEED_KMPH;
        } else {
            req.target_speed_kmph = 0U;
        }
    }

    vcu->last_motor_req = req;

    /* Publish cyclic CAN 0x306 every 100 ms (10 Hz) */
    if (!vcu->motor_tx_initialized ||
        ((uint32_t)(now_ms - vcu->last_motor_tx_ms) >= VCU_MOTOR_TX_PERIOD_MS)) {
        can_frame_t f;
        if (can_encode_motor_request(&req, &f)) {
            emit_frame(vcu, &f);
        }
        vcu->last_motor_tx_ms     = now_ms;
        vcu->motor_tx_initialized = true;
    }
}

void vcu_step(vcu_state_t *vcu, uint32_t now_ms) {
    if (vcu == NULL) {
        return;
    }
    update_safety_states(vcu, now_ms);
    update_horn_and_brake(vcu);
    update_indicators(vcu, now_ms);
    update_motoring(vcu, now_ms);
}
