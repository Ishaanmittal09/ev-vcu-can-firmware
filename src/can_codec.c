#include "can_protocol.h"

#include <string.h>

static void pack_i16_le(uint8_t *dst, int16_t val) {
    uint16_t u = (uint16_t)val;
    dst[0]     = (uint8_t)(u & 0xFFU);
    dst[1]     = (uint8_t)((u >> 8U) & 0xFFU);
}

static int16_t unpack_i16_le(const uint8_t *src) {
    uint16_t u = (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8U));
    return (int16_t)u;
}

bool can_encode_status1(const veh_status1_t *in, can_frame_t *out) {
    if (in == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->id      = CAN_ID_VEH_STATUS_1;
    out->dlc     = 8U;
    out->data[0] = in->horn_pressed ? 1U : 0U;
    out->data[1] = (uint8_t)in->brakes;
    out->data[2] = (uint8_t)in->ind_switch;
    out->data[3] = (uint8_t)in->throttle;
    out->data[4] = in->sidestand_engaged ? 1U : 0U;
    out->data[5] = in->start_pressed ? 1U : 0U;
    return true;
}

bool can_decode_status1(const can_frame_t *in, veh_status1_t *out) {
    if (in == NULL || out == NULL || in->id != CAN_ID_VEH_STATUS_1 || in->dlc < 6U) {
        return false;
    }
    out->horn_pressed      = (in->data[0] != 0U);
    out->brakes            = (vcu_brake_input_t)(in->data[1] & 0x03U);
    out->ind_switch        = (vcu_ind_switch_t)(in->data[2] & 0x03U);
    out->throttle          = (int8_t)in->data[3];
    out->sidestand_engaged = (in->data[4] != 0U);
    out->start_pressed     = (in->data[5] != 0U);
    return true;
}

bool can_encode_status2(const veh_status2_t *in, can_frame_t *out) {
    if (in == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->id      = CAN_ID_VEH_STATUS_2;
    out->dlc     = 8U;
    out->data[0] = (uint8_t)in->ride_mode;
    out->data[1] = in->speed_kmph;
    pack_i16_le(&out->data[2], in->roll_deg);
    pack_i16_le(&out->data[4], in->pitch_deg);
    pack_i16_le(&out->data[6], in->yaw_deg);
    return true;
}

bool can_decode_status2(const can_frame_t *in, veh_status2_t *out) {
    if (in == NULL || out == NULL || in->id != CAN_ID_VEH_STATUS_2 || in->dlc < 8U) {
        return false;
    }
    out->ride_mode  = (vcu_ride_mode_t)in->data[0];
    out->speed_kmph = in->data[1];
    out->roll_deg   = unpack_i16_le(&in->data[2]);
    out->pitch_deg  = unpack_i16_le(&in->data[4]);
    out->yaw_deg    = unpack_i16_le(&in->data[6]);
    return true;
}

bool can_encode_veh_request(vcu_cmd_type_t cmd, uint8_t value, can_frame_t *out) {
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->id      = CAN_ID_VEH_REQUEST;
    out->dlc     = 2U;
    out->data[0] = (uint8_t)cmd;
    out->data[1] = value;
    return true;
}

bool can_encode_motor_request(const motor_request_t *in, can_frame_t *out) {
    if (in == NULL || out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->id      = CAN_ID_MOTOR_REQUEST;
    out->dlc     = 8U;
    out->data[0] = (uint8_t)in->ride_mode;
    out->data[1] = (in->target_speed_kmph > 5U) ? 5U : in->target_speed_kmph;
    return true;
}

bool can_decode_motor_request(const can_frame_t *in, motor_request_t *out) {
    if (in == NULL || out == NULL || in->id != CAN_ID_MOTOR_REQUEST || in->dlc < 2U) {
        return false;
    }
    out->ride_mode         = (vcu_ride_mode_t)in->data[0];
    out->target_speed_kmph = in->data[1];
    return true;
}
