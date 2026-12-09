#ifndef EV_VCU_CAN_PROTOCOL_H
#define EV_VCU_CAN_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* Standard 11-bit CAN Frame IDs */
#define CAN_ID_VEH_STATUS_1   0x300U  /* Vehicle -> VCU (Cyclic 100 ms / 10 Hz) */
#define CAN_ID_VEH_STATUS_2   0x301U  /* Vehicle -> VCU (Cyclic 100 ms / 10 Hz) */
#define CAN_ID_VEH_REQUEST    0x305U  /* VCU -> Vehicle (Event-driven actuators) */
#define CAN_ID_MOTOR_REQUEST  0x306U  /* VCU -> Vehicle (Cyclic 100 ms / 10 Hz) */

/* Actuator Command Types (CAN 0x305 Byte 0) */
typedef enum {
    VCU_CMD_HORN          = 0x01U,
    VCU_CMD_HIGH_BEAM     = 0x02U,
    VCU_CMD_TAIL_BRAKE    = 0x03U,
    VCU_CMD_INDICATOR     = 0x04U,
    VCU_CMD_STEERING      = 0x05U,
    VCU_CMD_MANUAL_BRAKE  = 0x06U
} vcu_cmd_type_t;

/* Brake Lever Input (CAN 0x300 Byte 1) */
typedef enum {
    BRAKE_NONE  = 0U,
    BRAKE_LEFT  = 1U,
    BRAKE_RIGHT = 2U,
    BRAKE_BOTH  = 3U
} vcu_brake_input_t;

/* Indicator Switch Input (CAN 0x300 Byte 2) */
typedef enum {
    IND_SW_NONE   = 0U,
    IND_SW_LEFT   = 1U,
    IND_SW_RIGHT  = 2U,
    IND_SW_CENTER = 3U
} vcu_ind_switch_t;

/* Tail / Brake Lamp Command Data (CAN 0x305 Cmd 0x03 Byte 1) */
typedef enum {
    LAMP_OFF        = 0U,
    LAMP_TAIL_ONLY  = 1U,
    LAMP_BRAKE_ON   = 2U
} vcu_lamp_cmd_t;

/* Indicator Lamp Command Data (CAN 0x305 Cmd 0x04 Byte 1) */
typedef enum {
    IND_CMD_DISABLE_BOTH = 0U,
    IND_CMD_LEFT_ON      = 1U,
    IND_CMD_RIGHT_ON     = 2U,
    IND_CMD_LEFT_OFF     = 3U,
    IND_CMD_RIGHT_OFF    = 4U
} vcu_ind_cmd_t;

/* Riding Mode (CAN 0x301 Byte 0 & CAN 0x306 Byte 0) */
typedef enum {
    RIDE_MODE_NEUTRAL   = 0U,
    RIDE_MODE_FORWARD   = 1U,
    RIDE_MODE_REVERSE   = 2U,
    RIDE_MODE_HOLD_UP   = 3U,
    RIDE_MODE_HOLD_DOWN = 4U
} vcu_ride_mode_t;

/* Raw 8-byte CAN 2.0B frame */
typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} can_frame_t;

/* Decoded Vehicle Status 1 (CAN 0x300) */
typedef struct {
    bool              horn_pressed;
    vcu_brake_input_t brakes;
    vcu_ind_switch_t  ind_switch;
    int8_t            throttle;
    bool              sidestand_engaged;
    bool              start_pressed;
} veh_status1_t;

/* Decoded Vehicle Status 2 (CAN 0x301) */
typedef struct {
    vcu_ride_mode_t ride_mode;
    uint8_t         speed_kmph;
    int16_t         roll_deg;   /* -180 to +180 degrees (little-endian on wire) */
    int16_t         pitch_deg;  /* -180 to +180 degrees (little-endian on wire) */
    int16_t         yaw_deg;    /* -180 to +180 degrees (little-endian on wire) */
} veh_status2_t;

/* Decoded/Encoded Motoring Request (CAN 0x306) */
typedef struct {
    vcu_ride_mode_t ride_mode;
    uint8_t         target_speed_kmph; /* Clamped to [0..5] kmph */
} motor_request_t;

/* Encode / Decode API (returns true on valid frame/parameters) */
bool can_encode_status1(const veh_status1_t *in, can_frame_t *out);
bool can_decode_status1(const can_frame_t *in, veh_status1_t *out);

bool can_encode_status2(const veh_status2_t *in, can_frame_t *out);
bool can_decode_status2(const can_frame_t *in, veh_status2_t *out);

bool can_encode_veh_request(vcu_cmd_type_t cmd, uint8_t value, can_frame_t *out);
bool can_encode_motor_request(const motor_request_t *in, can_frame_t *out);
bool can_decode_motor_request(const can_frame_t *in, motor_request_t *out);

#endif /* EV_VCU_CAN_PROTOCOL_H */
