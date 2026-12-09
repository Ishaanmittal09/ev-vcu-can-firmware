#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "can_protocol.h"
#include "vcu_control.h"

static uint32_t g_asserts = 0U;
static uint32_t g_failed  = 0U;

#define ASSERT_TRUE(cond, msg)                                                           \
    do {                                                                                 \
        g_asserts++;                                                                     \
        if (!(cond)) {                                                                   \
            g_failed++;                                                                  \
            fprintf(stderr, "  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));          \
        }                                                                                \
    } while (0)

#define ASSERT_EQ(a, b, msg)                                                             \
    do {                                                                                 \
        g_asserts++;                                                                     \
        if ((a) != (b)) {                                                                \
            g_failed++;                                                                  \
            fprintf(stderr, "  [FAIL] %s:%d: %s (got %ld, exp %ld)\n",                   \
                    __FILE__, __LINE__, (msg), (long)(a), (long)(b));                    \
        }                                                                                \
    } while (0)

typedef struct {
    can_frame_t frames[64];
    uint32_t    count;
} tx_capture_t;

static void capture_tx(const can_frame_t *frame, void *ctx) {
    tx_capture_t *cap = (tx_capture_t *)ctx;
    if (cap->count < 64U) {
        cap->frames[cap->count++] = *frame;
    }
}

static void feed_status(vcu_state_t         *vcu,
                        const veh_status1_t *s1,
                        const veh_status2_t *s2,
                        uint32_t             now_ms) {
    can_frame_t f1, f2;
    can_encode_status1(s1, &f1);
    can_encode_status2(s2, &f2);
    vcu_on_can_rx(vcu, &f1, now_ms);
    vcu_on_can_rx(vcu, &f2, now_ms);
    vcu_step(vcu, now_ms);
}

static void test_can_codec(void) {
    printf("Test 1: CAN 2.0B codec & little-endian IMU packing...\n");

    veh_status1_t s1_in  = {true, BRAKE_BOTH, IND_SW_LEFT, 45, true, false};
    veh_status1_t s1_out = {0};
    can_frame_t   f      = {0};

    ASSERT_TRUE(can_encode_status1(&s1_in, &f), "encode 0x300");
    ASSERT_EQ(f.id, CAN_ID_VEH_STATUS_1, "0x300 id");
    ASSERT_TRUE(can_decode_status1(&f, &s1_out), "decode 0x300");
    ASSERT_EQ(s1_out.horn_pressed, true, "horn match");
    ASSERT_EQ(s1_out.brakes, BRAKE_BOTH, "brakes match");
    ASSERT_EQ(s1_out.ind_switch, IND_SW_LEFT, "ind_switch match");
    ASSERT_EQ(s1_out.throttle, 45, "throttle match");
    ASSERT_EQ(s1_out.sidestand_engaged, true, "sidestand match");

    veh_status2_t s2_in  = {RIDE_MODE_FORWARD, 5U, -42, 12, -175};
    veh_status2_t s2_out = {0};
    ASSERT_TRUE(can_encode_status2(&s2_in, &f), "encode 0x301");
    /* Verify little-endian encoding of -42 (0xFFD6 -> 0xD6, 0xFF) */
    ASSERT_EQ(f.data[2], 0xD6U, "roll LSB little-endian");
    ASSERT_EQ(f.data[3], 0xFFU, "roll MSB little-endian");
    ASSERT_TRUE(can_decode_status2(&f, &s2_out), "decode 0x301");
    ASSERT_EQ(s2_out.roll_deg, -42, "roll decode");
    ASSERT_EQ(s2_out.pitch_deg, 12, "pitch decode");
    ASSERT_EQ(s2_out.yaw_deg, -175, "yaw decode");

    /* Speed clamping in 0x306 */
    motor_request_t m_in  = {RIDE_MODE_FORWARD, 25U};
    motor_request_t m_out = {0};
    ASSERT_TRUE(can_encode_motor_request(&m_in, &f), "encode 0x306");
    ASSERT_TRUE(can_decode_motor_request(&f, &m_out), "decode 0x306");
    ASSERT_EQ(m_out.target_speed_kmph, 5U, "speed clamped to 5 kmph");

    /* Circular angle wrap-around helper */
    ASSERT_EQ(vcu_wrap_angle_180(-170 - 175), 15, "wrap +175 -> -170 == +15 deg");
    ASSERT_EQ(vcu_wrap_angle_180(170 - (-175)), -15, "wrap -175 -> +170 == -15 deg");
}

static void test_horn_and_brake(void) {
    printf("Test 2: Horn & Brake lamp event control...\n");
    tx_capture_t cap = {0};
    vcu_state_t  vcu;
    vcu_init(&vcu, capture_tx, &cap);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};

    s1.horn_pressed = true;
    s1.brakes       = BRAKE_LEFT;
    feed_status(&vcu, &s1, &s2, 100U);
    ASSERT_TRUE(vcu.horn_on, "horn ON");
    ASSERT_EQ(vcu.lamp_cmd, LAMP_BRAKE_ON, "brake lamp ON");

    uint32_t prev_tx = cap.count;
    /* Repeating same inputs at +50ms must NOT spam 0x305 event frames */
    feed_status(&vcu, &s1, &s2, 150U);
    ASSERT_EQ(cap.count, prev_tx, "no redundant 0x305 frames when unchanged");

    s1.horn_pressed = false;
    s1.brakes       = BRAKE_NONE;
    feed_status(&vcu, &s1, &s2, 200U);
    ASSERT_TRUE(!vcu.horn_on, "horn OFF");
    ASSERT_EQ(vcu.lamp_cmd, LAMP_OFF, "brake lamp OFF");
}

static void test_manual_indicator_blink_300ms(void) {
    printf("Test 3: Manual indicator & 300ms ON/OFF blink timing...\n");
    tx_capture_t cap = {0};
    vcu_state_t  vcu;
    vcu_init(&vcu, capture_tx, &cap);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};

    s1.ind_switch = IND_SW_LEFT;
    feed_status(&vcu, &s1, &s2, 0U);
    ASSERT_EQ(vcu.ind_mode, IND_MODE_LEFT, "left indicator active");
    ASSERT_TRUE(vcu.left_lamp_on && !vcu.right_lamp_on, "t=0ms: left ON");

    s1.ind_switch = IND_SW_NONE;
    feed_status(&vcu, &s1, &s2, 200U);
    ASSERT_TRUE(vcu.left_lamp_on, "t=200ms: still ON (<300ms)");

    feed_status(&vcu, &s1, &s2, 300U);
    ASSERT_TRUE(!vcu.left_lamp_on, "t=300ms: toggled OFF");

    feed_status(&vcu, &s1, &s2, 600U);
    ASSERT_TRUE(vcu.left_lamp_on, "t=600ms: toggled ON again");

    /* Center press cancels indicator */
    s1.ind_switch = IND_SW_CENTER;
    feed_status(&vcu, &s1, &s2, 650U);
    ASSERT_EQ(vcu.ind_mode, IND_MODE_OFF, "center button cancels indicator");
    ASSERT_TRUE(!vcu.left_lamp_on && !vcu.right_lamp_on, "both lamps OFF");
}

static void test_throttle_mode_and_sidestand(void) {
    printf("Test 4: Forward/Reverse toggle, throttle & sidestand interlock...\n");
    tx_capture_t cap = {0};
    vcu_state_t  vcu;
    vcu_init(&vcu, capture_tx, &cap);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};

    /* Default Forward mode + throttle -> 5 kmph */
    s1.throttle = 50;
    feed_status(&vcu, &s1, &s2, 100U);
    ASSERT_EQ(vcu.last_motor_req.ride_mode, RIDE_MODE_FORWARD, "forward mode");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 5U, "forward 5 kmph");

    /* Rising edge on Start button toggles to Reverse -> 3 kmph */
    s1.start_pressed = true;
    feed_status(&vcu, &s1, &s2, 200U);
    ASSERT_EQ(vcu.last_motor_req.ride_mode, RIDE_MODE_REVERSE, "toggled to reverse");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 3U, "reverse 3 kmph");

    /* Zero throttle -> 0 kmph */
    s1.start_pressed = false;
    s1.throttle      = 0;
    feed_status(&vcu, &s1, &s2, 300U);
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 0U, "zero throttle stops vehicle");

    /* Sidestand engaged while moving (speed=4) -> still not immobilized until standstill */
    s1.sidestand_engaged = true;
    s1.throttle          = 40;
    s2.speed_kmph        = 4U;
    feed_status(&vcu, &s1, &s2, 400U);
    ASSERT_TRUE(!vcu.sidestand_immobilized, "not immobilized while still rolling");

    /* Reaches standstill (speed=0) with sidestand down -> immobilized to Neutral */
    s2.speed_kmph = 0U;
    feed_status(&vcu, &s1, &s2, 500U);
    ASSERT_TRUE(vcu.sidestand_immobilized, "immobilized at standstill");
    ASSERT_EQ(vcu.last_motor_req.ride_mode, RIDE_MODE_NEUTRAL, "forced Neutral");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 0U, "speed forced 0");

    /* Disengage sidestand -> normal operation resumes */
    s1.sidestand_engaged = false;
    feed_status(&vcu, &s1, &s2, 600U);
    ASSERT_TRUE(!vcu.sidestand_immobilized, "sidestand cleared");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 3U, "reverse resumes at 3 kmph");
}

static void test_fallen_vehicle_safety(void) {
    printf("Test 5: Fallen vehicle (>30 deg) hazard lights & immobilization...\n");
    tx_capture_t cap = {0};
    vcu_state_t  vcu;
    vcu_init(&vcu, capture_tx, &cap);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};
    s1.throttle      = 80;
    s2.roll_deg      = 35; /* > 30 deg -> fallen! */

    feed_status(&vcu, &s1, &s2, 100U);
    ASSERT_TRUE(vcu.vehicle_fallen, "fallen detected at 35 deg");
    ASSERT_EQ(vcu.ind_mode, IND_MODE_HAZARD, "hazard mode active");
    ASSERT_TRUE(vcu.left_lamp_on && vcu.right_lamp_on, "both hazard lamps ON");
    ASSERT_EQ(vcu.last_motor_req.ride_mode, RIDE_MODE_NEUTRAL, "motor forced Neutral");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 0U, "throttle blocked");

    /* Recover upright */
    s2.roll_deg = 2;
    feed_status(&vcu, &s1, &s2, 400U);
    ASSERT_TRUE(!vcu.vehicle_fallen, "recovered upright");
    ASSERT_EQ(vcu.ind_mode, IND_MODE_OFF, "hazard cleared");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 5U, "normal riding restored");
}

static void test_auto_turn_and_rx_watchdog(void) {
    printf("Test 6: Auto-turn (leaning + upright +/-180 yaw wrap) & 1s watchdog...\n");
    tx_capture_t cap = {0};
    vcu_state_t  vcu;
    vcu_init(&vcu, capture_tx, &cap);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};
    s1.throttle      = 50;
    s2.yaw_deg       = 170; /* Arbitrary initial yaw (no fixed zero offset!) */

    feed_status(&vcu, &s1, &s2, 100U);
    ASSERT_EQ(vcu.ind_mode, IND_MODE_OFF, "straight riding -> indicators OFF");

    /* Upright right turn crossing +180 -> -170 (+20 deg delta!) with roll=0 */
    s2.roll_deg = 0;
    s2.yaw_deg  = -170;
    feed_status(&vcu, &s1, &s2, 200U);
    ASSERT_EQ(vcu.ind_mode, IND_MODE_RIGHT, "upright right turn across +180/-180 detected");
    ASSERT_TRUE(vcu.ind_is_auto, "marked as auto indicator");

    /* Turn completes: yaw stabilizes at -170 for 2 samples -> auto-cancels */
    feed_status(&vcu, &s1, &s2, 300U);
    feed_status(&vcu, &s1, &s2, 400U);
    ASSERT_EQ(vcu.ind_mode, IND_MODE_OFF, "auto-indicator deactivated after completing turn");

    /* RX watchdog: no new CAN frames for > 1000 ms -> failsafe Neutral */
    vcu_step(&vcu, 1500U);
    ASSERT_TRUE(vcu.comm_timeout, "RX timeout detected after >1000 ms");
    ASSERT_EQ(vcu.last_motor_req.ride_mode, RIDE_MODE_NEUTRAL, "failsafe Neutral on RX timeout");
    ASSERT_EQ(vcu.last_motor_req.target_speed_kmph, 0U, "failsafe speed 0 on RX timeout");
}

int main(void) {
    printf("=== ev-vcu-can-firmware Unit Test Suite ===\n");
    test_can_codec();
    test_horn_and_brake();
    test_manual_indicator_blink_300ms();
    test_throttle_mode_and_sidestand();
    test_fallen_vehicle_safety();
    test_auto_turn_and_rx_watchdog();

    printf("\nResults: %u assertions run, %u failed.\n", g_asserts, g_failed);
    return (g_failed == 0U) ? EXIT_SUCCESS : EXIT_FAILURE;
}
