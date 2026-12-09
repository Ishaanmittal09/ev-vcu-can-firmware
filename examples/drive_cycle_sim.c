#include <stdio.h>

#include "can_protocol.h"
#include "vcu_control.h"

static const char *mode_str(vcu_ride_mode_t m) {
    switch (m) {
        case RIDE_MODE_NEUTRAL:   return "NEUTRAL";
        case RIDE_MODE_FORWARD:   return "FORWARD";
        case RIDE_MODE_REVERSE:   return "REVERSE";
        case RIDE_MODE_HOLD_UP:   return "HOLD_UP";
        case RIDE_MODE_HOLD_DOWN: return "HOLD_DOWN";
        default:                  return "UNKNOWN";
    }
}

static void on_can_tx(const can_frame_t *f, void *ctx) {
    const uint32_t *now_ms = (const uint32_t *)ctx;
    if (f->id == CAN_ID_VEH_REQUEST) {
        printf("  [t=%4ums] TX CAN 0x305 (ACTUATOR) cmd=0x%02X val=%u\n",
               *now_ms, f->data[0], f->data[1]);
    } else if (f->id == CAN_ID_MOTOR_REQUEST) {
        motor_request_t m;
        can_decode_motor_request(f, &m);
        printf("  [t=%4ums] TX CAN 0x306 (MOTORING) mode=%-7s speed=%u kmph\n",
               *now_ms, mode_str(m.ride_mode), m.target_speed_kmph);
    }
}

static void sim_tick(vcu_state_t         *vcu,
                     const veh_status1_t *s1,
                     const veh_status2_t *s2,
                     uint32_t            *now_ms,
                     uint32_t             t_ms) {
    *now_ms = t_ms;
    can_frame_t f1, f2;
    can_encode_status1(s1, &f1);
    can_encode_status2(s2, &f2);
    vcu_on_can_rx(vcu, &f1, t_ms);
    vcu_on_can_rx(vcu, &f2, t_ms);
    vcu_step(vcu, t_ms);
}

int main(void) {
    uint32_t    now_ms = 0U;
    vcu_state_t vcu;
    vcu_init(&vcu, on_can_tx, &now_ms);

    veh_status1_t s1 = {0};
    veh_status2_t s2 = {0};
    s2.yaw_deg       = 170;

    printf("=== EV Two-Wheeler VCU Virtual Drive-Cycle Simulation ===\n\n");

    printf("[Phase 1] Sidestand engaged at standstill + throttle -> must stay NEUTRAL\n");
    s1.sidestand_engaged = true;
    s1.throttle          = 60;
    sim_tick(&vcu, &s1, &s2, &now_ms, 100U);

    printf("\n[Phase 2] Sidestand disengaged -> Forward @ 5 kmph + Horn beep\n");
    s1.sidestand_engaged = false;
    s1.horn_pressed      = true;
    sim_tick(&vcu, &s1, &s2, &now_ms, 200U);

    printf("\n[Phase 3] Upright right turn across +180/-180 yaw wrap -> Auto Right Indicator\n");
    s1.horn_pressed = false;
    s2.yaw_deg      = -170; /* +20 deg turn */
    sim_tick(&vcu, &s1, &s2, &now_ms, 300U);
    sim_tick(&vcu, &s1, &s2, &now_ms, 600U); /* 300ms blink toggle */

    printf("\n[Phase 4] Scooter tilts 35 deg (Fallen!) -> Hazard Lights + Motor Cut\n");
    s2.roll_deg = 35;
    sim_tick(&vcu, &s1, &s2, &now_ms, 700U);

    printf("\n[Phase 5] Scooter lifted upright & brake applied -> Recovery\n");
    s2.roll_deg = 0;
    s1.throttle = 0;
    s1.brakes   = BRAKE_BOTH;
    sim_tick(&vcu, &s1, &s2, &now_ms, 800U);

    printf("\nSimulation complete.\n");
    return 0;
}
