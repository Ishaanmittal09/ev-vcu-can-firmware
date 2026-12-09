# ev-vcu-can-firmware

Zero-`malloc`, deterministic **Electric Two-Wheeler Vehicle Control Unit (VCU) & CAN 2.0B Firmware Stack** in portable C11. Models real-time EV scooter control, IMU-based safety interlocks, and cyclic/event-driven CAN messaging with a full self-checking unit test suite (ASan/UBSan clean) and virtual drive-cycle simulator.

---

## Architecture

```text
  Vehicle Sensors & IMU (10 Hz)            VCU Control & Safety FSM            Vehicle Actuators & Motor
  ┌───────────────────────────┐            ┌───────────────────────────┐       ┌──────────────────────────┐
  │ CAN 0x300 (Status 1)      │──decode──► │ - Horn & Brake Lamp       │──TX──►│ CAN 0x305 (Event Req)    │
  │  Horn, Brakes, Ind Sw,    │            │ - 300ms Non-Blocking Blink│       │  Horn, Brake, Indicators │
  │  Throttle, Sidestand, Strt│            │ - Fwd(5) / Rev(3) Toggle  │       │                          │
  │                           │            │ - Sidestand Interlock     │       │                          │
  │ CAN 0x301 (Status 2)      │──decode──► │ - >30° Fall -> Hazard+Cut │──TX──►│ CAN 0x306 (Cyclic 10 Hz) │
  │  Mode, Speed, Roll/Pitch/ │            │ - Auto-Turn (Roll + Yaw)  │       │  Riding Mode + Speed     │
  │  Yaw (int16 little-endian)│            │ - 1s RX Watchdog Failsafe │       │  (Failsafe -> Neutral)   │
  └───────────────────────────┘            └───────────────────────────┘       └──────────────────────────┘
```

---

## Implemented Features

1. **Portable CAN 2.0B Frame Codec (`include/can_protocol.h`, `src/can_codec.c`):**
   - Zero-UB byte serialization (explicit little-endian `int16_t` packing/unpacking for IMU Roll/Pitch/Yaw `-180°..+180°`, signed `int8_t` throttle, and clamped motoring speeds `0..5 kmph`).
2. **Real-Time Safety & Control State Machine (`include/vcu_control.h`, `src/vcu_control.c`):**
   - **Horn & Brake Indication:** Event-driven `0x305` TX emitted strictly on state transitions (zero bus spam).
   - **Manual & Auto Indicator Blinker:** Deterministic **300 ms ON / 300 ms OFF** non-blocking timer supporting Left/Right/Center-cancel switches and Hazard override.
   - **Forward / Reverse Motoring:** Start-button rising-edge toggle (`Forward @ 5 kmph` ↔ `Reverse @ 3 kmph`) with zero-throttle stop.
   - **Sidestand Safety Interlock:** Immobilizes motor to `NEUTRAL` upon reaching standstill (`speed == 0`) while sidestand is engaged.
   - **Fallen-Vehicle Protection:** Detects tilt `> 30°` on Roll or Pitch, auto-enables blinking **Hazard Lights**, and cuts motor throttle.
   - **IMU Auto-Turn Indicator (No Fixed Yaw Zero):** Detects both leaning turns (`|Roll| >= 10°`) and upright turns using circular wrapped yaw delta (`±180°` wrap-around safe), auto-cancelling when returning upright/straight.
   - **10 Hz Cyclic Heartbeat + 1-Second Watchdog:** Publishes `0x306` every 100 ms and drops safely to `NEUTRAL` if inbound status frames stall for `> 1000 ms`.

---

## Build & Verify

Compiled with strict flags: `-std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -Wshadow`.

```bash
# Run self-checking unit tests (58 assertions across 6 test groups)
make test

# Run with AddressSanitizer + UndefinedBehaviorSanitizer
make asan

# Run virtual EV scooter drive-cycle CAN simulator
make sim
```

## Project Layout

```text
ev-vcu-can-firmware/
├── include/
│   ├── can_protocol.h      # CAN IDs (0x300/0x301/0x305/0x306) & frame structs
│   └── vcu_control.h       # VCU FSM state, thresholds & API
├── src/
│   ├── can_codec.c         # Portable little-endian CAN frame encoder/decoder
│   └── vcu_control.c       # Deterministic safety interlocks, blinker & auto-turn FSM
├── tests/
│   └── test_ev_vcu.c       # 58-assertion self-checking test suite
├── examples/
│   └── drive_cycle_sim.c   # Virtual scooter drive-cycle simulator
├── .github/workflows/ci.yml
└── Makefile
```
