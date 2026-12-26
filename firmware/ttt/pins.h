// Tic-tac-toe robot - pin map (docs/firmware-spec.md section 2 == docs/wiring.svg == build guide section 4).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
#pragma once

#define PIN_SERVO_SH 4
#define PIN_SERVO_EL 5
#define PIN_SERVO_PEN 6
#define PIN_KP_R1 7
#define PIN_KP_R2 15
#define PIN_KP_R3 16
#define PIN_KP_R4 17
#define PIN_KP_C1 18
#define PIN_KP_C2 8
#define PIN_KP_C3 9
#define PIN_VSERVO 10
// The on-board RGB LED is GPIO38 on DevKitC-1 v1.1 and GPIO48 on v1.0: setting `rgb_pin` (default RGB_PIN_DEF).

static const int SERVO_PINS[3] = {PIN_SERVO_SH, PIN_SERVO_EL, PIN_SERVO_PEN};  // index = ttt::SH, EL, PEN
static const int KP_ROWS[4] = {PIN_KP_R1, PIN_KP_R2, PIN_KP_R3, PIN_KP_R4};
static const int KP_COLS[3] = {PIN_KP_C1, PIN_KP_C2, PIN_KP_C3};
