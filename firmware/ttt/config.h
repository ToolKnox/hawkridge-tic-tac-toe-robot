// Tic-tac-toe robot firmware - constants from docs/firmware-spec.md (geometry = cad/params.py).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
#pragma once
#include <stdint.h>

#define FW_VERSION "1.0.0"

// ---- timing (spec 4, 6)
static const uint32_t TICK_MS = 5;          // control step: keypad scan + timers
static const uint32_t FRAME_MS = 20;        // servo update (50 Hz frame)
static const uint32_t VS_SAMPLE_MS = 10;    // servo-rail sampling, 100 Hz, mean of 4
static const uint32_t DEBOUNCE_MS = 30;
static const uint32_t STOP_HOLD_MS = 300;   // stop: pen up, hold the arm 300 ms, then park
static const uint32_t PLAYER_WAIT_MS = 700; // hand away from the card before the arm moves
static const uint32_t WAKE_MS = 500;        // settle after the pulses (re)start, before any motion
static const uint32_t US_TEST_MS = 2000;    // `us` test hold
static const uint32_t KEYS_TEST_MS = 20000; // `keys` raw keypad test
static const uint32_t BLINK_MS = 600;       // red refusal blink

// ---- arm geometry (spec 3, cad/params.py)
static const float L1 = 85.0f;
static const float L2 = 85.0f;
static const int ELBOW_SIGN = 1;
static const float CELL = 30.0f;
static const float GRID_CY = 103.0f;
static const float MARK_FRAC = 0.6f;        // X / O size = 18 mm
static const int O_SEGMENTS = 24;
static const float DRAW_MARGIN = 3.0f;      // draw rectangle x -48..48, y 55..151
static const float PARK_X = -70.0f;
static const float PARK_Y = 72.0f;
static const float CAL_MARKS[3][2] = {{40.0f, 62.0f}, {-42.0f, 95.0f}, {15.0f, 145.0f}};
static const float WIN_EXT_MM = 4.0f;       // win line runs 4 mm beyond the outer cell centres
static const float SQUARE_HALF = 30.0f;     // `square` test: 60 mm square around the grid centre

// ---- motion (spec 3, 4)
static const float MAX_STEP_MM = 1.0f;      // pre-check grid; also the pen-down advance cap per frame
static const float JOINT_RATE_DPS = 180.0f; // joint rate limit
static const float Q1_MID = 35.0f;          // link-1 direction at servo centre (deg)
static const float Q2_MID = 92.0f;          // link-2 angle at servo centre (deg)
static const float Q_WINDOW = 80.0f;        // allowed |q - Q_MID|

// ---- servos (spec 4)
static const uint32_t PWM_HZ = 50;
static const uint8_t PWM_BITS = 14;
static const uint32_t PWM_PERIOD_US = 20000;
static const uint16_t US_MIN = 500;
static const uint16_t US_MAX = 2500;
static const uint16_t US_CENTRE = 1500;
static const float US_PER_DEG = 1000.0f / 180.0f;  // nominal Tower Pro map (S27a)

// ---- servo power (spec 4): GPIO10 sees half the rail (10k / 10k)
static const uint32_t VS_DIV = 2;
static const uint32_t VS_ON_MV = 4500;
static const uint32_t VS_OFF_MV = 4300;
static const uint32_t VS_OFF_MS = 200;
static const uint32_t VS_ON_MS = 1000;

// ---- calibration (spec 8)
static const float CAL_K_MIN = 3.0f;
static const float CAL_K_MAX = 15.0f;
static const float CAL_RES_MAX = 15.0f;
static const int JOG_MAX = 50;

// ---- game (spec 5)
static const int EASY_RANDOM_PCT = 30;

// ---- defaults (spec 11)
static const uint16_t PEN_UP_US_DEF = 1675;
static const uint16_t PEN_DOWN_US_DEF = 1330;
static const uint16_t PEN_MS_DEF = 250;
static const uint8_t DRAW_SPEED_DEF = 40;
static const uint8_t TRAVEL_SPEED_DEF = 80;
static const uint16_t IDLE_S_DEF = 120;
static const uint8_t RGB_PIN_DEF = 38;
#define KP_MAP_DEF "123456789*0#"

// ---- console / buffers
static const int CONSOLE_LINE_LEN = 96;   // (not LINE_MAX: newlib defines it)
static const int JOB_OPS = 128;
