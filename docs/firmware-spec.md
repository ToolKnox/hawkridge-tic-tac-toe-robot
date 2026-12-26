# Tic-tac-toe robot: firmware specification

Written by Hawkridge before the firmware. The firmware is our own code (MIT); nothing is taken
from the comparable builds in SCOUT.md. Numbers come from `cad/params.py` and `cad/kin.py` (same values as the CAD and
the geometry check); `cad/wiring.py` is the single source of the pin map and checks this file's pin table.

## 1. Board, toolchain, libraries

- Board: ESP32-S3-DevKitC-1 v1.1 (any N8/N16 flash, with or without PSRAM). FQBN `esp32:esp32:esp32s3`, Arduino-ESP32
  core 3.3.13 (persistent toolchain `/media/tool/ssd-data/toolchains/arduino-cli`, pitfall 88). USB CDC on boot off
  (the console runs on the UART port; either USB-C port flashes).
- No third-party libraries: servo pulses with `ledcAttach`/`ledcWrite` (50 Hz, 14-bit), keypad scan, web server
  (`WebServer`), `Preferences` (NVS), `WiFi` softAP from the core. MIT licence.
- Logic in a hardware-free header (`ttt_logic.h`: game, minimax, keypad decoder, kinematics, path planner,
  calibration fit, safety state machine) included by the `.ino` and by `host-tests/` (native build, no board).

## 2. Pin map (matches docs/wiring.svg and the build guide)

| GPIO | Signal | Module | Notes |
|---|---|---|---|
| GPIO4 | `SERVO_SH` | shoulder servo signal | LEDC 50 Hz |
| GPIO5 | `SERVO_EL` | elbow servo signal | LEDC 50 Hz |
| GPIO6 | `SERVO_PEN` | pen-lift servo signal | LEDC 50 Hz |
| GPIO7 | `KP_R1` | keypad pin 1 (row 1: keys 1 2 3) | output while scanning |
| GPIO15 | `KP_R2` | keypad pin 2 (row 2: keys 4 5 6) | output while scanning |
| GPIO16 | `KP_R3` | keypad pin 3 (row 3: keys 7 8 9) | output while scanning |
| GPIO17 | `KP_R4` | keypad pin 4 (row 4: keys * 0 #) | output while scanning |
| GPIO18 | `KP_C1` | keypad pin 5 (column 1) | input, internal pull-up |
| GPIO8 | `KP_C2` | keypad pin 6 (column 2) | input, internal pull-up |
| GPIO9 | `KP_C3` | keypad pin 7 (column 3) | input, internal pull-up |
| GPIO10 | `VSERVO` | servo-rail divider mid-point (10k / 10k, 100 nF) | ADC1_CH9, 11 dB attenuation |
| GPIO38 | `RGB` | on-board RGB LED (v1.1; v1.0 boards use GPIO48, setting `rgb_pin`) | status |

Strapping pins (0, 3, 45, 46), the PSRAM pins (35-37), USB (19, 20) and UART0 (43, 44) are not used (S17a, S17b).
Keypad pin order is the Adafruit 419 layout (S30b: pins 1-4 = R1-R4, 5-7 = C1-C3). Clones can differ: the console
command `keys` prints the raw row/column of each press so the builder can swap jumpers (or set `kp_map`).

## 3. Geometry the firmware uses (from cad/params.py)

- Frame: shoulder axis at (0, 0) mm, +x to the builder's right, +y towards the player. `L1 = 85.0`, `L2 = 85.0`.
- Inverse kinematics, elbow branch `ELBOW_SIGN = +1`:
  `c2 = (x^2 + y^2 - L1^2 - L2^2) / (2 L1 L2)`, `q2 = +acos(c2)`, `q1 = atan2(y, x) - atan2(L2 sin q2, L1 + L2 cos q2)`
  (q1 = direction of link 1 from +x, q2 = link 2 relative to link 1, degrees, counter-clockwise from above).
- Grid: 3 x 3 cells of `CELL = 30` mm centred at (0, 103). Cell i (0..8, row-major as the player sees it from the
  front) has its centre at `x = (1 - i % 3) * 30`, `y = 103 + (i / 3 - 1) * 30`: cell 0 = far row, player's left (+x).
  Keypad key k (1..9) is cell k - 1, so the keypad layout matches the board the player sees.
- Grid strokes (pen down, each a straight line): x = +-15, y 58..148 and y = 88 / 118, x -45..45.
- X mark: two diagonals of an 18 x 18 mm square (`MARK_FRAC = 0.6`) around the cell centre. O mark: circle of radius
  9 mm as 24 straight segments, starting and ending at angle 0.
- Draw rectangle (the only place the pen may go down): x -48..48, y 55..151 (`DRAW_MARGIN = 3`). Park point
  (-70, 72) with the pen up. Calibration marks: (40, 62), (-42, 95), (15, 145).
- Sampled by the geometry check over the whole draw rectangle + park + marks + park-to-corner moves: q1 -15.7..86.4 deg,
  q2 42.5..142.2 deg, nominal servo angles 39.3..141.4 (shoulder) and 40.5..140.2 (elbow), all inside the 10..170
  window.
- Moves between two points: straight line in x/y, interpolated in steps of at most 1.0 mm; pen-up moves from the
  park point go straight to their target (checked collision-free by the geometry check). Reject (and log) any target
  outside the draw rectangle unless it is the park point or a calibration mark.

## 4. Servos

- 50 Hz, pulse clamp 500..2500 us. Joint map per servo j (shoulder, elbow): `us = c_j + k_j * q_j`. Defaults before
  calibration: `k = dir_j * 1000/180 us/deg` (Tower Pro: 1 ms = -90, 2 ms = +90, S27a), `c_j = 1500 - k * Q_MID_j`
  with `Q1_MID = 35`, `Q2_MID = 92`, `dir_j = +1`. Reject a target whose q lies outside `Q_MID_j +- 80` degrees.
- Pen servo: two pulses, `pen_up_us` (default 1675) and `pen_down_us` (default 1330). Geometry (check section 5):
  horn angle -15 deg (pen down) to 48 deg (pen up) gives 6.4 mm lift; the horn starts lifting at about 17 deg.
  The horn is fitted at 1500 us pointing forwards towards the pen head and slightly up (about 16 deg).
- Speeds: drawing 40 mm/s, travel 80 mm/s (settings), servo update every 20 ms; joint rate limit 180 deg/s.
  Pen up / down settle 250 ms (setting `pen_ms`) before x/y motion continues.
- Safe boot: servo PWM is not started until VSERVO >= 4.5 V. Then, for each servo in the order pen, shoulder, elbow:
  pin LOW, `ledcAttach(pin, 50, 14)`, then at once `ledcWrite` of its park pulse (core 3.x keeps the register duty 0
  after attach, pitfall 93: the first real pulse is the park pulse). Park pulses = pen up, arm at the park point.
  Put this order in a hardware-free `safeBoot(Hal&)` template and test it with a call recorder.
- Power loss: VSERVO below 4.3 V for 200 ms (100 Hz sampling, mean of 4) -> stop motion, `ledcWrite(0)` on all three
  (no pulses), state `NO_SERVO_POWER`; back above 4.5 V for 1 s -> safe boot again. USB-only power (adapter off)
  therefore never moves a servo.
- Idle: after 120 s at the park point, stop the pulses (no buzz); the next move restarts them with the park pulse.

## 5. Game

- Board `uint8_t b[9]` (0 empty, 1 X, 2 O). X always moves first. Who plays X: the player by default; `#` before the
  first move (or "Robot starts" on the page) gives X to the robot.
- Robot move: minimax with alpha-beta over the full tree (perfect play: never loses). Score = +10 - depth for a
  robot win, depth - 10 for a loss, 0 for a draw (wins sooner, losses later). Ties between equal best moves broken by
  a seeded PRNG (`random_ties` on, default) so games differ; `difficulty` setting: `perfect` (default) or `easy`
  (30 % of robot moves are a random legal move; never shown as the default).
- Win/draw detection after every move: 8 lines. On a win, the robot draws a straight line through the three marks
  (from 4 mm beyond the first cell centre to 4 mm beyond the last), then parks.
- `draw_human` (default on): the robot also draws the player's mark after each key press. Off: the player draws
  their own mark with a pen while the robot is parked, then presses the key.
- Timing: after a player key, wait 700 ms (hand away from the card), then draw the player's mark (if `draw_human`),
  then compute and draw the robot's mark, then park.
- States: `BOOT -> NO_SERVO_POWER | PARKED_IDLE`; `*` -> `NEW_CARD` (park, LED blue, wait for a second `*` = card in
  place) -> `DRAW_GRID` -> `PLAYER_TURN` or `ROBOT_TURN` -> ... -> `GAME_OVER` (LED green robot win / white draw;
  a player win cannot happen in `perfect`). Any time: `0` = STOP (section 7).

## 6. Keypad

- Scan every 5 ms: drive one row LOW (others high-impedance input), read the three columns (pull-ups), next row.
  Debounce 30 ms (contact bounce <= 5 ms, S30a). Ignore a scan with two or more keys down (ghosting).
- Keys: `1`-`9` = cell 0-8; `*` = new card / new game (press twice: first parks the arm, second draws the grid);
  `#` = robot starts (only before the first move); `0` = STOP. While the robot draws, every key except `0` is
  ignored. A key for an occupied cell blinks the LED red and is ignored.

## 7. Stop and limits

- `0` key, page STOP button, console `stop`: finish nothing; at once pen up (pen pulse), hold the arm where it is for
  300 ms, then travel to the park point at travel speed. State `PARKED_IDLE`; the game stays as it was (the
  player can continue with a key, which re-draws nothing).
- Any target outside the draw rectangle / window -> refuse the whole stroke before moving (pre-check every
  interpolated point through IK and the window before the first servo moves).

## 8. Calibration (stored in NVS)

- Shoulder and elbow: remove the card, select "Calibrate" on the page (or console `cal`). For each of the three
  engraved crosses the builder jogs the pen tip (pen down lightly, `pen_down_us`) onto the cross with buttons
  (+-1, +-10 us per joint) and presses "Capture". For mark m the firmware knows (q1_m, q2_m) from the IK of the mark's
  coordinates and records (us1_m, us2_m). Fit per joint by least squares: `us = c + k q` over the three marks.
  Accept when |k| is 3..15 us/deg, both fits have max residual <= 15 us and the sign of k is the same as the jog
  direction that moved the arm the expected way; otherwise refuse and keep the old values. Save `c1 k1 c2 k2`.
- Pen: "Pen test" buttons move to `pen_up_us` / `pen_down_us`, +-5 us steps, Save. The page shows a hint: pen up must
  raise the collar at least 5 mm; pen down must let the collar sit free above the head (gap 2-4 mm).
- Before calibration the defaults of section 4 apply; the page shows "not calibrated" and draws only on request.

## 9. Wi-Fi and page (served by the board, no cloud, no app)

- softAP SSID `TicTacToe-XXXX` (last 2 MAC bytes). No default password in the repository: until the builder sets one
  over the USB console (`wifi <password>`, 8-63 characters, stored in NVS), Wi-Fi stays off and the keypad works.
  `wifi off` clears it.
- Page (`/`, one HTML file in PROGMEM): 3 x 3 board you can tap (same as the keypad), status line, buttons New card,
  Robot starts, STOP, toggles draw-the-player's-mark and difficulty, "Test and settings" (pen test, us test of each
  servo for 2 s, speeds), "Calibrate" (jog, capture, fit, save).
- JSON API (all GET except where noted): `/api/state` (board, turn, state, vservo, calibrated, settings),
  `POST /api/move?cell=n`, `POST /api/new`, `POST /api/first`, `POST /api/stop`, `POST /api/set?k=v`,
  `POST /api/us?servo=sh|el|pen&us=n` (held 2 s, then back), `POST /api/jog?j=1|2&d=+-n`, `POST /api/cal/capture?m=1..3`,
  `POST /api/cal/fit`, `POST /api/cal/save`. One page client at a time; requests that would move the arm are refused
  while a stroke runs (except stop).

## 10. Console (115200 baud)

`help`, `state`, `wifi <pw>`, `wifi off`, `keys` (raw keypad test, 20 s), `us <sh|el|pen> <us>` (2 s), `pen up|down`,
`cal` (prints the capture procedure), `move <1-9>`, `new`, `first`, `stop`, `grid` (draw the grid only),
`square` (test: 60 mm square around the grid centre), `get` / `set <key> <value>`.

## 11. Settings (NVS, with ranges)

`c1 k1 c2 k2` (calibration), `dir1 dir2` (+-1, defaults before calibration), `pen_up_us` 900-2100,
`pen_down_us` 900-2100, `pen_ms` 100-1000, `draw_speed` 10-80 mm/s, `travel_speed` 20-150 mm/s, `draw_human` 0/1,
`difficulty` perfect/easy, `random_ties` 0/1, `kp_map` (row/column permutation), `rgb_pin` 38/48, `idle_s` 30-600.

## 12. Host tests (native, no board) the firmware card must write

- Kinematics: IK/FK round trip on a 1 mm grid of the draw rectangle (< 0.01 mm), every point inside the window,
  park and marks reachable, targets outside the rectangle refused.
- Path planner: step <= 1.0 mm, speed limits, pre-check refuses a stroke that leaves the window before any move.
- Game: minimax never loses (exhaustive: every player move sequence, robot first and second), takes an immediate win,
  blocks an immediate loss, draws against itself; win line endpoints; state machine incl. `*` twice, `#` only before
  the first move, occupied-cell refusal, `0` mid-stroke.
- Keypad: scan/debounce timing (30 ms), two-key scans ignored, key map.
- Calibration fit: synthetic pulses from known (c, k) plus noise +-5 us recover c, k; a bad capture (residual
  > 15 us) is refused; k out of range refused.
- Safety: `safeBoot` order and first pulse (call recorder, mutants: reorder, centre pulse); VSERVO undervoltage stop
  and restart; idle detach and re-attach with the park pulse.
- Mutation script (pitfall 86): each mutant (minimax sign, debounce, window check, boot order, pen settle) must make a
  test fail.

## 13. Wokwi

`diagram.json` + `wokwi.toml`: ESP32-S3-DevKitC-1, three `wokwi-servo`, a membrane keypad, a potentiometer in place of
the servo-rail divider (to test the undervoltage stop). Wokwi does not model the pen, the paper, servo load or the
SoftAP page (station mode only, pitfall 90): the page is tested against the host build of the API
(`host-tests/api_server.cpp` + `serve_page.py`, O4 pattern). Check that Wokwi's keypad part can be set to 3 columns;
if not, use its 4 x 4 keypad and ignore column 4.

## 14. Implementation decisions

The firmware in `firmware/ttt/` follows sections 1-13. Where the text left a choice, it does this (all host-tested):

1. Keypad: one full scan (four rows, three columns) every 5 ms step. A scan with two or more keys never gives a key
   and restarts the 30 ms debounce. `kp_map` is 12 characters: the key at each raw scan position R1C1..R4C3,
   default `123456789*0#`. A clone whose rows and columns are crossed between the two GPIO groups needs swapped
   jumpers. During the 20 s `keys` test every key, `0` included, only prints its row and column.
2. Motion: the 1.0 mm interpolation is the pre-check grid. Each 20 ms frame the commanded point advances
   speed x 20 ms along the straight line (0.8 mm at the default draw speed, 1.6 mm at the default travel speed),
   capped at 1.0 mm while the pen is down, so `draw_speed` above 50 mm/s draws at 50 mm/s. Every commanded point
   lies on the line.
3. The 180 deg/s joint rate limit shortens a frame's advance. Inside the spec's speed ranges it never engages (at
   most about 122 deg/s at `travel_speed` 150); the host tests lower it to 40 deg/s through `setJointRate()` to show
   that it works and keeps the path straight.
4. Stop: pen up at once, then the arm holds for max(300 ms, `pen_ms`) so the pen is up before it moves, then a
   pre-checked straight pen-up move to the park point. After a stop the state reads `PARKED_IDLE` until the next
   accepted action; the game is kept. A stop (or power loss) during `NEW_CARD` cancels the new card.
5. Boot uses the restart rule: pulses start once the filtered rail has read >= 4.5 V for 1 s (state `BOOT` for the
   first second, then `NO_SERVO_POWER`). After a power-on or an idle rest the park pulses run for 500 ms before any
   motion or test pulse.
6. The pen test (`pen up|down`, page buttons) first moves the arm (pen up) over the grid centre (0, 103), so the pen
   is never lowered onto the base plate at the park point; the arm stays there until `stop` or `park`.
7. Added for the build steps: `centre` (all three servos at 1500 us until `stop`, for fitting the horns; the 2 s `us`
   test is too short for that), `park`, and console forms of the calibration (`cal start`, `cal goto <m>`,
   `jog <1|2> <+-n>` (1-50 us), `cal capture <m>`, `cal fit`, `cal save`, `cal end`, `cal reset`). `cal goto m` moves
   to mark m with the current map and lowers the pen; `cal capture m` is accepted only at that mark.
8. Calibration direction rule ("the sign of k is the same as the jog direction that moved the arm the expected
   way"): the fitted sign of k_j must equal `dir_j`. A builder with a reversed servo sets `dir1`/`dir2` first
   (guide section 7 C).
9. Web: `POST /api/hello` gives the page a token; the newest page takes over and every request that moves the arm or
   changes a setting needs `t=<token>` (older pages get `ERR client`). `/api/stop` needs no token.
   `POST /api/move?cell=n` takes cell 0-8. Extra endpoints: `/api/park`, `/api/grid`, `/api/square`, `/api/centre`,
   `/api/pen?pos=up|down`, `/api/cal/start`, `/api/cal/goto?m=`, `/api/cal/end`, `/api/cal/reset`. `/api/set` takes
   one `name=value` (not `wifi`).
10. Settings are written to NVS on every accepted `set` and on `cal save`; `c1 k1 c2 k2` are set by `cal save` only.
    The Wi-Fi password is 8-63 printable characters without spaces.
11. LED: dim white idle, blue new card, purple drawing, yellow your move, green robot won, white draw, magenta player
    won (easy only), cyan blinking test/calibration, slow red blink no servo power, fast red blink refused key.
    A win line is drawn for any three in a row (also a player win in easy mode).
12. `#` during `NEW_CARD` gives X to the robot; its first X is drawn in the same job as the grid.
13. Idle rest happens only at the park point with the pen up and no job, test or calibration running. With the
    pulses off the pen-lift servo has no holding torque, so a back-driven gear train lets the pen sink onto the base
    plate beside the card (risk R13).
14. Task watchdog 2 s on the control loop (minimax from an empty board runs in well under that on the host).
