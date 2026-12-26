# Tic-tac-toe robot firmware

Firmware for the Hawkridge tic-tac-toe robot: ESP32-S3-DevKitC-1, three MG90S servos (shoulder, elbow, pen lift), a
3 x 4 membrane keypad and a 10k/10k divider that reads the 5 V servo rail. The arm draws the grid and the marks on an
index card and plays perfect tic-tac-toe (minimax). The board can also run its own Wi-Fi access point and serve a page
with the board, the buttons, the tests and the calibration (no internet, cloud or app). Written by Hawkridge from
`docs/firmware-spec.md`. Only the Espressif Arduino core is needed (no extra libraries). MIT licence (`LICENSE`).

The firmware is compile- and unit-tested and simulated; it has not yet run on a built robot.

## Files

| Path | What it is |
|---|---|
| `ttt/ttt.ino` | pins, keypad scan, ADC, servo PWM (LEDC), NVS, Wi-Fi access point and web server; maps inputs and outputs only |
| `ttt/ttt_logic.h` | all behaviour: kinematics, path planner and pre-check, game and minimax, keypad debounce, servo-power watchdog, safe pulse start, stop, calibration fit, console and web API |
| `ttt/web_page.h` | the page served at http://192.168.4.1/ (one HTML file, no internet needed) |
| `ttt/config.h` | every constant and the setting defaults |
| `ttt/pins.h` | ESP32-S3 pin map (same as `docs/wiring.svg`) |
| `host-tests/` | native unit tests (`make -C firmware/host-tests`), `mutate.sh`, and `serve_page.py` + `api_server.cpp` to try the page on a computer |
| `wokwi/` | Wokwi simulation (`diagram.json`, `wokwi.toml`) |
| `.github/workflows/firmware.yml` | CI: host tests, sanitizers, mutation check, compile for the ESP32-S3 |

## Build and flash

Either USB-C port flashes. The console runs on the port marked **UART** (115200 baud, newline). The 5 V adapter can
stay on or off while flashing: the Schottky diode keeps USB power off the servo rail, and with the adapter off the
servos never get a pulse.

```
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.13
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/ttt
arduino-cli upload -p <port> --fqbn esp32:esp32:esp32s3 firmware/ttt
```

Arduino IDE: add the URL above under Preferences > Additional boards manager URLs, install "esp32 by Espressif
Systems" 3.3.13, open `ttt/ttt.ino`, choose Tools > Board > esp32 > "ESP32S3 Dev Module", keep the default settings
(USB CDC On Boot: Disabled) and upload. The UART port is a CP210x or CH343 USB-UART chip (`/dev/ttyUSB0`,
`/dev/ttyACM0` or a COM port).

## Behaviour in short

- Boot: the servo signal pins are held LOW and no pulse is sent until the servo rail reads at least 4.5 V for 1 s.
  Then the pulses start in the order pen, shoulder, elbow, each with its park pulse (pen up, arm at the park point
  left of the card). On USB power alone nothing ever moves.
- Rail below 4.3 V for 200 ms: everything stops and the pulses go off (`NO_SERVO_POWER`, slow red blink). Back above
  4.5 V for 1 s: the pulses restart with the park pulses. The game is kept.
- After 120 s at the park point (`idle_s`) the pulses stop so the servos do not buzz; the next move starts them again
  with the park pulse and waits 0.5 s before moving.
- Keypad: `*` = new card (the arm parks, LED blue), `*` again = draw the grid. `#` before the first move = the robot
  starts (plays X). `1`-`9` = your move (the keys are laid out like the board). `0` = STOP at any time: pen up at once,
  the arm holds 0.3 s, then parks; the game stays as it was. While the robot draws, every key except `0` is ignored.
  An occupied cell blinks the LED red.
- The robot waits 0.7 s after your key (hand away from the card), draws your mark (`draw_human`, default on), draws
  its own, and draws a line through three in a row. It never loses at `difficulty perfect` (default); `easy` makes
  30 % of its moves at random.
- Every stroke is checked before the first servo moves: every point 1 mm or less apart must be reachable inside the
  servo window, the pen may only go down inside the draw area (x -48..48, y 55..151 mm from the shoulder axis).
- Wi-Fi: there is no default password. Type `wifi <password>` (8-63 characters, no spaces) on the console; the board
  starts the access point `TicTacToe-XXXX` and prints its name (never the password). `wifi off` removes it. The newest
  page to open takes over; older pages are refused (STOP is always accepted).
- Status LED (on-board RGB, `rgb_pin` 38 or 48 for v1.0 boards): dim white = idle, blue = new card, purple = drawing,
  yellow = your move, green = robot won, white = draw, magenta = you won (easy only), cyan blinking = test or
  calibration, red slow blink = no servo power, red fast blink = refused key.

## Console (115200 baud, UART port)

`help`, `state`, `new` (= `*`), `first` (= `#`), `move <1-9>`, `stop`, `park`, `grid` (grid only), `square` (60 mm
test square), `pen up|down` (pen test over the grid centre), `us sh|el|pen <us>` (one servo at a pulse for 2 s),
`centre` (all three at 1500 us until `stop`, for fitting the horns), `cal` (calibration steps), `cal start`,
`cal goto <1-3>`, `jog <1|2> <+-n>`, `cal capture <1-3>`, `cal fit`, `cal save`, `cal end`, `cal reset`, `keys`
(20 s raw keypad test: prints row and column of each key), `get`, `set <key> <value>`, `wifi <password>`, `wifi off`.

Settings (stored in NVS): `pen_up_us` 900-2100 (1675), `pen_down_us` 900-2100 (1330), `pen_ms` 100-1000 (250),
`draw_speed` 10-80 mm/s (40), `travel_speed` 20-150 mm/s (80), `draw_human` 0/1 (1), `difficulty` perfect/easy,
`random_ties` 0/1 (1), `kp_map` (the 12 keys `123456789*0#` in scan order, for keypads wired differently),
`rgb_pin` 38/48, `idle_s` 30-600 (120), `dir1`/`dir2` +-1 (servo direction before calibration). The calibration
values `c1 k1 c2 k2` are set by `cal save` only.

## Calibration

Remove the card. `cal start`, then for each engraved cross m = 1, 2, 3: `cal goto m` (the pen goes down lightly near
the cross), `jog 1 ...` / `jog 2 ...` (shoulder / elbow pulse, +-1 or +-10 us) until the tip sits on the cross,
`cal capture m`. `cal fit` fits `us = c + k q` per joint; it is refused (old values kept) when a slope is outside
3-15 us per degree, a residual is above 15 us or a slope sign differs from `dir1`/`dir2`. `cal save` stores it,
`cal end` parks. The page has the same steps under "Calibrate".

## Tests and simulation

```
make -C firmware/host-tests                        # unit tests (kinematics, planner, game, keypad, power, web API ...)
bash firmware/host-tests/mutate.sh /tmp/ttt-mut    # each seeded bug must fail the tests
python3 firmware/host-tests/serve_page.py 8080     # the real page against the host build of the API
```

`wokwi/diagram.json` wires the ESP32-S3-DevKitC-1, three servos, a 3-column membrane keypad and a potentiometer in
place of the servo-rail divider (turn it down to see the undervoltage stop). Build with
`arduino-cli compile --fqbn esp32:esp32:esp32s3 --output-dir firmware/build firmware/ttt` first. Wokwi does not
model the pen, the card, the servo load or the access point (it documents station mode only), so the page is tested
with `serve_page.py` instead.
