# Tic-Tac-Toe Robot - Pen Arm That Draws the Grid and Never Loses

![CAD render of the tic-tac-toe robot drawing on an index card: tower with the shoulder servo, two orange links, pen carrier and keypad](renders/cover.png)

A desktop robot that plays tic-tac-toe on paper. A two-joint servo pen arm stands behind a 4 x 6 inch index card: it draws the grid, draws your X where you tell it, thinks, and draws its own O. It plays perfectly, so the best you can get is a draw. You enter moves on a 3x4 keypad beside the card (keys 1-9 are the nine cells, laid out like the board) or by tapping the board on your phone: the ESP32-S3 board makes its own Wi-Fi network and serves the page, no app and no cloud. A third servo lifts the pen between strokes. About 215 x 215 mm and 115 mm tall without the marker; with the pen up, the marker top stands its own length plus about 12 mm above the table.

Designed by Hawkridge. The printed parts and firmware are new and have not yet been printed or built; the firmware is compile- and unit-tested and simulated. A Hawkridge original design.

## Install and build guide

The firmware is in `firmware/ttt/` (written by Hawkridge, MIT licence; `firmware/README.md` lists every setting, console command and web API call). It compiles for the ESP32-S3 and passes its host unit tests in `firmware/host-tests/` (GitHub Actions runs both on every change), but it has not been run on a physical build yet. The print files (STL, already in print orientation) are in `print-files/`; the CadQuery source of every part is in `cad/` with all dimensions in `cad/params.py`, and STEP files of every part and of the whole robot are in `cad/out/step/`. Paths in the guide below are relative to this repository.

### What to check on your first build

- Pen down at the far corner: the collar must sit free above the pen head (the arm droops a little). If it rests on
  the head, the pen floats; see risk R1 in docs/risks.md.
- The pen carrier must slide down by its own weight with the marker in it.
- Pen up must lift the collar at least 5 mm (adjust `pen_up_us`).
- The horn must fit the recess under each link; horns differ between sellers.
- Move the arm by hand over the whole card before the first power-up: the servo leads must not pull.
- After 2 minutes at the park point the servos rest without pulses: the pen must not sink onto the base plate (risk
  R13; raise `idle_s` if it does).

### What you need

Everything is in the Bill of Material. Printed parts (PLA, 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 30 % infill,
no supports; times and weights are volume estimates, not slicer output):

| Part | Qty | Orientation on the bed | Est. g | Est. time |
|---|---|---|---|---|
| base-plate | 1 | bottom face on the bed (use a brim) | 201 | 5 h 37 min |
| tower | 1 | top face on the bed, open side up | 65 | 1 h 48 min |
| link-1 | 1 | top face on the bed (horn recess up) | 11 | 18 min |
| link-2 | 1 | underside on the bed (pen head up) | 13 | 22 min |
| pen-carrier | 1 | collar on the bed (tube up) | 7 | 12 min |

Total about 300 g and 8 h 20 min. The base plate is 215 x 215 mm, so it needs a 220 mm bed. The robot is about
215 mm deep, 215 mm wide and 115 mm tall without the marker; with the pen up, the marker top stands about 12 mm
higher than the marker is long.

### 1. Prepare the printed parts

1. Press the four M3 heat-set inserts into the corner bosses under the tower, and one into the side of the pen
   carrier's collar (front, the side with the key rib below it).
2. Check the carrier slides through the pen head of link 2 with its key rib in the slot. Sand the tube if it sticks.

![Exploded view: base plate, tower, shoulder servo, link 1 with the elbow servo, link 2 with the lift servo, carrier and marker.](renders/exploded.png)

### 2. Power wiring in the tower

Do this before the tower goes on the base plate; the tower is open at the bottom.

1. Fit the DC jack in the 12 mm hole and the rocker switch in the rectangular cut-out of the back wall.
2. Solder 22 AWG red from the jack's centre pin to the switch, and from the switch to the 5 V lever connector.
   Black from the jack's outer pin to the GND lever connector.
3. Plug the adapter in and measure: 5.0 V at the lever connectors, plus on the red side. Unplug again.
4. Make the two servo pigtails. Cut three red male-female jumpers, strip the cut ends and solder them together to one
   10 cm red 22 AWG lead; do the same with three brown (or black) jumpers and a black lead. Heat shrink over each
   joint. The male ends take the servo plugs in step 4, so each lever connector only gets one lead per rail.
5. Solder the 1N5819 to a red male-female jumper: anode (no band) on the lever-connector side, band towards the
   female end that goes on the ESP32 5V pin. Cover with heat shrink.
6. Divider: 10k from a 5 V lead to a jumper for GPIO10, 10k from there to GND, 100 nF across the lower 10k.
7. Each 5-port lever connector takes exactly five wires. 5 V: switch lead, red pigtail, capacitor plus, divider top,
   diode anode. GND: jack lead, black pigtail, capacitor minus, divider bottom, ESP32 GND jumper.
8. Stick both lever connectors to the base plate with foam tape, inside the tower outline: side by side about 19 mm
   from the back edge and about 1 mm apart, wire openings facing the card, the GND connector on the left and the
   5 V connector ending about 1 mm left of the ESP32 cradle's end stop. Stand the capacitor on foam tape behind the
   5 V connector, between the DC jack and the rocker (see the render).

![Inside the tower (top removed): ESP32 in its cradle, lever connectors, capacitor, DC jack and rocker.](renders/detail-tower-inside.png)

### 3. Base plate and tower

1. If your ESP32-S3 board came with loose header strips, solder them on first (pins on the side away from the
   chip, so they point up in the cradle). Slide the ESP32 into the cradle on the base plate, pins up, USB ports
   towards the right wall.
2. Stick the keypad into its pocket, tail towards the front edge. Fold the tail through the notch under the plate,
   plug seven male-female jumpers onto its connector and run them in the underside groove to the hole into the
   tower.
3. Lay the jumpers and the power leads in place, set the tower over them and screw it on from below with four
   M3 x 8 screws.

### 4. Wiring to the ESP32

| GPIO | Goes to |
|---|---|
| GPIO4 | shoulder servo signal (orange) |
| GPIO5 | elbow servo signal (orange) |
| GPIO6 | pen-lift servo signal (orange) |
| GPIO7 | keypad pin 1 (row 1) |
| GPIO15 | keypad pin 2 (row 2) |
| GPIO16 | keypad pin 3 (row 3) |
| GPIO17 | keypad pin 4 (row 4) |
| GPIO18 | keypad pin 5 (column 1) |
| GPIO8 | keypad pin 6 (column 2) |
| GPIO9 | keypad pin 7 (column 3) |
| GPIO10 | servo-rail divider mid-point of 10k / 10k |

Plug each servo's red and brown sockets onto one male end of the red and the black pigtail (step 2.4) and its orange
socket onto a male-female jumper to the GPIO in the table. ESP32 5V pin from the diode, ESP32 GND to the GND lever
connector. Keypad pins are counted left to right with
the keys facing you and the tail at the bottom. Some keypads use another pin order: with the multimeter on
continuity, key 1 must connect pins 1 and 5, key 5 pins 2 and 6, key # pins 4 and 7. If yours differs, swap the
jumpers to match. After flashing, the console command `keys` prints the row and column of each press, and the
`kp_map` setting (firmware README) remaps the keys without rewiring.

![Wiring diagram (also in this repository as docs/wiring.svg).](docs/wiring.png)

### 5. Shoulder servo and link 1

1. Feed the shoulder servo through the cut-out in the tower top, spline to the front, and screw its ears down with
   two M2 x 8 screws. Do it now: link 1 covers the front screw later.
2. Fit the elbow servo into the cut-out at the end of link 1 from below, ears on top, spline up, and screw the
   ears with two M2 x 8 screws (before link 2 goes on).
3. Screw a single-arm horn into the recess under link 1 with two M2 x 6 screws (arm along the link).
4. Centre the shoulder servo (section 7), push link 1's horn onto the spline pointing about 55 degrees to the right of
   straight ahead (towards the keypad side), and fit the servo's spline screw through the access hole.
5. Feed the elbow servo lead down the hole in the tower top with a loose loop.

### 6. Link 2, pen lift and carrier

1. Screw the lift servo to the two posts on link 2 (lying on its side, spline facing the side where the carrier tab
   sticks out), two M2 x 8 screws through the ears from the spline side.
2. Screw the second single-arm horn into the recess under link 2 (two M2 x 6), centre the elbow servo, and push
   link 2 onto the elbow spline at a right angle to link 1, turned to the left; fit the spline screw through the access hole on top.
3. Put the carrier into the pen head (key rib forwards), push a marker through it until the tip is 1-2 mm below the
   carrier, and tighten the M3 x 12 clamp screw lightly.
4. Fit the third horn on the lift servo (section 7 gives the angle) so it swings up under the tab of the carrier.

![Pen head: lift servo on its side, the horn under the carrier tab, marker in the carrier.](renders/detail-pen-lift.png)

### 7. Firmware, first start and calibration

Do parts A and B when step 5.4 sends you here (the horns go on centred servos), and the rest after step 6.

**A. Flash the firmware.** The firmware is in the `firmware/` folder of this repository. Connect the USB-C
data cable; either USB-C port of the ESP32-S3 flashes; the console is on the port marked UART (115200 baud, newline). With the Arduino
IDE: add `https://espressif.github.io/arduino-esp32/package_esp32_index.json` under Preferences > Additional boards
manager URLs, install "esp32 by Espressif Systems" version 3.3.13, open `firmware/ttt/ttt.ino`, choose the board
"ESP32S3 Dev Module", keep the default settings (USB CDC On Boot: Disabled) and upload. With arduino-cli:

```
arduino-cli core install esp32:esp32@3.3.13
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/ttt
arduino-cli upload -p <port> --fqbn esp32:esp32:esp32s3 firmware/ttt
```

The adapter may be on or off while you flash. On USB power alone the servos never get a pulse: the firmware waits
until the servo rail has read at least 4.5 V for 1 s. Open the serial monitor and type `help`.

**B. Centre the servos and fit the horns.** Card out of the pocket. Switch the adapter on: after about 1 s the LED
turns dim white and the servos hold the park position. LED stays dark: your board uses GPIO48, type
`set rgb_pin 48` (the change applies at once and is stored). Type `centre`: all three servos now hold 1500 us until you
type `stop`. Fit the horns as steps 5.4, 6.2 and 6.4 describe:

1. Link 1: about 55 degrees to the right of straight ahead (towards the keypad side).
2. Link 2: at a right angle to link 1, turned to the left.
3. Lift horn: pointing forwards towards the pen head and slightly up (about 16 degrees).

Fit each spline screw, then type `stop`: the pen goes up and the arm travels to the park point left of the card.

**C. Check the turning directions.** `us sh 1600` holds the shoulder at 1600 us for 2 s: link 1 must turn
counter-clockwise seen from above (its tip swings towards the player). If it turns the other way, type `set dir1 -1`.
`us el 1600` must turn link 2 counter-clockwise relative to link 1 (it folds further towards link 1); if not,
`set dir2 -1`. The arm returns after 2 s.

**D. Pen test.** Put a card in the pocket. `pen down` moves the arm over the grid centre and lowers the pen; the
collar must sit free above the pen head (gap 2-4 mm) and the tip must touch the card. `pen up` must lift the collar
at least 5 mm. Adjust with `set pen_down_us <us>` and `set pen_up_us <us>` (5 us steps; the change applies at once
and is stored), then `park`. If the pen floats with the collar resting on the head, lower `pen_down_us`.

**E. Calibrate the arm (three crosses).** Remove the card so the three engraved crosses in the pocket floor are free.
Type `cal start`, then for each cross m = 1, 2, 3:

1. `cal goto m`: the arm moves near cross m and lowers the pen lightly.
2. `jog 1 <n>` moves the shoulder and `jog 2 <n>` the elbow by n us (use +-10, then +-1) until the pen tip sits on
   the centre of the cross.
3. `cal capture m`.

Then `cal fit`. It answers with the fitted values, or refuses (and keeps the old values) when a cross was captured
badly: a slope outside 3-15 us per degree, a residual above 15 us, or a direction that differs from `dir1`/`dir2`.
Repeat that cross and fit again. `cal save` stores the calibration, `cal end` parks the arm. Without a calibration
the robot uses the nominal servo map, which can put the marks a few millimetres off.

**F. Test drawing.** Card in: `square` draws a 60 mm square around the grid centre and `grid` draws the grid only.
The lines must be straight and the square closed; if the corners miss, repeat part E. `0` on the keypad or `stop` on
the console stops at once at any time: the pen goes up, the arm holds for 0.3 s and parks.

**G. Wi-Fi page (optional).** There is no default password. Type `wifi <password>` (8 to 63 characters, no spaces):
the board starts the access point `TicTacToe-XXXX` and prints its name, never the password. Join it with a phone and
open `http://192.168.4.1/`: you get the board to tap, New card, Robot starts, STOP, the draw-my-mark and level
switches, Test and settings (pen test, servo test, speeds) and Calibrate (the same steps as part E). The newest page
takes over; an older page is refused but its STOP still works. `wifi off` removes the password. Without a password
Wi-Fi stays off and the keypad works on its own.

The LED tells you the state: dim white idle, blue new card, purple drawing, yellow your move, green robot won, white
draw, cyan blinking test or calibration, slow red blink no servo power (adapter off or below 4.3 V), fast red blink
a refused key. LED stays dark: your board uses GPIO48, type `set rgb_pin 48`. After 120 s at the park point the servos rest without pulses; the next move wakes them.

### 8. Playing

Put a 4 x 6 inch index card (or A6) in the pocket. Press **\*** (the arm parks), check the card, press **\*** again:
the robot draws the grid. Press **#** if the robot should start. Then press 1-9 for your move; the robot draws your
mark (or draw it yourself with `draw_human` off) and answers. **0** stops the arm at once and parks it.

![Seen from above from the player's side: grid, an X and an O on the card, keypad beside the card, tower at the back.](renders/detail-top.png)

## Bill of Material and build guide (PDF)

- **Bill of Material (web page):** [open in the browser](https://toolknox.github.io/hawkridge-tic-tac-toe-robot/bill-of-material.html) - click straight through to each part.
- More Hawkridge builds: [browse every project with its parts list](https://toolknox.github.io/?utm_source=github&utm_medium=readme&utm_campaign=tic-tac-toe-robot)
- [Bill of Material (PDF)](docs/Tic-Tac-Toe%20Robot%20-%20Pen%20Arm%20That%20Draws%20the%20Grid%20and%20Never%20Loses%20-%20Bill%20of%20Material.pdf) - every part to buy, with shop links.
- [Build Guide (PDF)](docs/Tic-Tac-Toe%20Robot%20-%20Pen%20Arm%20That%20Draws%20the%20Grid%20and%20Never%20Loses%20-%20Build%20Guide.pdf)

## Repository contents

- `firmware/` - Hawkridge's own ESP32-S3 firmware (MIT, `firmware/LICENSE`): the sketch `ttt/` (`ttt.ino`, `config.h` with the settings, `pins.h` with the pin map, `ttt_logic.h` with the arm kinematics, drawing, pen lift, minimax player, keypad, calibration, servo-rail check, serial console and web API, `web_page.h` with the phone page), host unit tests, a mutation check and a host build of the web API with `serve_page.py` in `host-tests/`, a Wokwi simulation in `wokwi/` and a README with every command.
- `print-files/` - the 5 print files (STL, 5 prints): base plate, tower, link 1, link 2 and the pen carrier.
- `cad/` - CadQuery source of every part and the assembly (`params.py` holds every dimension), the geometry check in `checks/`, and the exported STL and STEP files in `out/`.
- `renders/` - CAD renders of the assembled robot.
- `docs/` - this build guide as Markdown and PDF, the Bill of Material PDF, the wiring diagram (SVG and PNG), the firmware specification, the design rules, the sources for bought-part dimensions and the list of risks only a real build can show.
- `.github/workflows/firmware.yml` - the firmware check (host tests, sanitizer run, mutation check, web API host build and ESP32-S3 compile).

## Licence

Designed by Hawkridge. Printed parts, CAD, STL/STEP files, renders and documents: Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0), see `LICENSE.md`. Firmware in `firmware/`: MIT licence (`firmware/LICENSE`).
