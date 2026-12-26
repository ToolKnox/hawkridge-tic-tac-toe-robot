# Risks: what only a real build can show

The geometry check (`cad/checks/geometry_check.py`) proves fits, clearances, hole alignment, reach, the servo window
and the pen-lift travel on paper. These items need a printed, wired robot:

| Id | Risk | Why it is open | What to check on the first build |
|---|---|---|---|
| R1 | Arm droop | The arm hangs on two servo splines (bending at the shoulder up to about 80 N mm, `results.json` layout). Servo bearing play tilts link 2; the carrier takes up to 4 mm (`PEN_GAP`). | With the pen down at the far corner, the collar must still sit free above the head. If it rests on the head, raise the card (spacer sheet) or shorten the gap in params.py. |
| R2 | Line quality and accuracy | Hobby servos have about 0.5 deg dead band and gear backlash: about 1.5-3 mm at full reach. Marks are 18 mm in 30 mm cells, so this is fine for the game, not for fine drawing. | Run `square` and the calibration; lines should close within 3 mm. |
| R3 | Calibration marks | The fit assumes the CAD link lengths; print shrink or a horn fitted one spline tooth off is absorbed by the fit, a bent link is not. Fit residual limit 15 us. | Capture the three crosses; if the fit is refused, re-capture slowly. |
| R4 | Horn shape (ASSUMED) | Horn arm length (16 mm), hub (7 mm) and screw radii (9, 13 mm) vary by seller. The recess is 0.3 mm larger per side; screw pilots may not meet the horn holes. | If the horn does not fit the recess, file it or reprint with the measured values in params.py (HORN_*). Drill new pilots through the horn holes if needed. |
| R5 | Lift horn under the tab | The lift needs the horn tip to reach the carrier tab (tip centre about 14.6 mm behind the pen axis at 48 deg). A shorter horn lifts less. | Pen test: pen up must lift the collar at least 5 mm. Adjust `pen_up_us`. |
| R6 | Printed sliding fit of the carrier | 0.3 mm per side; printers differ. Too tight: the pen does not drop; too loose: the line wobbles. | The carrier must fall by its own weight with the pen in it. Sand the tube or scale the bore. |
| R7 | Servo ear screw pilots (ASSUMED hole spacing 27.5 mm) | Ear-hole spacing is scaled from the drawing. | If the pilots are off, drill through the ear holes into the plastic (1.6 mm drill). |
| R8 | Keypad pin order | Clones may not follow the Adafruit 419 order (S30b). | Console `keys`; swap jumpers or set `kp_map`. |
| R9 | DC jack hole (ASSUMED 12 mm) | Panel jacks are sold with 8, 11 and 12 mm threads. | Package card: pick a listing whose photo states the hole; open the hole with a step drill if needed. |
| R10 | Base plate warping | 215 x 215 mm, 6 mm thick plate; a warped plate lifts the card. | Use a brim; the card pocket must lie flat. |
| R11 | Pen pressure | Gravity only (carrier + marker about 15 g). Dry or hard pens may skip. | Use felt-tip markers; ballpoints need more pressure. |
| R12 | Cable routing | Elbow and pen servo leads run along the arm into the tower hole with a service loop; a short loop can pull the arm. | Move the arm by hand over the whole card before power-up; the leads must not tug. |
| R13 | Pen during idle rest | After 120 s at the park point the firmware stops all pulses (spec 4); the pen-lift servo then has no holding torque and gravity may back-drive it, so the pen can sink onto the base plate beside the card. | Watch the pen at the park point after 2 minutes. If it sinks, raise `idle_s` (up to 600 s) or keep the marker capped between games. |
