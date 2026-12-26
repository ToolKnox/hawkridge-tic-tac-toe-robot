"""Every dimension of the tic-tac-toe robot (mm, degrees). A builder may change any value here and re-run export.py
and checks/geometry_check.py. Bought-part values cite docs/sources.md (S-ids); values marked ASSUMED are not from a
maker drawing and are listed in docs/risks.md.

Assembly frame: z = 0 is the top face of the base plate, the shoulder axis is the z axis, +x to the builder's right,
+y towards the player. The tower stands behind the card (y < 14), the card pocket and the keypad are in front.
"""

# ---------------------------------------------------------------- shared clearances (docs/design-rules.md)
M3_CLEAR = 3.4            # ISO 273 medium (S10)
M3_INSERT_HOLE = 4.0      # heat-set insert pilot (S11)
M3_INSERT_DEPTH = 7.0     # insert length 5.7 + 1.3
INSERT_OD = 4.4           # stand-in OD (knurl 4.4-4.6), overlaps the 4.0 pilot by design ("melt-in")
INSERT_L = 5.7
M3_HEAD_D = 5.5           # ISO 4762 dk max (S28)
M3_HEAD_H = 3.0           # ISO 4762 k max (S28)
M3_CBORE_D = 6.0          # counterbore for an M3 socket head (head 5.5 + 0.25 per side)
M2_PILOT = 1.7            # pilot hole for the M2 self-tapping screws that come with the servo (O5 rule)
M2_SCREW_D = 2.0
M2_HEAD_D = 3.8           # ASSUMED pan head of the servo screws (O5 value)
M2_HEAD_H = 1.4
SLIDE_CLR = 0.2           # sliding fit per side (boards, servos in cut-outs)
LOOSE_CLR = 0.3           # loose locating / sliding pen carrier per side
MOVE_CLR = 1.0            # moving clearance, checked by sampling
CONTACT_EPS = 0.05        # mm3: a "contact" (horn pushing the carrier) may overlap at most this much (tessellation)

# ---------------------------------------------------------------- arm kinematics (cad/kin.py)
L1 = 85.0                 # shoulder axis -> elbow axis
L2 = 85.0                 # elbow axis -> pen axis
ELBOW_SIGN = 1            # elbow branch used by the firmware (+1: q2 > 0, the elbow sits to the right of the arm)
Q1_MID = 35.0             # link-1 direction (deg from +x) at servo 90 (centre of the sampled q1 range -15.7..86.4)
Q2_MID = 92.0             # link-2 angle relative to link 1 at servo 90 (centre of q2 42.5..142.2)
SERVO_LIMIT = (10.0, 170.0)   # every sampled pose must stay inside this servo-angle window

# ---------------------------------------------------------------- game area
CELL = 30.0               # grid cell; 3 x 3 cells = 90 mm grid
GRID_CY = 103.0           # grid centre y (grid spans y 58..148)
MARK_FRAC = 0.6           # X and O size as a fraction of the cell (18 mm)
DRAW_MARGIN = 3.0         # the pen may go this far outside the grid square
PARK_XY = (-70.0, 72.0)   # pen-up park point, left of the card, so the player sees the whole card
CAL_MARKS = ((40.0, 62.0), (-42.0, 95.0), (15.0, 145.0))   # engraved crosses in the pocket floor; three distinct q1 and q2

# ---------------------------------------------------------------- card (S29: US 4 x 6 in index card; ISO A6 also fits)
CARD_W = 101.6            # along x (portrait)
CARD_L = 152.4            # along y
CARD_T = 0.25             # ASSUMED card thickness
POCKET_W = 106.0          # takes 4 x 6 in (101.6 x 152.4) and A6 (105 x 148)
POCKET_L = 154.0
POCKET_D = 0.8
POCKET_Y0 = 16.6
NOTCH_R = 12.0            # finger notch at the front edge of the pocket
NOTCH_D = 2.5
ENGRAVE_D = 0.4           # calibration crosses
ENGRAVE_W = 0.8
ENGRAVE_L = 8.0

# ---------------------------------------------------------------- base plate
PLATE_X0, PLATE_X1 = -80.0, 135.0
PLATE_Y0, PLATE_Y1 = -40.0, 175.0
PLATE_T = 6.0
PLATE_CHAMFER = 6.0
GROOVE_W = 14.0           # underside cable groove (keypad ribbon + jumper wires)
GROOVE_D = 3.0
GROOVE_PATH = ((95.5, 175.0), (95.5, 30.0), (60.0, 30.0), (60.0, 4.0))   # underside groove centre line
WIRE_HOLE = (60.0, 4.0, 12.0, 6.0)   # x, y, size x, size y of the hole up into the tower
TAIL_NOTCH_W = 24.0       # front-edge notch where the keypad tail wraps under the plate
TAIL_NOTCH_D = 4.0

# ---------------------------------------------------------------- keypad (S30: 70 x 77 x 1 mm, tail + connector 85 mm)
KEYPAD_W = 70.0
KEYPAD_L = 77.0
KEYPAD_T = 1.0
KEYPAD_POCKET = (60.0, 131.0, 92.0, 170.0)   # x0, x1, y0, y1 (keypad + 0.5 per side)
KEYPAD_POCKET_D = 0.6
TAIL_W = 20.0             # ASSUMED ribbon tail width

# ---------------------------------------------------------------- tower (electronics box under the shoulder servo)
TOWER_X0, TOWER_X1 = -42.0, 100.0
TOWER_Y0, TOWER_Y1 = -40.0, 13.6
TOWER_TOP = 38.0          # top face: the shoulder servo's ears rest here
WALL = 2.4
TOP_T = 2.4
CORNER_BOSS = 8.0         # insert bosses in the four inner corners (insert from below)
TOWER_SCREWS = ((-38.0, -36.0), (-38.0, 9.6), (96.0, -36.0), (96.0, 9.6))
EAR_BOSS = (6.0, 6.0, 8.0)   # x, y, height of the bosses under the top for the servo-ear screws
DCJACK = dict(x=-25.0, z=16.0, hole=12.0)   # back wall; hole ASSUMED (DC-022 style)
ROCKER = dict(x=12.0, z=18.0, w=9.1, h=13.9)   # back wall cut-out (S8: 9-9.1 x 13.7-14), long side vertical
USB_SLOT = (24.0, 9.0)    # right wall slot in front of both USB-C ports (y size, z size)
CABLE_HOLE = (-20.0, -6.0, 9.0)   # x, y, d: arm servo leads enter the tower here (service loop)
# Power rails: one 5-port lever connector per rail. Envelope of both listings' drawings (S31 AliExpress 26.4 across the
# ports x 21.8 in the wire direction x 14.4 high; S31a Amazon 29.9 x 17.7 x 9.9): 29.9 x 21.8 x 14.4. Each rail
# carries 5 conductors because the three servo leads of a rail are soldered into one pigtail first (guide step 2.4).
# Four connectors (two per rail) do not fit in the tower (a placement search found room for at most
# 2 with wire room).
LEVER_W, LEVER_D, LEVER_H = 29.9, 21.8, 14.4
LEVER_WIRE = 8.0          # free space in front of the wire entries (bend room), checked like the Dupont keep-outs
LEVER_GND = (-33.9, -20.6)   # min corner (x, y) on the base plate, wire entries facing +y (front); 1.0 from the jack
LEVER_5V = (-3.0, -20.6)     # 1.0 right of the GND one, 0.9 left of the ESP32 end stop; under the shoulder servo
CAP_XY = (-5.0, -30.0)       # 470 uF capacitor, standing between the DC jack and the rocker

# ---------------------------------------------------------------- ESP32-S3-DevKitC-1 v1.1 (S17: 62.74 x 25.40 PCB)
ESP_L = 62.74
ESP_W = 25.40
ESP_PCB_T = 1.6
ESP_X0 = 30.0             # antenna end at x0, USB end at x0 + L (towards the right wall)
ESP_YC = -14.0
ESP_RIB = (12.0, 4.0)     # cradle: centre rib under the PCB (width, top height) between the pin rows
ESP_PIN_IN = 1.27         # header rows 1.27 in from the long edges (S17)
ESP_TAIL = 2.5            # ASSUMED pin tails below the PCB
DUPONT_TOP = 33.0         # keep-out: Dupont plugs on the header pins up to this height
ESP_SIDE_H = 7.6          # side walls of the cradle

# ---------------------------------------------------------------- MG90S micro servo (S27, S27a, S27b)
SERVO_B = 22.8            # case length
SERVO_D = 12.4            # case width
SERVO_CASE_H = 22.7       # ASSUMED main case top
SERVO_C = 28.4            # case bottom to cover top
SERVO_A = 32.5            # case bottom to spline tip
SERVO_E = 32.1            # over the ears
SERVO_F = 18.5            # case bottom to ear underside
SERVO_EAR_T = 2.5
SERVO_SHAFT_END = 5.8     # shaft centre from the case end (S27b)
SERVO_EAR_HOLES = 27.5    # ASSUMED (scaled from S27a)
SERVO_EAR_HOLE_D = 2.0    # ASSUMED
SERVO_SPLINE_D = 4.8
SERVO_HORN_TOP = 35.5     # case bottom to horn top (S27a)
HORN_HUB_D = 7.0          # ASSUMED single-arm horn
HORN_HUB_Z0 = 30.5        # ASSUMED hub bottom above the case bottom
HORN_T = 1.6              # ASSUMED arm thickness
HORN_L = 16.0             # ASSUMED tip radius
HORN_TIP_W = 4.0          # ASSUMED
HORN_SCREW_R = (9.0, 13.0)   # ASSUMED radii of the two horn holes used
HORN_HOLE_D = 1.0         # ASSUMED horn hole (the M2 self-tapper cuts its own thread through it)
SERVO_MASS = 13.4         # g (S27)

# ---------------------------------------------------------------- z stack
SH_CASE_Z0 = TOWER_TOP - SERVO_F                      # 19.5 shoulder servo case bottom
SH_HORN_TOP = SH_CASE_Z0 + SERVO_HORN_TOP             # 55.0
LINK_T = 6.0
LINK_W = 22.0
L1_Z0 = SH_HORN_TOP - HORN_T                          # 53.4 link 1 underside (horn arm in a recess)
L1_Z1 = L1_Z0 + LINK_T                                # 59.4
EL_CASE_Z0 = L1_Z1 - SERVO_F                          # 40.9 elbow servo hangs under link 1, ears on its top
EL_HORN_TOP = EL_CASE_Z0 + SERVO_HORN_TOP             # 76.4
L2_Z0 = EL_HORN_TOP - HORN_T                          # 74.8
L2_Z1 = L2_Z0 + LINK_T                                # 80.8
HORN_RECESS_CLR = 0.3     # horn recess: 0.3 per side, 0.2 above the horn
ACCESS_D = 5.0            # spline-screw access hole above each horn
L1_END = 98.0             # link 1 runs from -LINK_W/2 (round) to L1_END along its axis
L2_END = L2 + 12.0

# ---------------------------------------------------------------- pen head, carrier and lift servo (link-2 frame u, v, z)
HEAD_OD = 24.0
HEAD_TOP_ABOVE_HUB = 2.0
LIFT_HUB_U = L2 - 24.0    # lift servo shaft axis along v, at u = 61
LIFT_HUB_Z = L2_Z1 + SERVO_D / 2                      # 87.0 servo lying on its side on link 2
HEAD_TOP = LIFT_HUB_Z + HEAD_TOP_ABOVE_HUB            # 89.0
HORN_V = 14.5             # lift horn plane (v), beside the head boss
CARRIER_OD = 16.0
HEAD_BORE = CARRIER_OD + 2 * LOOSE_CLR                # 16.6 sliding fit
PEN_BORE = 12.0           # pens with a barrel up to 11.5 mm
KEY_W, KEY_H = 3.0, 1.5   # anti-turn key on the carrier (+u side) ...
KEY_SLOT_W = KEY_W + 2 * LOOSE_CLR                    # ... in a slot in the head bore
KEY_SLOT_D = KEY_H + 0.5
PEN_GAP = 4.0             # collar above the head top with the pen down (takes up to 4 mm of arm droop)
PEN_LIFT = 6.0            # pen tip lift with the pen up (nominal)
COLLAR_OD = 24.0          # = head OD: keeps 1.5 mm from the lift servo's front ear
COLLAR_H = 8.0
TUBE_L = 22.0             # carrier tube below the collar
TAB = (-16.0, 2.0, 11.0, 23.0)   # lift tab on the collar: u0, u1 (rel. to the pen axis), v0, v1
CLAMP_Z = COLLAR_H / 2    # clamp screw height in the collar
CLAMP_SCREW_L = 12.0      # M3 x 12 into an insert in the collar, end at the pen surface for a 10 mm pen
LIFT_DOWN_DEG = -15.0     # lift horn angle (from +u towards +z) with the pen down
LIFT_UP_DEG = 48.0        # lift horn angle with the pen up (checked: lift >= PEN_LIFT, tip stays under the tab)
LIFT_POST_V = (-8.0, -1.7)   # posts behind the ears (v range): ear underside at v = -1.7
LIFT_POST_HALF = 2.0
PEN_D = 10.0              # ASSUMED stand-in marker
PEN_LEN = 140.0           # ASSUMED

# ---------------------------------------------------------------- masses for the stability / load estimates (g)
MASS = dict(pen=10.0, keypad=7.5, esp32=10.0, card=2.0)   # ASSUMED except keypad (S30)

# ---------------------------------------------------------------- print estimate settings (docs/design-rules.md)
PLA_DENSITY = 1.24
SKIN_MM = 1.2
INFILL = 0.30
FLOW_MM3_S = 8.0
