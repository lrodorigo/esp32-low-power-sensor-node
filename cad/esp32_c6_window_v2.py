"""Parametric 3D-printable PEBBLE Window-Frame Enclosure (v2) + Matching Horizontal Magnet Holder
for ESP32-C6 Low-Power Sensor Node.

Design language (Aqara / Eve pebble style):
  - Big pillowy R=6.5 mm front vertical corners + R=2.5 mm flat-tape back corners
  - Smooth R=2.2 mm rounded top lid + R=1.6 mm rounded bottom edge (zero boxy edges)
  - Symmetrical top-anchored vertical rounded pill button (LED1 stays completely clear below!)
    with a tiny 0.4 mm snap-free micro-bridge at the bottom apex -> zero slicer supports!
  - Tighter snug lid fit (FDM_FIT=0.15 mm) with crisp 45-deg snap-fit click detents
  - Twin pebble horizontal magnet holder for 3x (D=6x6 mm) neodymium cylinders
"""

from pathlib import Path
from build123d import *

# ---------------------------------------------------------------------------
# Measured PCB + BT1 envelope (from esp32-ulp-temp.step, without J1/J2/J3)
# ---------------------------------------------------------------------------
PCB_W = 33.65        # Original Y: -16.825 .. +16.825
PCB_H = 60.20        # Original X: -30.10 .. +30.10
BT1_BACK_Y = -15.19  # Battery holder back face
MAX_FRONT_Y = 4.82   # Tallest populated front feature (BT1 tabs / U6 shield)

# ---------------------------------------------------------------------------
# Pebble v2 Enclosure parameters (mm)
# ---------------------------------------------------------------------------
WALL_LEFT = 1.6      # +X wall (viewer's left)
WALL_HALL = 1.2      # -X wall (viewer's right, thin for Hall sensor U3)
WALL_FRONT = 1.6     # Front wall (+Y, toward room)
WALL_BACK = 1.4      # Flat back wall (-Y, taped directly to window frame)
WALL_BOT = 2.0       # Bottom floor (thick enough for smooth R=1.6 mm bottom fillet)

R_FRONT_OUT = 5.5    # Pillowy rounded front vertical corners (keeps >=1.2 mm wall over R_FRONT_IN=3.5)
R_BACK_OUT = 2.5     # Clean back corners (keeps wide flat tape surface & clears BT1)
R_FRONT_IN = 3.5     # Generous inner front corner (>=0.76 mm clearance around Hall sensor U3!)
R_BACK_IN = 1.2      # Matching inner back corners

CLEAR_X = 0.60       # Smooth slide-in side clearance around PCB per side (zero binding!)
CLEAR_BACK = 1.31    # Inner back wall at -16.50 mm (1.15 mm AA battery negative cradle + 0.9 mm pull-tab)
CLEAR_FRONT = 0.80   # Clearance in front of U6/BT1 (+4.82 -> +5.62)
CLEAR_BOT = 1.20     # Clearance under PCB bottom edge (airflow under SHT4x)
CLEAR_TOP = 1.45     # Clearance above antenna tip to lid underside
FDM_FIT = 0.15       # Tighter snug lid skirt clearance per side

# Derived inner & outer box coordinates
INNER_X_MIN = -0.5 * PCB_W - CLEAR_X              # -17.225 mm
INNER_X_MAX = +0.5 * PCB_W + CLEAR_X              # +17.225 mm
INNER_W = INNER_X_MAX - INNER_X_MIN               # 34.45 mm
OUTER_X_MIN = INNER_X_MIN - WALL_HALL             # -18.425 mm
OUTER_X_MAX = INNER_X_MAX + WALL_LEFT             # +18.825 mm
OUTER_W = OUTER_X_MAX - OUTER_X_MIN               # 37.25 mm
X_MID = 0.5 * (OUTER_X_MIN + OUTER_X_MAX)         # +0.20 mm

INNER_Y_MIN = BT1_BACK_Y - CLEAR_BACK             # -16.20 mm
INNER_Y_MAX = MAX_FRONT_Y + CLEAR_FRONT           # +5.62 mm
OUTER_Y_MIN = INNER_Y_MIN - WALL_BACK             # -17.60 mm
OUTER_Y_MAX = INNER_Y_MAX + WALL_FRONT            # +7.22 mm
OUTER_D = OUTER_Y_MAX - OUTER_Y_MIN               # 24.82 mm
Y_MID = 0.5 * (OUTER_Y_MIN + OUTER_Y_MAX)         # -5.19 mm

Z_PCB_OFFSET = WALL_BOT + CLEAR_BOT + 30.10       # 33.30 mm
Z_PCB_BOT = WALL_BOT + CLEAR_BOT                  # 3.20 mm
Z_PCB_TOP = Z_PCB_OFFSET + 30.10                  # 63.40 mm
Z_ANT_TOP = Z_PCB_OFFSET + 36.15                  # 69.45 mm
Z_LID_SKIRT_BOT = Z_ANT_TOP + CLEAR_TOP           # 70.90 mm
LID_SKIRT_H = 4.0
BOX_H = Z_LID_SKIRT_BOT + LID_SKIRT_H             # 74.90 mm
LID_CAP_H = 3.0                                   # Taller cap for smooth pillowy R=2.2 mm top fillet!

# Exact sensor / UI coordinates in Case frame
VEML_X, VEML_Z = 9.76, Z_PCB_OFFSET - 20.50       # (+9.76, 12.80)
LED_X, LED_Z = 0.22, Z_PCB_OFFSET - 3.60          # (+0.22, 29.70)
BTN_X, BTN_Z = -0.02, Z_PCB_OFFSET - (-3.02)      # (-0.02, 36.32)
HALL_Z = Z_PCB_OFFSET - 10.26                     # 23.04 (on -X thin wall)

# ---------------------------------------------------------------------------
# Magnet Holder parameters: 3x horizontal (D=6.0 mm x H=6.0 mm) neodymium cylinders
# ---------------------------------------------------------------------------
MAG_D = 6.0
MAG_H_EACH = 6.0
MAG_COUNT = 3
MAG_BORE_D = MAG_D + 0.35                         # 6.35 mm horizontal bore
MAG_STACK_L = MAG_COUNT * MAG_H_EACH + 0.40       # 18.40 mm
MAG_PLUG_L = 2.4                                  # Flush press-fit plug

MH_WALL_HALL = 1.2                                # Thin wall facing Hall U3
MH_W = MH_WALL_HALL + MAG_STACK_L + MAG_PLUG_L    # 22.00 mm
MH_D = OUTER_D                                    # 24.82 mm (exact same depth Y as box!)
MH_H = 12.0                                       # Compact 12.0 mm height (room for R=2.0 mm top/bottom fillets)
MAG_Y_CENTER = 2.20                               # Exact Y center of Hall sensor U3


def pebble_sketch(cx: float, cy: float, w: float, d: float, r_front: float, r_back: float):
    """Draw a rounded rectangle with larger front (+Y) corners and smaller back (-Y) corners."""
    with Locations((cx, cy)):
        Rectangle(w, d)
    sk = BuildSketch._get_context()
    verts = sk.vertices()
    v_front = [v for v in verts if v.Y > cy]
    v_back = [v for v in verts if v.Y < cy]
    fillet(v_front, radius=r_front)
    fillet(v_back, radius=r_back)


def build_window_body() -> Part:
    """Build sleek pebble flat-back window enclosure body (prints upright on Z=0, zero supports)."""
    with BuildPart() as body:
        # Outer pebble shell (R=6.5 mm front, R=2.5 mm back)
        with BuildSketch(Plane.XY):
            pebble_sketch(X_MID, Y_MID, OUTER_W, OUTER_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=BOX_H)

        # Smooth rounded bottom perimeter fillet (R=1.6 mm -> soft pebble feel, prints cleanly)
        bot_edges = body.faces().sort_by(Axis.Z)[0].edges()
        fillet(bot_edges, radius=1.6)

        # Subtle 0.35 mm shadow-line bevel around top rim
        top_edges = body.faces().sort_by(Axis.Z)[-1].edges()
        chamfer(top_edges, length=0.35)

        # Hollow inner cavity with matching front/back corner radii
        with BuildSketch(Plane.XY.offset(WALL_BOT)):
            pebble_sketch(
                0.0,
                0.5 * (INNER_Y_MIN + INNER_Y_MAX),
                INNER_W,
                INNER_Y_MAX - INNER_Y_MIN,
                R_FRONT_IN,
                R_BACK_IN,
            )
        extrude(amount=BOX_H - WALL_BOT + 1.0, mode=Mode.SUBTRACT)

        # Bottom support pads under BT1 left/right corners raised to Z=3.50 mm (BT1 bottom is at 3.55 mm)
        # Prevents the 0.35 mm vertical sag that caused Z rattle!
        pad_h = 1.50  # Z = 2.00 .. 3.50 mm (0.05 mm nominal clearance to BT1 at 3.55 mm)
        for sx in (-12.5, 12.5):
            with Locations((sx, -8.0, WALL_BOT + 0.5 * pad_h)):
                Box(5.5, 13.0, pad_h)

        # --- Sculpted Dual-AA Battery Negative Cradle + Center Pull-Tab Channel ---
        # Front face at Y=-15.22 mm (0.03 mm nominal clearance to BT1 plastic at -15.19) to eliminate Y rattle,
        # while the two AA cylinder negatives carve back to -16.35 mm for slightly protruding AA cells!
        cradle_h = (Z_LID_SKIRT_BOT - 1.5) - WALL_BOT  # Z = 2.0 .. 69.4 mm (clears lid skirt at 70.9)
        cradle_y_front = -15.22                        # Snug backing for BT1 plastic (-15.19)
        cradle_t = cradle_y_front - INNER_Y_MIN        # 1.28 mm
        with Locations((0.0, INNER_Y_MIN + 0.5 * cradle_t, WALL_BOT + 0.5 * cradle_h)):
            Box(INNER_W - 2.4, cradle_t, cradle_h)

        # Carve two AA cylindrical negatives (D=15.5 mm, centered on BT1 springs X=+/-7.25, Y=-8.60 -> back=-16.35)
        for sx in (-7.25, 7.25):
            with Locations((sx, -8.60, WALL_BOT + 0.5 * cradle_h)):
                Cylinder(radius=7.75, height=cradle_h + 1.0, mode=Mode.SUBTRACT)

        # Carve dedicated 6.7 mm wide center channel (X = -3.35..+3.35) for the 6.0 mm pcb_pull_tab
        with Locations((0.0, INNER_Y_MIN + 0.5 * cradle_t + 0.1, WALL_BOT + 0.5 * cradle_h)):
            Box(6.7, cradle_t + 0.4, cradle_h + 1.0, mode=Mode.SUBTRACT)

        # Front-bottom PCB retention lips at far left/right corners with 45-deg top lead-in ramp
        # Tightened to Y=+1.58 mm (0.07 mm nominal gap to PCB at +1.51) -> eliminates Y rattle at bottom!
        for sx in (-14.8, 14.8):
            with BuildSketch(Plane.YZ.offset(sx - 1.2)):
                with BuildLine():
                    Polyline(
                        (1.58, WALL_BOT),
                        (3.20, WALL_BOT),
                        (3.20, WALL_BOT + 3.4),
                        (2.40, WALL_BOT + 3.4),  # 45-deg lead-in funnel so PCB self-centers!
                        (1.58, WALL_BOT + 2.58),
                        close=True,
                    )
                make_face()
            extrude(amount=2.4)

        # --- SHT4x Pill-Shaped (Stadium) Ventilation Slots ---
        with BuildSketch(Plane.XY):
            for sx in (-6.0, -2.0, 2.0, 6.0):
                with Locations((sx, -2.0)):
                    SlotOverall(11.0, 2.0, rotation=90)
        extrude(amount=WALL_BOT + 0.5, mode=Mode.SUBTRACT)

        # Front-bottom sleek pill louvers (centered, clear of R=6.5 mm corners & VEML7700)
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.5)):
            for sz in (4.8, 7.4):
                with Locations((0.0, sz)):
                    SlotOverall(16.0, 1.5)
        extrude(amount=WALL_FRONT + 1.5, mode=Mode.SUBTRACT)

        # Lower side pill slots (both -X and +X)
        with BuildSketch(Plane.YZ.offset(OUTER_X_MIN - 0.5)):
            for sz in (5.0, 7.8):
                with Locations((-1.5, sz)):
                    SlotOverall(9.0, 1.5)
        extrude(amount=OUTER_W + 1.0, mode=Mode.SUBTRACT)

        # --- VEML7700 (U2) Optical Aperture with crisp 45-deg bezel ---
        with Locations(Location((VEML_X, OUTER_Y_MAX, VEML_Z), (90, 0, 0))):
            Cylinder(radius=2.4, height=WALL_FRONT + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
        with Locations(Location((VEML_X, OUTER_Y_MAX, VEML_Z), (90, 0, 0))):
            Cone(
                bottom_radius=2.4 + 1.3,
                top_radius=2.4,
                height=1.3,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # --- LED1 Light-Pipe Hole (D=1.9 mm) with subtle 0.45 mm outer chamfer ---
        with Locations(Location((LED_X, OUTER_Y_MAX, LED_Z), (90, 0, 0))):
            Cylinder(radius=0.95, height=WALL_FRONT + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
            Cone(
                bottom_radius=0.95 + 0.45,
                top_radius=0.95,
                height=0.45,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # --- SW3 (BTN) Symmetrical Top-Anchored Vertical Button with 45-deg Self-Supporting Tip ---
        # Anchored at TOP (Z=48.3), LED1 (Z=29.70) stays 100% clear below!
        # Bottom tip uses exact 45-deg slopes (instead of a semicircle) growing from a 1.0 mm
        # snap-free micro-bridge -> eliminates FDM stair-stepping and overhang droop completely!
        btn_w = 6.2                        # Tongue width (half-width = 3.10 mm)
        btn_gap = 0.55                     # Uniform 0.55 mm kerf
        btn_z_anchor = 48.3                # Hinge root above SW3
        hw = 0.5 * btn_w                   # 3.10 mm
        nose_hw = 0.70                     # 1.40 mm flat nose at bottom tip
        drop_45 = hw - nose_hw             # 2.40 mm vertical drop at exact 45 deg
        z_tip = BTN_Z - drop_45            # 33.92 mm

        # Outer 45-deg chevron profile offset outward by btn_gap (normal offset = btn_gap * sqrt(2) in Z)
        g_diag = btn_gap * 1.41421356
        hw_out = hw + btn_gap
        z_tip_out = z_tip - btn_gap

        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.5)):
            # Outer chevron-U shape
            with BuildLine():
                Polyline(
                    (BTN_X - hw_out, btn_z_anchor),
                    (BTN_X + hw_out, btn_z_anchor),
                    (BTN_X + hw_out, BTN_Z - (g_diag - btn_gap)),
                    (BTN_X + nose_hw + btn_gap * 0.414, z_tip_out),
                    (BTN_X - nose_hw - btn_gap * 0.414, z_tip_out),
                    (BTN_X - hw_out, BTN_Z - (g_diag - btn_gap)),
                    close=True,
                )
            make_face()
            # Subtract inner tongue (exact 45-deg bottom slopes)
            with BuildLine(mode=Mode.PRIVATE) as inner_l:
                Polyline(
                    (BTN_X - hw, btn_z_anchor + 1.0),
                    (BTN_X + hw, btn_z_anchor + 1.0),
                    (BTN_X + hw, BTN_Z),
                    (BTN_X + nose_hw, z_tip),
                    (BTN_X - nose_hw, z_tip),
                    (BTN_X - hw, BTN_Z),
                    close=True,
                )
            make_face(inner_l.edges(), mode=Mode.SUBTRACT)
            # Tiny 1.0 mm wide snap-free micro-bridge right under the 1.4 mm nose
            with Locations((BTN_X, z_tip - 0.5 * btn_gap)):
                Rectangle(1.0, btn_gap + 0.3, mode=Mode.SUBTRACT)
        extrude(amount=WALL_FRONT + 1.5, mode=Mode.SUBTRACT)

        # Thin cantilever slightly from 1.6 to 1.15 mm on inside for crisp ~1.2 N click
        btn_len = btn_z_anchor - z_tip
        with Locations((BTN_X, INNER_Y_MAX + 0.225, btn_z_anchor - 0.5 * btn_len)):
            Box(btn_w, 0.45, btn_len, mode=Mode.SUBTRACT)

        # Internal plunger boss pressing onto SW3 (45-deg self-supporting bottom)
        with BuildSketch(Plane.YZ.offset(BTN_X - 1.5)):
            with BuildLine():
                y_wall = INNER_Y_MAX + 0.45
                y_tip = 3.80
                Polyline(
                    (y_wall, BTN_Z + 1.5),
                    (y_tip, BTN_Z + 1.5),
                    (y_tip, BTN_Z - 1.2),
                    (y_wall, BTN_Z - 1.2 - (y_wall - y_tip)),
                    close=True,
                )
            make_face()
        extrude(amount=3.0)

        # Crisp 45-deg diamond tactile dot (45-deg bottom edges -> zero stair-stepping!)
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX)):
            with Locations((BTN_X, BTN_Z)):
                Rectangle(2.4, 2.4, rotation=45)
        extrude(amount=-0.45)

        # --- Hall Sensor (U3) Stadium Alignment Grooves (front + side) ---
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.1)):
            with Locations((OUTER_X_MIN + 7.5, HALL_Z)):
                SlotOverall(4.2, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.YZ.offset(OUTER_X_MIN - 0.1)):
            with Locations((MAG_Y_CENTER - 2.0, HALL_Z)):
                SlotOverall(4.4, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        # Subtle fingernail pry-slot on top +X side
        with BuildSketch(Plane.YZ.offset(OUTER_X_MAX + 0.1)):
            with Locations((Y_MID - 1.0, BOX_H - 0.65)):
                SlotOverall(8.5, 1.3)
        extrude(amount=-(WALL_LEFT + 0.5), mode=Mode.SUBTRACT)

        # --- Snap-fit V-grooves on inner front (+Y) & back (-Y) walls (45-deg self-supporting) ---
        z_snap = BOX_H - 2.2
        snap_w = 10.6
        with BuildSketch(Plane.YZ.offset(-0.5 * snap_w)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MAX - 0.1, z_snap - 0.78),
                    (INNER_Y_MAX + 0.48, z_snap - 0.20),
                    (INNER_Y_MAX + 0.48, z_snap + 0.20),
                    (INNER_Y_MAX - 0.1, z_snap + 0.78),
                    close=True,
                )
            make_face()
        extrude(amount=snap_w, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.YZ.offset(-0.5 * snap_w)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MIN + 0.1, z_snap - 0.78),
                    (INNER_Y_MIN - 0.48, z_snap - 0.20),
                    (INNER_Y_MIN - 0.48, z_snap + 0.20),
                    (INNER_Y_MIN + 0.1, z_snap + 0.78),
                    close=True,
                )
            make_face()
        extrude(amount=snap_w, mode=Mode.SUBTRACT)

    return body.part


def build_window_lid() -> Part:
    """Build pillowy rounded top lid (R=2.2 mm top fillet) with snug click detents."""
    skirt_w = INNER_W - 2 * FDM_FIT
    skirt_d = (INNER_Y_MAX - INNER_Y_MIN) - 2 * FDM_FIT
    skirt_wall = 1.4

    with BuildPart() as lid:
        with BuildSketch(Plane.XY.offset(BOX_H)):
            pebble_sketch(X_MID, Y_MID, OUTER_W, OUTER_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=LID_CAP_H)

        # Smooth pillowy R=2.2 mm rounded fillet around entire top perimeter!
        top_edges = lid.faces().sort_by(Axis.Z)[-1].edges()
        fillet(top_edges, radius=2.2)

        # Subtle 0.35 mm shadow-line bevel at bottom seam
        bot_outer_edges = lid.faces().sort_by(Axis.Z)[0].edges()
        chamfer(bot_outer_edges, length=0.35)

        # Inner locating skirt matching pebble inner profile
        with BuildSketch(Plane.XY.offset(BOX_H)):
            pebble_sketch(
                0.0,
                0.5 * (INNER_Y_MIN + INNER_Y_MAX),
                skirt_w,
                skirt_d,
                max(1.0, R_FRONT_IN - FDM_FIT),
                max(0.6, R_BACK_IN - FDM_FIT),
            )
        extrude(amount=-LID_SKIRT_H)

        with BuildSketch(Plane.XY.offset(BOX_H)):
            pebble_sketch(
                0.0,
                0.5 * (INNER_Y_MIN + INNER_Y_MAX),
                skirt_w - 2 * skirt_wall,
                skirt_d - 2 * skirt_wall,
                max(0.8, R_FRONT_IN - FDM_FIT - skirt_wall),
                0.5,
            )
        extrude(amount=-(LID_SKIRT_H + 0.5), mode=Mode.SUBTRACT)

        # Two PCB top-edge hold-down fingers + tight front retention lip (snug in Z and Y!)
        # Z=63.45 mm (0.05 mm nominal gap to PCB top at 63.40 -> zero vertical rattle!)
        # Front lip at Y=1.58..2.98 mm (0.07 mm nominal gap to PCB at +1.51 -> zero Y rattle!)
        finger_z_bot = Z_PCB_TOP + 0.05   # 63.45 mm
        finger_z_top = BOX_H + 0.60
        finger_h = finger_z_top - finger_z_bot
        lip_z_bot = Z_PCB_TOP - 1.20      # 62.20 mm (clears R4/C11 at 61.85)
        lip_h = finger_z_top - lip_z_bot
        for sx in (-13.5, 13.5):
            with Locations((sx, 0.75, finger_z_bot + 0.5 * finger_h)):
                Box(3.0, 2.2, finger_h)
            with Locations((sx, 2.28, lip_z_bot + 0.5 * lip_h)):
                Box(3.0, 1.4, lip_h)

        # Sleek pill-shaped top chimney vents
        with BuildSketch(Plane.XY.offset(BOX_H - 0.5)):
            for sx in (-7.5, 0.0, 7.5):
                with Locations((sx, Y_MID)):
                    SlotOverall(12.5, 2.6, rotation=90)
        extrude(amount=LID_CAP_H + 1.5, mode=Mode.SUBTRACT)

        # Matching 45-deg Snap-Fit Click Detents on front & back of lid skirt
        z_snap = BOX_H - 2.2
        bump_w = 10.0
        y_sk_front = INNER_Y_MAX - FDM_FIT
        y_sk_back = INNER_Y_MIN + FDM_FIT
        with BuildSketch(Plane.YZ.offset(-0.5 * bump_w)):
            with BuildLine():
                Polyline(
                    (y_sk_front - 0.2, z_snap - 0.60),
                    (y_sk_front + 0.55, z_snap - 0.08),
                    (y_sk_front + 0.55, z_snap + 0.08),
                    (y_sk_front - 0.2, z_snap + 0.60),
                    close=True,
                )
            make_face()
        extrude(amount=bump_w)

        with BuildSketch(Plane.YZ.offset(-0.5 * bump_w)):
            with BuildLine():
                Polyline(
                    (y_sk_back + 0.2, z_snap - 0.60),
                    (y_sk_back - 0.55, z_snap - 0.08),
                    (y_sk_back - 0.55, z_snap + 0.08),
                    (y_sk_back + 0.2, z_snap + 0.60),
                    close=True,
                )
            make_face()
        extrude(amount=bump_w)

    return lid.part


def build_magnet_holder() -> tuple[Part, Part]:
    """Build twin pillowy pebble horizontal magnet holder + plug for 3x (6x6 mm) cylinders."""
    gap_to_case = 2.0
    mh_x_max = OUTER_X_MIN - gap_to_case
    mh_x_min = mh_x_max - MH_W
    mh_x_mid = 0.5 * (mh_x_min + mh_x_max)
    mh_z_bot = HALL_Z - 0.5 * MH_H

    # Outer shell envelope (reused to trim plug flush with the R=6.5 mm curved corner!)
    with BuildPart() as outer_env:
        with BuildSketch(Plane.XY.offset(mh_z_bot)):
            pebble_sketch(mh_x_mid, Y_MID, MH_W, MH_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=MH_H)
        fillet(outer_env.faces().sort_by(Axis.Z)[-1].edges(), radius=2.0)
        fillet(outer_env.faces().sort_by(Axis.Z)[0].edges(), radius=2.0)

    with BuildPart() as holder:
        add(outer_env.part)

        # Horizontal bore along X from outer -X end up to 1.2 mm from +X Hall face
        bore_len = MH_W - MH_WALL_HALL + 1.0
        bore_x_center = mh_x_min - 0.5 + 0.5 * bore_len
        with Locations(Location((bore_x_center, MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * MAG_BORE_D, height=bore_len, mode=Mode.SUBTRACT)

        # Matching front (+Y) stadium alignment groove (clear of R=6.5 mm front corner)
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.1)):
            with Locations((mh_x_max - 7.5, HALL_Z)):
                SlotOverall(4.2, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        # Matching side (+X) stadium alignment groove
        with BuildSketch(Plane.YZ.offset(mh_x_max + 0.1)):
            with Locations((MAG_Y_CENTER - 2.0, HALL_Z)):
                SlotOverall(4.4, 1.0)
        extrude(amount=-0.65, mode=Mode.SUBTRACT)

    # Flush press-fit plug trimmed to match the exact R=6.5 mm outer pebble curvature!
    with BuildPart() as plug:
        with Locations(Location((mh_x_min + 0.5 * (MAG_PLUG_L + 1.5), MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * (MAG_BORE_D - 0.25), height=MAG_PLUG_L + 1.5)
        add(outer_env.part, mode=Mode.INTERSECT)

    return holder.part, plug.part


def build_pcb_pull_tab() -> Part:
    """Build slim 1-piece centered pull-tab gliding in the 6.7 mm channel between the two AA cells.

    Width 6.0 mm (0.35 mm/side clearance inside the center valley of the dual-AA cradle),
    hooks 7.5 mm under BT1 bottom (Z = 2.15..3.05), steps forward at Z=67.7 to clear the lid's
    back skirt, and rises to a finger-grip tab at Z = 74.3 mm (tucked cleanly inside the lid).
    Prints flat on its side (X-face on Z=0) with ZERO supports!
    """
    tab_w = 6.0
    tab_t = 0.90
    y_back = INNER_Y_MIN + 0.10       # -16.40 mm
    y_upper = INNER_Y_MIN + FDM_FIT + 1.40 + 0.40  # -14.55 mm (clears lid back skirt by 0.40 mm!)
    z_bot = WALL_BOT + 0.45           # 2.45 mm (hook top at 3.35 mm, 0.20 mm under BT1 at 3.55 mm)
    z_step = Z_LID_SKIRT_BOT - 3.20   # 67.70 mm (45-deg step finishes cleanly below skirt at 70.90)
    z_top = BOX_H - 0.60              # 74.30 mm (0.6 mm clear under lid cap!)
    hook_y_front = -9.0               # Hooks ~7.5 mm under back of BT1 (clear of SHT4x vents)
    hook_h = 0.90                     # Z = 2.15..3.05 mm (0.15 mm clear under BT1 at 3.20)

    with BuildPart() as pull:
        # Continuous 2D profile in YZ plane extruded by tab_w -> single clean solid, prints flat on side!
        with BuildSketch(Plane.YZ.offset(-0.5 * tab_w)):
            with BuildLine():
                Polyline(
                    (y_back, z_bot),
                    (hook_y_front, z_bot),
                    (hook_y_front, z_bot + hook_h),
                    (y_back + tab_t, z_bot + hook_h),
                    (y_back + tab_t, z_step),
                    (y_upper + tab_t, z_step + (y_upper - y_back)),  # 45-deg smooth step forward
                    (y_upper + tab_t, z_top - 1.2),
                    (y_upper + tab_t + 1.8, z_top - 1.2),            # Forward finger-grip lip
                    (y_upper + tab_t + 1.8, z_top),
                    (y_upper, z_top),
                    (y_upper, z_step + (y_upper - y_back) + tab_t),
                    (y_back, z_step + tab_t),
                    close=True,
                )
            make_face()
        extrude(amount=tab_w)

    return pull.part


window_body = build_window_body()
window_body.label = "window_body"

window_lid = build_window_lid()
window_lid.label = "window_lid"

magnet_holder, magnet_plug = build_magnet_holder()
magnet_holder.label = "magnet_holder"
magnet_plug.label = "magnet_plug"

pcb_pull_tab = build_pcb_pull_tab()
pcb_pull_tab.label = "pcb_pull_tab"

assert len(window_body.solids()) == 1 and window_body.is_valid, "window_body invalid"
assert len(window_lid.solids()) == 1 and window_lid.is_valid, "window_lid invalid"
assert len(magnet_holder.solids()) == 1 and magnet_holder.is_valid, "magnet_holder invalid"
assert len(magnet_plug.solids()) == 1 and magnet_plug.is_valid, "magnet_plug invalid"
assert len(pcb_pull_tab.solids()) == 1 and pcb_pull_tab.is_valid, "pcb_pull_tab invalid"

# Export print-ready STLs oriented flat on Z=0 (zero supports)
stl_dir = Path("/workspace/esp32-c6-low-power-node/cad/stl_v2")
stl_dir.mkdir(parents=True, exist_ok=True)

export_stl(window_body, str(stl_dir / "window_body.stl"))

lid_print = window_lid.rotate(Axis.X, 180)
lid_bb = lid_print.bounding_box()
lid_print = lid_print.translate((0, -lid_bb.center().Y, -lid_bb.min.Z))
export_stl(lid_print, str(stl_dir / "window_lid_print.stl"))

mh_print = magnet_holder.rotate(Axis.Y, 90)
mh_bb = mh_print.bounding_box()
mh_print = mh_print.translate((-mh_bb.center().X, -mh_bb.center().Y, -mh_bb.min.Z))
export_stl(mh_print, str(stl_dir / "magnet_holder_print.stl"))

pl_print = magnet_plug.rotate(Axis.Y, 90)
pl_bb = pl_print.bounding_box()
pl_print = pl_print.translate((-pl_bb.center().X, -pl_bb.center().Y, -pl_bb.min.Z))
export_stl(pl_print, str(stl_dir / "magnet_plug_print.stl"))

# Orient pull-tab flat on its side (X-face on Z=0) so the L-profile prints flat with ZERO supports!
pt_print = pcb_pull_tab.rotate(Axis.Y, 90)
pt_bb = pt_print.bounding_box()
pt_print = pt_print.translate((-pt_bb.center().X, -pt_bb.center().Y, -pt_bb.min.Z))
export_stl(pt_print, str(stl_dir / "pcb_pull_tab_print.stl"))

result = Compound(children=[window_body, window_lid, magnet_holder, magnet_plug, pcb_pull_tab])
