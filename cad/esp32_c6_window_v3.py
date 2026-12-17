"""Parametric 3D-printable PEBBLE Window-Frame Enclosure (v3 - Separate Flanged Button Edition)
+ Matching Horizontal Magnet Holder + Pull-Tab for ESP32-C6 Low-Power Sensor Node.

v3 upgrade over v2:
  - Removes the cut-out flexure tongue and breakaway bridge completely (100% clean front face!)
  - Adds a commercial-style Ø4.8 mm beveled circular opening + separate flanged round button cap
    (`btn_cap_print.stl`, prints flat on its back in 45s with zero supports — can even be printed
    in a contrasting accent color!).
  - Retains all v2 mechanical refinements: tight Y/Z PCB clamping, dual-AA sculpted back cradle,
    centered pull-tab channel, snug click lid (FDM_FIT=0.15 mm), and R=5.5 mm pebble styling.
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
# Pebble v3 Enclosure parameters (mm)
# ---------------------------------------------------------------------------
WALL_LEFT = 1.6      # +X wall (viewer's left)
WALL_HALL = 1.2      # -X wall (viewer's right, thin for Hall sensor U3)
WALL_FRONT = 1.6     # Front wall (+Y, toward room)
WALL_BACK = 1.4      # Flat back wall (-Y, taped directly to window frame)
WALL_BOT = 2.0       # Bottom floor (thick enough for smooth R=1.6 mm bottom fillet)

R_FRONT_OUT = 5.5    # Pillowy rounded front vertical corners
R_BACK_OUT = 2.5     # Clean back corners (keeps wide flat tape surface & clears BT1)
R_FRONT_IN = 3.5     # Generous inner front corner (>=0.76 mm clearance around Hall sensor U3!)
R_BACK_IN = 1.2      # Matching inner back corners

CLEAR_X = 0.60       # Smooth slide-in side clearance around PCB per side
CLEAR_BACK = 1.31    # Inner back wall at -16.50 mm (1.28 mm AA cradle + 0.9 mm pull-tab)
CLEAR_FRONT = 0.80   # Clearance in front of U6/BT1 (+4.82 -> +5.62)
CLEAR_BOT = 1.20     # Nominal bottom clearance
CLEAR_TOP = 1.45     # Clearance above antenna tip to lid underside
FDM_FIT = 0.15       # Tighter snug lid skirt clearance per side

# Derived inner & outer box coordinates
INNER_X_MIN = -0.5 * PCB_W - CLEAR_X              # -17.425 mm
INNER_X_MAX = +0.5 * PCB_W + CLEAR_X              # +17.425 mm
INNER_W = INNER_X_MAX - INNER_X_MIN               # 34.85 mm
OUTER_X_MIN = INNER_X_MIN - WALL_HALL             # -18.625 mm
OUTER_X_MAX = INNER_X_MAX + WALL_LEFT             # +19.025 mm
OUTER_W = OUTER_X_MAX - OUTER_X_MIN               # 37.65 mm
X_MID = 0.5 * (OUTER_X_MIN + OUTER_X_MAX)         # +0.20 mm

INNER_Y_MIN = BT1_BACK_Y - CLEAR_BACK             # -16.50 mm
INNER_Y_MAX = MAX_FRONT_Y + CLEAR_FRONT           # +5.62 mm
OUTER_Y_MIN = INNER_Y_MIN - WALL_BACK             # -17.90 mm
OUTER_Y_MAX = INNER_Y_MAX + WALL_FRONT            # +7.22 mm
OUTER_D = OUTER_Y_MAX - OUTER_Y_MIN               # 25.12 mm
Y_MID = 0.5 * (OUTER_Y_MIN + OUTER_Y_MAX)         # -5.34 mm

Z_PCB_OFFSET = WALL_BOT + CLEAR_BOT + 30.10       # 33.30 mm
Z_PCB_BOT = WALL_BOT + CLEAR_BOT                  # 3.20 mm
Z_PCB_TOP = Z_PCB_OFFSET + 30.10                  # 63.40 mm
Z_ANT_TOP = Z_PCB_OFFSET + 36.15                  # 69.45 mm
Z_LID_SKIRT_BOT = Z_ANT_TOP + CLEAR_TOP           # 70.90 mm
LID_SKIRT_H = 4.0
BOX_H = Z_LID_SKIRT_BOT + LID_SKIRT_H             # 74.90 mm
LID_CAP_H = 3.0                                   # Pillowy R=2.2 mm top fillet

# Exact sensor / UI coordinates in Case frame
VEML_X, VEML_Z = 9.76, Z_PCB_OFFSET - 20.50       # (+9.76, 12.80)
LED_X, LED_Z = 0.22, Z_PCB_OFFSET - 3.60          # (+0.22, 29.70)
BTN_X, BTN_Z = -0.02, Z_PCB_OFFSET - (-3.02)      # (-0.02, 36.32)
HALL_Z = Z_PCB_OFFSET - 10.26                     # 23.04 (on -X thin wall)

# Separate button cap parameters
BTN_HOLE_D = 4.80                                 # Clean circular front opening
BTN_STEM_D = 4.40                                 # 0.20 mm radial clearance for silky travel
BTN_FLANGE_D = 7.00                               # 1.10 mm radial retention overlap inside wall
BTN_PROTRUSION = 1.20                             # 1.20 mm proud of front face for easy fingertip press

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
MH_D = OUTER_D                                    # 25.12 mm (exact same depth Y as box!)
MH_H = 12.0                                       # Compact 12.0 mm height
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
    """Build sleek pebble v3 window enclosure body with clean circular BTN opening (zero supports)."""
    with BuildPart() as body:
        with BuildSketch(Plane.XY):
            pebble_sketch(X_MID, Y_MID, OUTER_W, OUTER_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=BOX_H)

        bot_edges = body.faces().sort_by(Axis.Z)[0].edges()
        fillet(bot_edges, radius=1.6)

        top_edges = body.faces().sort_by(Axis.Z)[-1].edges()
        chamfer(top_edges, length=0.35)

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
        pad_h = 1.50
        for sx in (-12.5, 12.5):
            with Locations((sx, -8.0, WALL_BOT + 0.5 * pad_h)):
                Box(5.5, 13.0, pad_h)

        # Sculpted Dual-AA Battery Negative Cradle + Center Pull-Tab Channel
        # Front face at Y=-15.10 mm (+0.09 mm gentle preload against BT1 rigid side walls at -15.19)
        # while the two AA cylinder negatives carve deep to -16.35 mm so protruding AA cells never bind!
        cradle_h = (Z_LID_SKIRT_BOT - 1.5) - WALL_BOT
        cradle_y_front = -15.10
        cradle_t = cradle_y_front - INNER_Y_MIN
        with Locations((0.0, INNER_Y_MIN + 0.5 * cradle_t, WALL_BOT + 0.5 * cradle_h)):
            Box(INNER_W - 2.4, cradle_t, cradle_h)

        for sx in (-7.25, 7.25):
            with Locations((sx, -8.60, WALL_BOT + 0.5 * cradle_h)):
                Cylinder(radius=7.75, height=cradle_h + 1.0, mode=Mode.SUBTRACT)

        with Locations((0.0, INNER_Y_MIN + 0.5 * cradle_t + 0.1, WALL_BOT + 0.5 * cradle_h)):
            Box(6.7, cradle_t + 0.4, cradle_h + 1.0, mode=Mode.SUBTRACT)

        # Tight front-bottom PCB retention lips with 45-deg lead-in funnel
        for sx in (-14.8, 14.8):
            with BuildSketch(Plane.YZ.offset(sx - 1.2)):
                with BuildLine():
                    Polyline(
                        (1.58, WALL_BOT),
                        (3.20, WALL_BOT),
                        (3.20, WALL_BOT + 3.4),
                        (2.40, WALL_BOT + 3.4),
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

        # Front-bottom sleek pill louvers shifted left (-X) to leave clean margin around rectangular VEML7700 window
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.5)):
            for sz in (4.6, 7.0):
                with Locations((-3.5, sz)):
                    SlotOverall(12.5, 1.5)
        extrude(amount=WALL_FRONT + 1.5, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.YZ.offset(OUTER_X_MIN - 0.5)):
            for sz in (5.0, 7.8):
                with Locations((-1.5, sz)):
                    SlotOverall(9.0, 1.5)
        extrude(amount=OUTER_W + 1.0, mode=Mode.SUBTRACT)

        # --- VEML7700 (U2) Wide Beveled Rounded-Rectangular Window (8.0x11.0 mm inner -> 10.8x13.8 mm outer) ---
        # Matches the rectangular VEML7700 package (3.0x6.8 mm) and maximizes vertical + horizontal FOV!
        with BuildSketch(Plane.XZ.offset(-(INNER_Y_MAX - 0.4)), mode=Mode.PRIVATE) as veml_in:
            with Locations((VEML_X, VEML_Z)):
                RectangleRounded(8.0, 11.0, 1.6)
        with BuildSketch(Plane.XZ.offset(-(OUTER_Y_MAX + 0.4)), mode=Mode.PRIVATE) as veml_out:
            with Locations((VEML_X, VEML_Z)):
                RectangleRounded(11.6, 14.6, 2.2)
        loft([veml_in.sketch, veml_out.sketch], mode=Mode.SUBTRACT)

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

        # --- SW3 (BTN) Clean Commercial-Style Circular Opening (D=4.8 mm + 0.4 mm outer bevel) ---
        with Locations(Location((BTN_X, OUTER_Y_MAX, BTN_Z), (90, 0, 0))):
            Cylinder(
                radius=0.5 * BTN_HOLE_D,
                height=WALL_FRONT + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )
            Cone(
                bottom_radius=0.5 * BTN_HOLE_D + 0.40,
                top_radius=0.5 * BTN_HOLE_D,
                height=0.40,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # --- Internal Captive-Button Retaining Pocket (C-channel open at top, 45-deg self-supporting!) ---
        # Placed in the 100% component-free vertical corridor X=+4.2..+6.8 mm (clears Q1, U2, SW2, BT1 pins!).
        p_x_in = 4.2                       # Inner opening for spring arm
        p_x_out = 6.8                      # Outer right wall of pocket (clears U2 at +8.26 & BT1 pin at +7.5)
        p_y_back = 2.85                    # Back retaining wall (clears PCB +1.51 & all passives < 2.3 mm)
        p_y_slot = 3.55                    # 0.10 mm clearance behind btn_cap foot (Y=3.65)
        p_z_bot = 33.4                     # Bottom stop
        p_z_top = 39.2                     # Open top for slide-in assembly

        # Back retaining bridge + bottom stop with 45-deg self-supporting underside ramp
        ramp_h = INNER_Y_MAX - p_y_back
        with BuildSketch(Plane.YZ.offset(p_x_in)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MAX + 0.2, p_z_bot - ramp_h),
                    (p_y_back, p_z_bot),
                    (p_y_back, p_z_top),
                    (p_y_slot, p_z_top),
                    (p_y_slot, p_z_bot + 1.0),
                    (INNER_Y_MAX + 0.2, p_z_bot + 1.0),
                    close=True,
                )
            make_face()
        extrude(amount=p_x_out - p_x_in)

        # Outer side-stop wall closing the pocket on the +X side (X = +6.05 .. +6.80)
        with BuildSketch(Plane.YZ.offset(p_x_out - 0.75)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MAX + 0.2, p_z_bot - ramp_h),
                    (p_y_back, p_z_bot),
                    (p_y_back, p_z_top),
                    (INNER_Y_MAX + 0.2, p_z_top),
                    close=True,
                )
            make_face()
        extrude(amount=0.75)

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

        # --- Snap-fit V-grooves on inner front (+Y) & back (-Y) walls ---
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


def build_btn_cap() -> Part:
    """Build captive commercial-style flanged round button cap with living-hinge spring arm.

    - Flat-backed retaining flange (D=7.0 mm, Y=3.65..5.52 mm) + round front stem (D=4.4 mm)
    - Flexible 0.70 mm spring arm extending along -X (X=-7.8..-2.5, Y=3.65..4.35 mm)
      to a thicker anchor foot (X=-9.5..-7.5, Y=3.65..4.75 mm, Z=34.5..38.8 mm) that slides
      straight down into window_body's internal C-channel pocket -> 100% CAPTIVE even without PCB!
    - Entire back surface lies flat on Y=3.65 mm -> prints flat on Z=0 in ~50s with ZERO supports!
    """
    y_back = 3.65                          # Common flat back plane (sits flat on print bed!)
    y_flange_front = INNER_Y_MAX - 0.10    # 5.52 mm (0.10 mm gap behind inner front wall)
    y_tip = OUTER_Y_MAX + BTN_PROTRUSION   # 7.77 mm (0.55 mm proud of front face)

    flange_h = y_flange_front - y_back     # 1.87 mm
    stem_h = y_tip - y_flange_front        # 2.25 mm

    with BuildPart() as cap:
        # Flat-backed internal retaining flange
        with Locations(Location((BTN_X, y_back, BTN_Z), (-90, 0, 0))):
            Cylinder(
                radius=0.5 * BTN_FLANGE_D,
                height=flange_h,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # Round button stem protruding through the D=4.8 mm front opening
        with Locations(Location((BTN_X, y_flange_front, BTN_Z), (-90, 0, 0))):
            Cylinder(
                radius=0.5 * BTN_STEM_D,
                height=stem_h,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # Smooth bevel around the exposed front button tip
        front_edge = cap.faces().sort_by(Axis.Y)[-1].edges()
        chamfer(front_edge, length=0.45)

        # Flexible living-hinge spring arm (0.65 mm thick, back flush on Y=3.65 mm) along +X
        with Locations((3.7, y_back + 0.325, BTN_Z)):
            Box(3.4, 0.65, 3.2)

        # Captive anchor foot (slides down into window_body's internal C-channel pocket at X=+4.2..+6.0)
        with Locations((5.15, y_back + 0.55, 36.65)):
            Box(1.5, 1.10, 4.3)

    return cap.part


def build_window_lid() -> Part:
    """Build pillowy rounded top lid (R=2.2 mm top fillet) with snug click detents & tight PCB clamp."""
    skirt_w = INNER_W - 2 * FDM_FIT
    skirt_d = (INNER_Y_MAX - INNER_Y_MIN) - 2 * FDM_FIT
    skirt_wall = 1.4

    with BuildPart() as lid:
        with BuildSketch(Plane.XY.offset(BOX_H)):
            pebble_sketch(X_MID, Y_MID, OUTER_W, OUTER_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=LID_CAP_H)

        top_edges = lid.faces().sort_by(Axis.Z)[-1].edges()
        fillet(top_edges, radius=2.2)

        bot_outer_edges = lid.faces().sort_by(Axis.Z)[0].edges()
        chamfer(bot_outer_edges, length=0.35)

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

        # Two PCB top-edge hold-down fingers (gentle -0.05 mm preload -> zero Z rattle!)
        # + tight front lip (Y=+1.55) + rear BT1 wedge stop (Y=-15.10) to clamp PCB+BT1 rock-solid!
        finger_z_bot = Z_PCB_TOP - 0.05   # 63.35 mm (gentle 0.05 mm preload against PCB top at 63.40)
        finger_z_top = BOX_H + 0.60
        finger_h = finger_z_top - finger_z_bot
        lip_z_bot = Z_PCB_TOP - 1.20      # 62.20 mm (clears R4/C11 at 61.85)
        lip_h = finger_z_top - lip_z_bot
        for sx in (-13.5, 13.5):
            with Locations((sx, 0.75, finger_z_bot + 0.5 * finger_h)):
                Box(3.0, 2.2, finger_h)
            with Locations((sx, 2.25, lip_z_bot + 0.5 * lip_h)):
                Box(3.0, 1.4, lip_h)

        with BuildSketch(Plane.XY.offset(BOX_H - 0.5)):
            for sx in (-7.5, 0.0, 7.5):
                with Locations((sx, Y_MID)):
                    SlotOverall(12.5, 2.6, rotation=90)
        extrude(amount=LID_CAP_H + 1.5, mode=Mode.SUBTRACT)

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

    with BuildPart() as outer_env:
        with BuildSketch(Plane.XY.offset(mh_z_bot)):
            pebble_sketch(mh_x_mid, Y_MID, MH_W, MH_D, R_FRONT_OUT, R_BACK_OUT)
        extrude(amount=MH_H)
        fillet(outer_env.faces().sort_by(Axis.Z)[-1].edges(), radius=2.0)
        fillet(outer_env.faces().sort_by(Axis.Z)[0].edges(), radius=2.0)

    with BuildPart() as holder:
        add(outer_env.part)

        bore_len = MH_W - MH_WALL_HALL + 1.0
        bore_x_center = mh_x_min - 0.5 + 0.5 * bore_len
        with Locations(Location((bore_x_center, MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * MAG_BORE_D, height=bore_len, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.1)):
            with Locations((mh_x_max - 7.5, HALL_Z)):
                SlotOverall(4.2, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        with BuildSketch(Plane.YZ.offset(mh_x_max + 0.1)):
            with Locations((MAG_Y_CENTER - 2.0, HALL_Z)):
                SlotOverall(4.4, 1.0)
        extrude(amount=-0.65, mode=Mode.SUBTRACT)

    with BuildPart() as plug:
        with Locations(Location((mh_x_min + 0.5 * (MAG_PLUG_L + 1.5), MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * (MAG_BORE_D - 0.25), height=MAG_PLUG_L + 1.5)
        add(outer_env.part, mode=Mode.INTERSECT)

    return holder.part, plug.part


def build_pcb_pull_tab() -> Part:
    """Build slim 1-piece centered pull-tab with direct backing pad behind SW3 (X=0).

    Spine thickened to 1.30 mm (Y = -16.40 .. -15.10 mm) so it directly backs up BT1 right behind
    the button SW3 (X=0) -> pressing the button produces ZERO backward shift of the PCB!
    """
    tab_w = 6.0
    tab_t = 1.30                          # Directly backs up BT1 (-15.19) right behind SW3!
    y_back = INNER_Y_MIN + 0.10           # -16.40 mm -> front at -15.10 mm
    y_upper = INNER_Y_MIN + FDM_FIT + 1.40 + 0.40
    z_bot = WALL_BOT + 0.45
    z_step = Z_LID_SKIRT_BOT - 3.20
    z_top = BOX_H - 0.60
    hook_y_front = -9.0
    hook_h = 0.90

    with BuildPart() as pull:
        with BuildSketch(Plane.YZ.offset(-0.5 * tab_w)):
            with BuildLine():
                Polyline(
                    (y_back, z_bot),
                    (hook_y_front, z_bot),
                    (hook_y_front, z_bot + hook_h),
                    (y_back + tab_t, z_bot + hook_h),
                    (y_back + tab_t, z_step),
                    (y_upper + tab_t, z_step + (y_upper - y_back)),
                    (y_upper + tab_t, z_top - 1.2),
                    (y_upper + tab_t + 1.8, z_top - 1.2),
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

btn_cap = build_btn_cap()
btn_cap.label = "btn_cap"

magnet_holder, magnet_plug = build_magnet_holder()
magnet_holder.label = "magnet_holder"
magnet_plug.label = "magnet_plug"

pcb_pull_tab = build_pcb_pull_tab()
pcb_pull_tab.label = "pcb_pull_tab"

for p in (window_body, window_lid, btn_cap, magnet_holder, magnet_plug, pcb_pull_tab):
    assert len(p.solids()) == 1 and p.is_valid, f"{p.label} invalid"

# Export print-ready STLs oriented flat on Z=0 (zero supports)
stl_dir = Path("/workspace/esp32-c6-low-power-node/cad/stl_v3")
stl_dir.mkdir(parents=True, exist_ok=True)

export_stl(window_body, str(stl_dir / "window_body.stl"))

lid_print = window_lid.rotate(Axis.X, 180)
lid_bb = lid_print.bounding_box()
lid_print = lid_print.translate((0, -lid_bb.center().Y, -lid_bb.min.Z))
export_stl(lid_print, str(stl_dir / "window_lid_print.stl"))

# Orient btn_cap flat on its D=7.0 mm back flange (Y=+3.65 -> Z=0, stem pointing UP -> zero supports!)
cap_print = btn_cap.rotate(Axis.X, 90)
cap_bb = cap_print.bounding_box()
cap_print = cap_print.translate((-cap_bb.center().X, -cap_bb.center().Y, -cap_bb.min.Z))
export_stl(cap_print, str(stl_dir / "btn_cap_print.stl"))

mh_print = magnet_holder.rotate(Axis.Y, 90)
mh_bb = mh_print.bounding_box()
mh_print = mh_print.translate((-mh_bb.center().X, -mh_bb.center().Y, -mh_bb.min.Z))
export_stl(mh_print, str(stl_dir / "magnet_holder_print.stl"))

pl_print = magnet_plug.rotate(Axis.Y, 90)
pl_bb = pl_print.bounding_box()
pl_print = pl_print.translate((-pl_bb.center().X, -pl_bb.center().Y, -pl_bb.min.Z))
export_stl(pl_print, str(stl_dir / "magnet_plug_print.stl"))

pt_print = pcb_pull_tab.rotate(Axis.Y, 90)
pt_bb = pt_print.bounding_box()
pt_print = pt_print.translate((-pt_bb.center().X, -pt_bb.center().Y, -pt_bb.min.Z))
export_stl(pt_print, str(stl_dir / "pcb_pull_tab_print.stl"))

result = Compound(children=[window_body, window_lid, btn_cap, magnet_holder, magnet_plug, pcb_pull_tab])
