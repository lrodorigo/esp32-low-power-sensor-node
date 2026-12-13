"""Parametric 3D-printable wall-mount enclosure for ESP32-C6 Low-Power Sensor Node.

Coordinate convention (upright wall-mounted & FDM print orientation):
  - X: Width  (PCB -Y -> Case +X; right-handed: facing +Y front, viewer's right is -X where Hall U3 sits)
  - Y: Depth  (PCB +Z -> Case +Y; Front face is +Y, Battery holder BT1 is -Y)
  - Z: Height (PCB -X -> Case +Z; SHT4x at bottom, ESP32-C6 antenna at top)
"""

from build123d import *

# ---------------------------------------------------------------------------
# Measured PCB + BT1 envelope (from esp32-ulp-temp.step, without J1/J2/J3)
# ---------------------------------------------------------------------------
PCB_W = 33.65        # Original Y: -16.825 .. +16.825
PCB_H = 60.20        # Original X: -30.10 .. +30.10
PCB_THICK = 1.51     # Original Z: 0.0 .. +1.51
ANTENNA_OVERHANG = 6.05  # U6 extends to original X = -36.15
BT1_BACK_Y = -15.19  # Battery holder back face
MAX_FRONT_Y = 4.82   # Tallest populated front feature (BT1 tabs / U6 shield)

# ---------------------------------------------------------------------------
# Enclosure parameters (mm) - tuned for 0.4 mm FDM nozzle (PETG / ASA)
# ---------------------------------------------------------------------------
WALL_SIDE = 1.6      # Side walls (thin on +X for Hall sensor U3)
WALL_FRONT = 1.8     # Front wall
WALL_BACK = 1.8      # Back wall
WALL_BOT = 2.0       # Bottom floor
FILLET_OUTER = 2.2   # Outer vertical edge fillet

CLEAR_XY = 0.45      # Side clearance around PCB per side
CLEAR_BACK = 1.41    # Clearance behind BT1 (-15.19 -> -16.60)
CLEAR_FRONT = 1.00   # Clearance in front of U6/BT1 (+4.82 -> +5.82)
CLEAR_BOT = 1.20     # Clearance under PCB bottom edge (airflow under SHT4x)
CLEAR_TOP = 1.55     # Clearance above antenna tip to lid underside
FDM_FIT = 0.25       # Sliding / lid clearance per side

# Derived inner & outer box coordinates
INNER_W = PCB_W + 2 * CLEAR_XY                    # 34.55 mm
OUTER_W = INNER_W + 2 * WALL_SIDE                 # 37.75 mm
INNER_Y_MIN = BT1_BACK_Y - CLEAR_BACK             # -16.60 mm
INNER_Y_MAX = MAX_FRONT_Y + CLEAR_FRONT           # +5.82 mm
OUTER_Y_MIN = INNER_Y_MIN - WALL_BACK             # -18.40 mm
OUTER_Y_MAX = INNER_Y_MAX + WALL_FRONT            # +7.62 mm
OUTER_D = OUTER_Y_MAX - OUTER_Y_MIN               # 26.02 mm
Y_MID = 0.5 * (OUTER_Y_MIN + OUTER_Y_MAX)         # -5.39 mm

Z_PCB_OFFSET = WALL_BOT + CLEAR_BOT + 30.10       # 33.30 mm (Z_case = Z_PCB_OFFSET - X_pcb)
Z_PCB_BOT = WALL_BOT + CLEAR_BOT                  # 3.20 mm
Z_PCB_TOP = Z_PCB_OFFSET + 30.10                  # 63.40 mm
Z_ANT_TOP = Z_PCB_OFFSET + 36.15                  # 69.45 mm
Z_LID_SKIRT_BOT = Z_ANT_TOP + CLEAR_TOP           # 71.00 mm
LID_SKIRT_H = 4.0
BOX_H = Z_LID_SKIRT_BOT + LID_SKIRT_H             # 75.00 mm
LID_CAP_H = 2.2

# Exact sensor / UI coordinates in Case frame (X_case = -Y_pcb, Y_case = +Z_pcb, Z_case = Z_PCB_OFFSET - X_pcb)
VEML_X, VEML_Z = 9.76, Z_PCB_OFFSET - 20.50       # (+9.76, 12.80)
LED_X, LED_Z = 0.22, Z_PCB_OFFSET - 3.60          # (+0.22, 29.70)
BTN_X, BTN_Z = -0.02, Z_PCB_OFFSET - (-3.02)      # (-0.02, 36.32)
HALL_Z = Z_PCB_OFFSET - 10.26                     # 23.04 (on -X wall, viewer's right when facing front)

# Dovetail wall-mount parameters
DT_H = 28.0
DT_Z_BOT = 24.0
DT_Z_TOP = DT_Z_BOT + DT_H                        # 52.0
DT_W_BASE = 14.0                                  # Narrower width at box wall
DT_DEPTH = 2.4                                    # Protrusion from box back
DT_W_TIP = DT_W_BASE + 2.0 * DT_DEPTH             # 18.8 mm (45-deg dovetail)

WALL_PLATE_W = 34.0
WALL_PLATE_H = 40.0
WALL_PLATE_BASE = 1.6
WALL_PLATE_TOTAL = WALL_PLATE_BASE + DT_DEPTH + 0.4  # 4.4 mm total thickness
WALL_PLATE_Z_BOT = DT_Z_BOT - 5.0                 # 19.0 mm


def build_case_body() -> Part:
    """Build main upright enclosure body (prints flat on Z=0, zero supports)."""
    with BuildPart() as body:
        # Outer shell
        with BuildSketch(Plane.XY):
            with Locations((0, Y_MID)):
                RectangleRounded(OUTER_W, OUTER_D, FILLET_OUTER)
        extrude(amount=BOX_H)

        # Hollow inner cavity
        with BuildSketch(Plane.XY.offset(WALL_BOT)):
            with Locations((0, Y_MID)):
                RectangleRounded(INNER_W, INNER_Y_MAX - INNER_Y_MIN, max(0.8, FILLET_OUTER - WALL_SIDE))
        extrude(amount=BOX_H - WALL_BOT + 1.0, mode=Mode.SUBTRACT)

        # Bottom support pads under BT1 left/right corners (keep center open for SHT4x airflow)
        for sx in (-12.5, 12.5):
            with Locations((sx, -8.0, WALL_BOT + 0.5 * CLEAR_BOT)):
                Box(5.5, 13.0, CLEAR_BOT)

        # Front-bottom PCB retention lips at far left/right corners (X=+/-14.8, Y=1.75..3.25, Z=2.0..5.2)
        # Prevents PCB from tipping forward (+Y) while staying clear of SHT4x, VEML7700, and Q1
        for sx in (-14.8, 14.8):
            with Locations((sx, 2.50, WALL_BOT + 1.6)):
                Box(2.4, 1.5, 3.2)

        # Gentle rear alignment ribs behind BT1 (0.2 mm nominal gap to BT1 back at -15.19)
        for sx in (-10.0, 10.0):
            with Locations((sx, INNER_Y_MIN + 0.6, 0.5 * (Z_PCB_BOT + Z_PCB_TOP))):
                Box(2.4, 1.2, Z_PCB_TOP - Z_PCB_BOT - 4.0)

        # --- SHT4x Ventilation Slots (Bottom + Front-Bottom + Lower Sides) ---
        # Bottom floor slots (centered under SHT4x thermal island)
        for sx in (-6.0, -2.0, 2.0, 6.0):
            with Locations((sx, -2.0, 0.5 * WALL_BOT)):
                Box(2.0, 12.0, WALL_BOT + 1.0, mode=Mode.SUBTRACT)

        # Front-bottom horizontal slots (below VEML7700 at Z=12.80)
        for sz in (4.5, 7.2):
            with Locations((-2.0, OUTER_Y_MAX - 0.5 * WALL_FRONT, sz)):
                Box(18.0, WALL_FRONT + 2.0, 1.5, mode=Mode.SUBTRACT)

        # Lower side slots near SHT4x (both -X and +X, well below Hall sensor at Z=23.04)
        for side_x in (-0.5 * OUTER_W, 0.5 * OUTER_W):
            for sz in (5.0, 8.0):
                with Locations((side_x, 0.5, sz)):
                    Box(WALL_SIDE + 2.0, 9.0, 1.5, mode=Mode.SUBTRACT)

        # --- VEML7700 (U2) Optical Aperture with 45-deg outward chamfer ---
        # Straight through-bore (D=4.8 mm)
        with Locations(Location((VEML_X, OUTER_Y_MAX, VEML_Z), (90, 0, 0))):
            Cylinder(radius=2.4, height=WALL_FRONT + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
        # Outward 45-deg countersink cone to prevent wall tunneling
        with Locations(Location((VEML_X, OUTER_Y_MAX, VEML_Z), (90, 0, 0))):
            Cone(
                bottom_radius=2.4 + 1.4,
                top_radius=2.4,
                height=1.4,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # --- LED1 Light-Pipe Hole (D=1.9 mm, fits 1.75 mm clear filament) ---
        with Locations(Location((LED_X, OUTER_Y_MAX, LED_Z), (90, 0, 0))):
            Cylinder(radius=0.95, height=WALL_FRONT + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # --- SW3 (BTN) Compliant Flexure Cantilever Button ---
        # Horizontal cantilever anchored at X=-10.5, free tip at X=+4.0, centered at Z=36.32
        btn_h = 6.4
        btn_gap = 0.55
        btn_x_anchor = -10.5
        btn_x_tip = 4.0
        btn_len = btn_x_tip - btn_x_anchor  # 14.5 mm
        btn_xc = 0.5 * (btn_x_anchor + btn_x_tip)

        # U-shaped kerf slots around the cantilever tongue
        # Top horizontal slot
        with Locations((btn_xc + 0.5 * btn_gap, OUTER_Y_MAX - 0.5 * WALL_FRONT, BTN_Z + 0.5 * btn_h + 0.5 * btn_gap)):
            Box(btn_len + btn_gap, WALL_FRONT + 2.0, btn_gap, mode=Mode.SUBTRACT)
        # Bottom horizontal slot
        with Locations((btn_xc + 0.5 * btn_gap, OUTER_Y_MAX - 0.5 * WALL_FRONT, BTN_Z - 0.5 * btn_h - 0.5 * btn_gap)):
            Box(btn_len + btn_gap, WALL_FRONT + 2.0, btn_gap, mode=Mode.SUBTRACT)
        # Right vertical slot at free tip
        with Locations((btn_x_tip + 0.5 * btn_gap, OUTER_Y_MAX - 0.5 * WALL_FRONT, BTN_Z)):
            Box(btn_gap, WALL_FRONT + 2.0, btn_h + 2.0 * btn_gap, mode=Mode.SUBTRACT)

        # Thin the cantilever root slightly (from 1.8 mm to 1.25 mm) for crisp ~1 N actuation
        with Locations((btn_xc, INNER_Y_MAX + 0.275, BTN_Z)):
            Box(btn_len, 0.55, btn_h, mode=Mode.SUBTRACT)

        # Internal plunger boss on the cantilever tip pressing onto SW3 (Y=3.55, gap=0.25 -> Y=3.80)
        plunger_len = (INNER_Y_MAX + 0.55) - 3.80  # ~2.57 mm from thinned inner face
        with BuildSketch(Plane.YZ.offset(BTN_X - 1.5)):
            with BuildLine():
                # Profile in (Y, Z) with 45-deg self-supporting bottom ramp
                y_wall = INNER_Y_MAX + 0.55
                y_tip = 3.80
                p1 = (y_wall, BTN_Z + 1.5)
                p2 = (y_tip, BTN_Z + 1.5)
                p3 = (y_tip, BTN_Z - 1.2)
                p4 = (y_wall, BTN_Z - 1.2 - (y_wall - y_tip))  # 45-deg bottom slope!
                Polyline(p1, p2, p3, p4, close=True)
            make_face()
        extrude(amount=3.0)

        # Subtle external tactile bump centered on BTN
        with Locations((BTN_X, OUTER_Y_MAX + 0.35, BTN_Z)):
            Box(3.6, 0.7, 3.6)

        # --- Hall Sensor (U3) alignment mark on -X outer wall (viewer's right facing front) ---
        with Locations((-0.5 * OUTER_W + 0.2, 1.5, HALL_Z)):
            Box(0.5, 4.0, 1.0, mode=Mode.SUBTRACT)

        # --- Rear 45-deg Dovetail Slide-In Boss (with 45-deg bottom ramp, zero supports) ---
        # Extrude dovetail along Z from DT_Z_BOT to DT_Z_TOP, then add 45-deg bottom support wedge
        with BuildSketch(Plane.XY.offset(DT_Z_BOT)):
            with BuildLine():
                y0 = OUTER_Y_MIN
                y1 = OUTER_Y_MIN - DT_DEPTH
                Polyline(
                    (-0.5 * DT_W_BASE, y0),
                    (0.5 * DT_W_BASE, y0),
                    (0.5 * DT_W_TIP, y1),
                    (-0.5 * DT_W_TIP, y1),
                    close=True,
                )
            make_face()
        extrude(amount=DT_H)

        # 45-deg bottom ramp under dovetail boss so it prints completely support-free
        with BuildSketch(Plane.YZ.offset(-0.5 * DT_W_BASE)):
            with BuildLine():
                y0 = OUTER_Y_MIN
                y1 = OUTER_Y_MIN - DT_DEPTH
                Polyline(
                    (y0, DT_Z_BOT),
                    (y1, DT_Z_BOT),
                    (y0, DT_Z_BOT - DT_DEPTH),
                    close=True,
                )
            make_face()
        extrude(amount=DT_W_BASE)

        # Small fingernail pry-notch on top back edge for opening the lid
        with Locations((0, OUTER_Y_MIN + 0.5 * WALL_BACK, BOX_H - 0.7)):
            Box(8.0, WALL_BACK + 1.0, 1.4, mode=Mode.SUBTRACT)

    return body.part


def build_case_lid() -> Part:
    """Build top lid with locating skirt, vents, and PCB hold-down fingers."""
    skirt_w = INNER_W - 2 * FDM_FIT
    skirt_d = (INNER_Y_MAX - INNER_Y_MIN) - 2 * FDM_FIT
    skirt_r = max(0.6, FILLET_OUTER - WALL_SIDE - FDM_FIT)
    skirt_wall = 1.4

    with BuildPart() as lid:
        # Top cap flush with box outer perimeter
        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((0, Y_MID)):
                RectangleRounded(OUTER_W, OUTER_D, FILLET_OUTER)
        extrude(amount=LID_CAP_H)

        # Chamfer top outer edge slightly for clean finish
        top_edges = lid.faces().sort_by(Axis.Z)[-1].edges()
        chamfer(top_edges, length=0.6)

        # Hollow inner locating skirt extending down into box top
        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((0, Y_MID)):
                RectangleRounded(skirt_w, skirt_d, skirt_r)
        extrude(amount=-LID_SKIRT_H)

        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((0, Y_MID)):
                RectangleRounded(skirt_w - 2 * skirt_wall, skirt_d - 2 * skirt_wall, max(0.4, skirt_r - 0.6))
        extrude(amount=-(LID_SKIRT_H + 0.5), mode=Mode.SUBTRACT)

        # Two PCB top-edge hold-down fingers (X = +/-13.5, Y = 0.75, down to Z = Z_PCB_TOP + 0.30)
        # Plus a front retention lip (Y = 1.80..3.20, down to Z = Z_PCB_TOP - 2.0) to lock PCB in +Y
        finger_z_bot = Z_PCB_TOP + 0.30  # 63.70 mm (0.3 mm clearance to PCB top at 63.40)
        finger_z_top = BOX_H + 0.60
        finger_h = finger_z_top - finger_z_bot
        lip_z_bot = Z_PCB_TOP - 1.20     # 62.20 mm (1.2 mm overlap in front of PCB top edge, clears R4/C11 at 61.85)
        lip_h = finger_z_top - lip_z_bot
        for sx in (-13.5, 13.5):
            with Locations((sx, 0.75, finger_z_bot + 0.5 * finger_h)):
                Box(3.0, 2.2, finger_h)
            with Locations((sx, 2.45, lip_z_bot + 0.5 * lip_h)):
                Box(3.0, 1.3, lip_h)

        # Top chimney ventilation slots (complete natural convection from bottom SHT4x vents)
        for sx in (-8.0, 0.0, 8.0):
            with Locations((sx, Y_MID, BOX_H + 0.5 * LID_CAP_H)):
                Box(3.0, 12.0, LID_CAP_H + 2.0, mode=Mode.SUBTRACT)

    return lid.part


def build_wall_mount() -> Part:
    """Build flat wall-mount plate for double-sided tape with 45-deg dovetail pocket."""
    plate_y_front = OUTER_Y_MIN - 0.30                     # 0.30 mm clearance to box back
    plate_y_back = plate_y_front - WALL_PLATE_TOTAL        # Flat wall-facing tape surface

    # Uniform 0.30 mm X-clearance along the entire 45-deg dovetail slope
    y_open = plate_y_front + 0.20                          # OUTER_Y_MIN - 0.10
    y_in = OUTER_Y_MIN - DT_DEPTH - 0.30                   # 0.30 mm clearance behind boss tip
    half_w_open = 0.5 * DT_W_BASE + (OUTER_Y_MIN - y_open) + 0.30
    half_w_in = 0.5 * DT_W_BASE + (OUTER_Y_MIN - y_in) + 0.30

    with BuildPart() as mount:
        with Locations((0, 0.5 * (plate_y_back + plate_y_front), WALL_PLATE_Z_BOT + 0.5 * WALL_PLATE_H)):
            Box(WALL_PLATE_W, WALL_PLATE_TOTAL, WALL_PLATE_H)

        # Fillet the 4 outer corners on the XZ silhouette (edges parallel to Y)
        y_edges = mount.edges().filter_by(Axis.Y)
        fillet(y_edges, radius=2.5)

        # Subtract 45-deg dovetail pocket open at the TOP
        pocket_z_bot = DT_Z_BOT - 0.25
        pocket_h = (WALL_PLATE_Z_BOT + WALL_PLATE_H) - pocket_z_bot + 1.0
        with BuildSketch(Plane.XY.offset(pocket_z_bot)):
            with BuildLine():
                Polyline(
                    (-half_w_open, y_open),
                    (half_w_open, y_open),
                    (half_w_in, y_in),
                    (-half_w_in, y_in),
                    close=True,
                )
            make_face()
        extrude(amount=pocket_h, mode=Mode.SUBTRACT)

        # Clearance cutout below pocket for the box's 45-deg support wedge
        with Locations((0, 0.5 * (y_open + y_in), pocket_z_bot - 1.3)):
            Box(DT_W_BASE + 0.8, (y_open - y_in) + 0.2, 2.8, mode=Mode.SUBTRACT)

    return mount.part


from pathlib import Path

case_body = build_case_body()
case_body.label = "case_body"

case_lid = build_case_lid()
case_lid.label = "case_lid"

wall_mount = build_wall_mount()
wall_mount.label = "wall_mount"

assert len(case_body.solids()) == 1 and case_body.is_valid, "case_body invalid"
assert len(case_lid.solids()) == 1 and case_lid.is_valid, "case_lid invalid"
assert len(wall_mount.solids()) == 1 and wall_mount.is_valid, "wall_mount invalid"

# Export print-ready STLs oriented flat on the build plate (Z=0, zero supports)
stl_dir = Path("/workspace/esp32-c6-low-power-node/cad/stl")
stl_dir.mkdir(parents=True, exist_ok=True)

# 1. Main body: already upright on Z=0
export_stl(case_body, str(stl_dir / "case_body.stl"))

# 2. Top lid: flip 180 deg around X so top flat cap sits on Z=0
lid_print = case_lid.rotate(Axis.X, 180)
lid_bb = lid_print.bounding_box()
lid_print = lid_print.translate((0, -lid_bb.center().Y, -lid_bb.min.Z))
export_stl(lid_print, str(stl_dir / "case_lid_print.stl"))

# 3. Wall mount: rotate -90 deg around X so flat back (tape side) sits on Z=0
mount_print = wall_mount.rotate(Axis.X, -90)
mount_bb = mount_print.bounding_box()
mount_print = mount_print.translate((0, -mount_bb.center().Y, -mount_bb.min.Z))
export_stl(mount_print, str(stl_dir / "wall_mount_print.stl"))

result = Compound(children=[case_body, case_lid, wall_mount])
