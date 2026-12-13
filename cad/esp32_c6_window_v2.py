"""Parametric 3D-printable SLIM Window-Frame Enclosure (v2 - Industrial Design Edition)
+ Matching Horizontal 3x(6x6mm) Magnet Holder for ESP32-C6 Low-Power Sensor Node.

Design language:
  - Soft R=3.2 mm vertical corners + 45-deg top/bottom chamfers (zero elephant's foot)
  - Subtle 0.5 mm shadow-line reveal between body and top lid
  - Pill-shaped (stadium) ventilation slots for SHT4x & top chimney
  - Chamfered circular VEML7700 optical bezel + countersunk LED1 pinhole
  - Smooth rounded pill tactile button (compliant flexure) for SW3 (BTN)
  - Matching front & side stadium alignment grooves for Hall sensor U3
  - 100% support-free FDM printability across all 4 parts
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
# Slim v2 Enclosure parameters (mm)
# ---------------------------------------------------------------------------
WALL_LEFT = 1.6      # +X wall (viewer's left)
WALL_HALL = 1.2      # -X wall (viewer's right, thin for Hall sensor U3)
WALL_FRONT = 1.6     # Front wall (+Y, toward room)
WALL_BACK = 1.4      # Flat back wall (-Y, taped directly to window frame)
WALL_BOT = 1.8       # Bottom floor
FILLET_OUTER = 3.2   # Generous soft outer vertical corner radius
FILLET_INNER = 1.5   # Matching inner cavity corner radius

CLEAR_X = 0.40       # Side clearance around PCB per side
CLEAR_BACK = 1.01    # Clearance behind BT1 (-15.19 -> -16.20)
CLEAR_FRONT = 0.80   # Clearance in front of U6/BT1 (+4.82 -> +5.62)
CLEAR_BOT = 1.20     # Clearance under PCB bottom edge (airflow under SHT4x)
CLEAR_TOP = 1.45     # Clearance above antenna tip to lid underside
FDM_FIT = 0.25       # Lid skirt clearance per side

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

Z_PCB_OFFSET = WALL_BOT + CLEAR_BOT + 30.10       # 33.10 mm
Z_PCB_BOT = WALL_BOT + CLEAR_BOT                  # 3.00 mm
Z_PCB_TOP = Z_PCB_OFFSET + 30.10                  # 63.20 mm
Z_ANT_TOP = Z_PCB_OFFSET + 36.15                  # 69.25 mm
Z_LID_SKIRT_BOT = Z_ANT_TOP + CLEAR_TOP           # 70.70 mm
LID_SKIRT_H = 4.0
BOX_H = Z_LID_SKIRT_BOT + LID_SKIRT_H             # 74.70 mm
LID_CAP_H = 2.4                                   # Slightly taller cap for crisp 1.1 mm top bevel

# Exact sensor / UI coordinates in Case frame
VEML_X, VEML_Z = 9.76, Z_PCB_OFFSET - 20.50       # (+9.76, 12.60)
LED_X, LED_Z = 0.22, Z_PCB_OFFSET - 3.60          # (+0.22, 29.50)
BTN_X, BTN_Z = -0.02, Z_PCB_OFFSET - (-3.02)      # (-0.02, 36.12)
HALL_Z = Z_PCB_OFFSET - 10.26                     # 22.84 (on -X thin wall)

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
MH_H = 11.4                                       # Compact 11.4 mm height (room for 0.7 mm top/bottom bevels)
MAG_Y_CENTER = 2.20                               # Exact Y center of Hall sensor U3


def build_window_body() -> Part:
    """Build sleek flat-back window enclosure body (prints upright on Z=0, zero supports)."""
    with BuildPart() as body:
        # Outer shell with generous R=3.2 mm vertical corners
        with BuildSketch(Plane.XY):
            with Locations((X_MID, Y_MID)):
                RectangleRounded(OUTER_W, OUTER_D, FILLET_OUTER)
        extrude(amount=BOX_H)

        # Crisp 0.7 mm 45-deg bottom chamfer (sleek look + zero FDM elephant's foot)
        bot_edges = body.faces().sort_by(Axis.Z)[0].edges()
        chamfer(bot_edges, length=0.7)

        # Subtle 0.4 mm shadow-line bevel around top rim (mates cleanly with lid bevel)
        top_edges = body.faces().sort_by(Axis.Z)[-1].edges()
        chamfer(top_edges, length=0.4)

        # Hollow inner cavity
        with BuildSketch(Plane.XY.offset(WALL_BOT)):
            with Locations((0.0, 0.5 * (INNER_Y_MIN + INNER_Y_MAX))):
                RectangleRounded(INNER_W, INNER_Y_MAX - INNER_Y_MIN, FILLET_INNER)
        extrude(amount=BOX_H - WALL_BOT + 1.0, mode=Mode.SUBTRACT)

        # Bottom support pads under BT1 left/right corners (keep center open for SHT4x airflow)
        for sx in (-12.5, 12.5):
            with Locations((sx, -8.0, WALL_BOT + 0.5 * CLEAR_BOT)):
                Box(5.5, 13.0, CLEAR_BOT)

        # Front-bottom PCB retention lips at far left/right corners
        for sx in (-14.8, 14.8):
            with Locations((sx, 2.50, WALL_BOT + 1.6)):
                Box(2.4, 1.5, 3.2)

        # Gentle rear alignment ribs behind BT1
        for sx in (-10.0, 10.0):
            with Locations((sx, INNER_Y_MIN + 0.40, 0.5 * (Z_PCB_BOT + Z_PCB_TOP))):
                Box(2.4, 0.80, Z_PCB_TOP - Z_PCB_BOT - 4.0)

        # --- SHT4x Pill-Shaped (Stadium) Ventilation Slots ---
        # Bottom floor stadium slots
        with BuildSketch(Plane.XY):
            for sx in (-6.0, -2.0, 2.0, 6.0):
                with Locations((sx, -2.0)):
                    SlotOverall(11.0, 2.0, rotation=90)
        extrude(amount=WALL_BOT + 0.5, mode=Mode.SUBTRACT)

        # Front-bottom sleek pill louvers (centered symmetrically, below VEML7700 at Z=12.60)
        # Note: Plane.XZ normal is -Y, so positive extrude goes INWARD (-Y)
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.5)):
            for sz in (4.5, 7.1):
                with Locations((0.0, sz)):
                    SlotOverall(18.0, 1.5)
        extrude(amount=WALL_FRONT + 1.5, mode=Mode.SUBTRACT)

        # Lower side pill slots (both -X and +X)
        with BuildSketch(Plane.YZ.offset(OUTER_X_MIN - 0.5)):
            for sz in (4.8, 7.6):
                with Locations((0.5, sz)):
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

        # --- LED1 Light-Pipe Hole (D=1.9 mm) with subtle 0.4 mm outer chamfer ---
        with Locations(Location((LED_X, OUTER_Y_MAX, LED_Z), (90, 0, 0))):
            Cylinder(radius=0.95, height=WALL_FRONT + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
            Cone(
                bottom_radius=0.95 + 0.45,
                top_radius=0.95,
                height=0.45,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

        # --- SW3 (BTN) Sleek Semicircular-Tip Flexure Tongue ("linguetta tonda") ---
        btn_h = 6.4                        # Semicircular tip radius = 3.20 mm, centered on (BTN_X, BTN_Z)
        btn_gap = 0.55                     # Uniform concentric curved kerf
        btn_x_anchor = -11.2               # Hinge root on the left
        r_in = 0.5 * btn_h                 # 3.20 mm
        r_out = r_in + btn_gap             # 3.75 mm
        # Inner pill extends from x_left_pad to BTN_X + r_in; outer pill to BTN_X + r_out
        x_left = btn_x_anchor - 4.0
        l_in = (BTN_X + r_in) - x_left
        l_out = (BTN_X + r_out) - x_left
        xc_in = 0.5 * (x_left + BTN_X + r_in)
        xc_out = 0.5 * (x_left + BTN_X + r_out)

        # Concentric curved U-slot wrapping smoothly around the semicircular tip
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.5)):
            with Locations((xc_out, BTN_Z)):
                SlotOverall(l_out, btn_h + 2.0 * btn_gap)
            with Locations((xc_in, BTN_Z)):
                SlotOverall(l_in, btn_h, mode=Mode.SUBTRACT)
            # Keep hinge root solid to the left of btn_x_anchor
            with Locations((btn_x_anchor - 6.0, BTN_Z)):
                Rectangle(12.0, btn_h + 4.0, mode=Mode.SUBTRACT)
        extrude(amount=WALL_FRONT + 1.5, mode=Mode.SUBTRACT)

        # Thin cantilever root slightly from 1.6 to 1.2 mm for crisp actuation
        btn_len = (BTN_X + r_in) - btn_x_anchor
        with Locations((btn_x_anchor + 0.5 * btn_len, INNER_Y_MAX + 0.20, BTN_Z)):
            Box(btn_len, 0.40, btn_h, mode=Mode.SUBTRACT)

        # Internal plunger boss pressing onto SW3 (45-deg self-supporting bottom)
        with BuildSketch(Plane.YZ.offset(BTN_X - 1.5)):
            with BuildLine():
                y_wall = INNER_Y_MAX + 0.40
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

        # Subtle concentric circular tactile dot (conical bevel) centered in the rounded tip
        with Locations(Location((BTN_X, OUTER_Y_MAX, BTN_Z), (-90, 0, 0))):
            Cone(
                bottom_radius=1.7,
                top_radius=1.25,
                height=0.45,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )

        # --- Hall Sensor (U3) Stadium Alignment Grooves (front + side) ---
        # Front face stadium dash (4.8 x 1.0 x 0.55 mm)
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.1)):
            with Locations((OUTER_X_MIN + 3.2, HALL_Z)):
                SlotOverall(4.8, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        # Side (-X) stadium dash facing magnet holder
        with BuildSketch(Plane.YZ.offset(OUTER_X_MIN - 0.1)):
            with Locations((MAG_Y_CENTER, HALL_Z)):
                SlotOverall(4.4, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        # Subtle fingernail pry-slot on top +X side
        with BuildSketch(Plane.YZ.offset(OUTER_X_MAX + 0.1)):
            with Locations((Y_MID, BOX_H - 0.65)):
                SlotOverall(8.5, 1.3)
        extrude(amount=-(WALL_LEFT + 0.5), mode=Mode.SUBTRACT)

        # --- Snap-fit V-grooves on inner front (+Y) & back (-Y) walls (45-deg self-supporting) ---
        z_snap = BOX_H - 2.2
        snap_w = 8.6
        # Front inner wall V-groove (depth 0.45 mm into front wall)
        with BuildSketch(Plane.YZ.offset(-0.5 * snap_w)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MAX - 0.1, z_snap - 0.75),
                    (INNER_Y_MAX + 0.45, z_snap - 0.20),
                    (INNER_Y_MAX + 0.45, z_snap + 0.20),
                    (INNER_Y_MAX - 0.1, z_snap + 0.75),
                    close=True,
                )
            make_face()
        extrude(amount=snap_w, mode=Mode.SUBTRACT)

        # Back inner wall V-groove (depth 0.45 mm into back wall)
        with BuildSketch(Plane.YZ.offset(-0.5 * snap_w)):
            with BuildLine():
                Polyline(
                    (INNER_Y_MIN + 0.1, z_snap - 0.75),
                    (INNER_Y_MIN - 0.45, z_snap - 0.20),
                    (INNER_Y_MIN - 0.45, z_snap + 0.20),
                    (INNER_Y_MIN + 0.1, z_snap + 0.75),
                    close=True,
                )
            make_face()
        extrude(amount=snap_w, mode=Mode.SUBTRACT)

    return body.part


def build_window_lid() -> Part:
    """Build sleek top lid with 1.1 mm top bevel, shadow-line reveal, and stadium vents."""
    skirt_w = INNER_W - 2 * FDM_FIT
    skirt_d = (INNER_Y_MAX - INNER_Y_MIN) - 2 * FDM_FIT
    skirt_wall = 1.4

    with BuildPart() as lid:
        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((X_MID, Y_MID)):
                RectangleRounded(OUTER_W, OUTER_D, FILLET_OUTER)
        extrude(amount=LID_CAP_H)

        # Generous 1.1 mm 45-deg top perimeter bevel
        top_edges = lid.faces().sort_by(Axis.Z)[-1].edges()
        chamfer(top_edges, length=1.1)

        # Matching 0.4 mm bottom shadow-line bevel where lid meets box
        bot_outer_edges = lid.faces().sort_by(Axis.Z)[0].edges()
        chamfer(bot_outer_edges, length=0.4)

        # Inner locating skirt
        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((0.0, 0.5 * (INNER_Y_MIN + INNER_Y_MAX))):
                RectangleRounded(skirt_w, skirt_d, max(0.6, FILLET_INNER - FDM_FIT))
        extrude(amount=-LID_SKIRT_H)

        with BuildSketch(Plane.XY.offset(BOX_H)):
            with Locations((0.0, 0.5 * (INNER_Y_MIN + INNER_Y_MAX))):
                RectangleRounded(skirt_w - 2 * skirt_wall, skirt_d - 2 * skirt_wall, 0.5)
        extrude(amount=-(LID_SKIRT_H + 0.5), mode=Mode.SUBTRACT)

        # Two PCB top-edge hold-down fingers + front retention lip (clears R4/C11 at Z=61.65)
        finger_z_bot = Z_PCB_TOP + 0.30   # 63.50 mm
        finger_z_top = BOX_H + 0.60
        finger_h = finger_z_top - finger_z_bot
        lip_z_bot = Z_PCB_TOP - 1.20      # 62.00 mm
        lip_h = finger_z_top - lip_z_bot
        for sx in (-13.5, 13.5):
            with Locations((sx, 0.75, finger_z_bot + 0.5 * finger_h)):
                Box(3.0, 2.2, finger_h)
            with Locations((sx, 2.45, lip_z_bot + 0.5 * lip_h)):
                Box(3.0, 1.3, lip_h)

        # Sleek pill-shaped top chimney vents
        with BuildSketch(Plane.XY.offset(BOX_H - 0.5)):
            for sx in (-8.0, 0.0, 8.0):
                with Locations((sx, Y_MID)):
                    SlotOverall(13.0, 2.6, rotation=90)
        extrude(amount=LID_CAP_H + 1.5, mode=Mode.SUBTRACT)

        # --- Matching 45-deg Snap-Fit Click Detents on front & back of lid skirt ---
        z_snap = BOX_H - 2.2
        bump_w = 8.0
        y_sk_front = INNER_Y_MAX - FDM_FIT
        y_sk_back = INNER_Y_MIN + FDM_FIT
        # Front detent bump (+0.55 mm from skirt -> 0.30 mm snap engagement, 0.15 mm clearance in groove)
        with BuildSketch(Plane.YZ.offset(-0.5 * bump_w)):
            with BuildLine():
                Polyline(
                    (y_sk_front - 0.2, z_snap - 0.55),
                    (y_sk_front + 0.55, z_snap - 0.08),
                    (y_sk_front + 0.55, z_snap + 0.08),
                    (y_sk_front - 0.2, z_snap + 0.55),
                    close=True,
                )
            make_face()
        extrude(amount=bump_w)

        # Back detent bump
        with BuildSketch(Plane.YZ.offset(-0.5 * bump_w)):
            with BuildLine():
                Polyline(
                    (y_sk_back + 0.2, z_snap - 0.55),
                    (y_sk_back - 0.55, z_snap - 0.08),
                    (y_sk_back - 0.55, z_snap + 0.08),
                    (y_sk_back + 0.2, z_snap + 0.55),
                    close=True,
                )
            make_face()
        extrude(amount=bump_w)

    return lid.part


def build_magnet_holder() -> tuple[Part, Part]:
    """Build matching sleek horizontal magnet holder + plug for 3x (6x6 mm) cylinders."""
    gap_to_case = 2.0
    mh_x_max = OUTER_X_MIN - gap_to_case
    mh_x_min = mh_x_max - MH_W
    mh_x_mid = 0.5 * (mh_x_min + mh_x_max)
    mh_z_bot = HALL_Z - 0.5 * MH_H

    with BuildPart() as holder:
        with BuildSketch(Plane.XY.offset(mh_z_bot)):
            with Locations((mh_x_mid, Y_MID)):
                RectangleRounded(MH_W, MH_D, FILLET_OUTER)
        extrude(amount=MH_H)

        # Matching 0.7 mm 45-deg bevels on top and bottom perimeters
        top_edges = holder.faces().sort_by(Axis.Z)[-1].edges()
        bot_edges = holder.faces().sort_by(Axis.Z)[0].edges()
        chamfer(top_edges, length=0.7)
        chamfer(bot_edges, length=0.7)

        # Horizontal bore along X from outer -X end up to 1.2 mm from +X Hall face
        bore_len = MH_W - MH_WALL_HALL + 1.0
        bore_x_center = mh_x_min - 0.5 + 0.5 * bore_len
        with Locations(Location((bore_x_center, MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * MAG_BORE_D, height=bore_len, mode=Mode.SUBTRACT)

        # Matching front (+Y) stadium alignment groove
        with BuildSketch(Plane.XZ.offset(-OUTER_Y_MAX - 0.1)):
            with Locations((mh_x_max - 3.2, HALL_Z)):
                SlotOverall(4.8, 1.0)
        extrude(amount=0.65, mode=Mode.SUBTRACT)

        # Matching side (+X) stadium alignment groove
        with BuildSketch(Plane.YZ.offset(mh_x_max + 0.1)):
            with Locations((MAG_Y_CENTER, HALL_Z)):
                SlotOverall(4.4, 1.0)
        extrude(amount=-0.65, mode=Mode.SUBTRACT)

    # Flush press-fit plug at outer -X end
    with BuildPart() as plug:
        with Locations(Location((mh_x_min + 0.5 * MAG_PLUG_L, MAG_Y_CENTER, HALL_Z), (0, 90, 0))):
            Cylinder(radius=0.5 * (MAG_BORE_D - 0.25), height=MAG_PLUG_L)

    return holder.part, plug.part


window_body = build_window_body()
window_body.label = "window_body"

window_lid = build_window_lid()
window_lid.label = "window_lid"

magnet_holder, magnet_plug = build_magnet_holder()
magnet_holder.label = "magnet_holder"
magnet_plug.label = "magnet_plug"

assert len(window_body.solids()) == 1 and window_body.is_valid, "window_body invalid"
assert len(window_lid.solids()) == 1 and window_lid.is_valid, "window_lid invalid"
assert len(magnet_holder.solids()) == 1 and magnet_holder.is_valid, "magnet_holder invalid"
assert len(magnet_plug.solids()) == 1 and magnet_plug.is_valid, "magnet_plug invalid"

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

result = Compound(children=[window_body, window_lid, magnet_holder, magnet_plug])
