#!/usr/bin/env python3
"""Parametric 4-Module EN 60715 / EN 43880 DIN-Rail Enclosure & Populated PCB Assembly
for the Industrial ESP32-S3 IoT Controller Board (72.0 x 90.0 mm 4-Layer PCB).

Coordinate mapping from KiCad (kx in 0..72, ky in 0..90, +Y down) to CAD (centered XY, +Y North):
    cad_x = kx - 36.0
    cad_y = 45.0 - ky
"""

from build123d import *
from bd_warehouse.fastener import SocketHeadCapScrew

# --- Named Parametric Structural Variables (mm) ---
DIN_MODULE_PITCH = 18.0
NUM_MODULES = 4
PCB_W = DIN_MODULE_PITCH * NUM_MODULES   # 72.0 mm
PCB_H = 90.0                             # 90.0 mm
PCB_THICK = 1.6                          # 1.6 mm 4-layer FR-4
PCB_CORNER_R = 2.0

PCB_LAT_CLEARANCE = 0.40                 # 400 um radial clearance (>100 um, zero near-miss)
WALL_THICK = 2.0                         # 2.0 mm injection-molded PC/ABS UL94-V0 wall
CAV_W = PCB_W + 2.0 * PCB_LAT_CLEARANCE  # 72.8 mm
CAV_H = PCB_H + 2.0 * PCB_LAT_CLEARANCE  # 90.8 mm
ENC_W = CAV_W + 2.0 * WALL_THICK         # 76.8 mm
ENC_H = CAV_H + 2.0 * WALL_THICK         # 94.8 mm
ENC_CORNER_R = 2.5

# EN 60715 35 x 7.5 mm Top-Hat DIN-Rail rear interface
RAIL_SLOT_W = 35.4
RAIL_SLOT_DEPTH = 7.6
RAIL_HOOK_LIP = 1.9
RAIL_HOOK_THICK = 1.8
BASE_FLOOR_Z = 10.0                      # Solid floor top face above 7.6 mm rail channel
BOSS_HEIGHT = 6.2                        # Clearance for B.Cu SMBJ TVS diodes & THT leads
BOSS_OD = 7.2
M3_CLEARANCE_DIA = 3.4                   # ISO 273 medium-coarse clearance (0.20 mm radial gap)

Z_PCB_BOT = BASE_FLOOR_Z + BOSS_HEIGHT   # 16.2 mm
Z_PCB_TOP = Z_PCB_BOT + PCB_THICK        # 17.8 mm
Z_RIM = 26.0                             # Base-to-cover horizontal mating plane
Z_STEP_DECK = 34.0                       # Stepped terminal shoulder deck
Z_TOP_FACE = 49.0                        # EN 43880 front instrument hood face

# Exact M3 mounting hole coordinates mapped from KiCad H1..H4:
# H1(4.5,14.5), H2(67.5,14.5), H3(4.5,75.5), H4(67.5,75.5)
HOLE_LOCS = [
    (-31.5, +30.5),
    (+31.5, +30.5),
    (-31.5, -30.5),
    (+31.5, -30.5),
]


def build_din_base_housing() -> Part:
    with BuildPart() as bp:
        # 1. Outer base tub body from Z=0 to Z_RIM
        with BuildSketch(Plane.XY):
            RectangleRounded(ENC_W, ENC_H, ENC_CORNER_R)
        extrude(amount=Z_RIM)

        # 2. Integrated South spring-latch release pull tab (Z=0..3.0)
        with BuildSketch(Plane.XY):
            with Locations((0.0, -ENC_H * 0.5 - 2.2)):
                RectangleRounded(16.0, 5.6, 1.5)
        extrude(amount=3.0)
        with BuildSketch(Plane.XY):
            with Locations((0.0, -ENC_H * 0.5 - 2.4)):
                RectangleRounded(7.0, 2.4, 0.8)
        extrude(amount=3.0, mode=Mode.SUBTRACT)

        # 3. Rear EN 60715 35 mm DIN-rail channel & retention hooks (cut across full X)
        with BuildSketch(Plane.YZ):
            # Main 35.4 x 7.6 mm top-hat rail pocket (centered at Y=0, Z=0..7.6)
            with Locations((0.0, RAIL_SLOT_DEPTH * 0.5)):
                Rectangle(RAIL_SLOT_W, RAIL_SLOT_DEPTH)
        extrude(amount=ENC_W + 4.0, both=True, mode=Mode.SUBTRACT)

        # Add upper fixed DIN-rail hook lip (+Y side, Z=0..1.8) & lower latch lip (-Y side, Z=0..1.8)
        for y_center in (
            RAIL_SLOT_W * 0.5 - RAIL_HOOK_LIP * 0.5,
            -RAIL_SLOT_W * 0.5 + (RAIL_HOOK_LIP * 0.85) * 0.5,
        ):
            lip_w = RAIL_HOOK_LIP if y_center > 0 else RAIL_HOOK_LIP * 0.85
            with BuildSketch(Plane.XY):
                with Locations((0.0, y_center)):
                    Rectangle(ENC_W - 8.0, lip_w)
            extrude(amount=RAIL_HOOK_THICK)

        # 4. Hollow interior PCB tub cavity from Z=BASE_FLOOR_Z up to Z_RIM
        with BuildSketch(Plane.XY.offset(BASE_FLOOR_Z)):
            RectangleRounded(CAV_W, CAV_H, 1.2)
        extrude(amount=Z_RIM - BASE_FLOOR_Z + 1.0, mode=Mode.SUBTRACT)

        # 5. Four integral M3 standoff bosses fused to floor (Z=BASE_FLOOR_Z .. Z_PCB_BOT)
        with BuildSketch(Plane.XY.offset(BASE_FLOOR_Z)):
            with Locations(HOLE_LOCS):
                Circle(radius=BOSS_OD * 0.5)
        extrude(amount=BOSS_HEIGHT)

        # M3 screw bores in bosses (Z=BASE_FLOOR_Z+0.8 .. Z_PCB_BOT, blind bottomed with 1.0 mm margin)
        with BuildSketch(Plane.XY.offset(BASE_FLOOR_Z + 0.8)):
            with Locations(HOLE_LOCS):
                Circle(radius=M3_CLEARANCE_DIA * 0.5)
        extrude(amount=BOSS_HEIGHT + 0.5, mode=Mode.SUBTRACT)

        # 6. Wire-entry cutouts on North wall (J5 DI 5p, J6 Relay 4p) & South wall (J1 24V, J3 RS485, J4 CAN)
        # Terminal wire entry centers are at Z = Z_PCB_TOP + 6.5 (open U-slots from Z=18.2 to Z_RIM)
        slot_h = Z_RIM - 18.2
        north_y = ENC_H * 0.5 - WALL_THICK * 0.5
        south_y = -ENC_H * 0.5 + WALL_THICK * 0.5
        for x_c, w_slot in [(-14.16, 26.8), (+16.38, 21.8)]:
            with Locations((x_c, north_y, 18.2 + slot_h * 0.5)):
                Box(w_slot, WALL_THICK + 1.6, slot_h + 0.2, mode=Mode.SUBTRACT)
        for x_c, w_slot in [(-21.96, 11.8), (+0.08, 16.8), (+18.88, 16.8)]:
            with Locations((x_c, south_y, 18.2 + slot_h * 0.5)):
                Box(w_slot, WALL_THICK + 1.6, slot_h + 0.2, mode=Mode.SUBTRACT)

        # 7. East wall USB Type-C cable cutout at J2 (cad_y = -1.8, Z = 17.8..22.6)
        usb_h = Z_RIM - Z_PCB_TOP
        with Locations((ENC_W * 0.5 - WALL_THICK * 0.5, -1.8, Z_PCB_TOP + usb_h * 0.5)):
            Box(WALL_THICK + 1.6, 11.4, usb_h + 0.2, mode=Mode.SUBTRACT)

    part = bp.part
    part.label = "DIN_Base_Housing"
    return part


def build_populated_pcb_assy() -> Part:
    with BuildPart() as bp:
        # 1. 72.0 x 90.0 x 1.6 mm 4-Layer PCB seated at Z = Z_PCB_BOT .. Z_PCB_TOP
        with BuildSketch(Plane.XY.offset(Z_PCB_BOT)):
            RectangleRounded(PCB_W, PCB_H, PCB_CORNER_R)
            with Locations(HOLE_LOCS):
                Circle(radius=M3_CLEARANCE_DIA * 0.5, mode=Mode.SUBTRACT)
        extrude(amount=PCB_THICK)

        # 2. Phoenix MKDS-1.5/5.08 terminal blocks on North (J5, J6) & South (J1, J3, J4)
        for x_c, y_c, w_tb in [
            (-14.16, +39.5, 25.0),  # J5 (5-pin DI)
            (+16.38, +39.5, 20.0),  # J6 (4-pin Relay NO/COM)
            (-21.96, -39.5, 10.0),  # J1 (2-pin 12-24V)
            (+0.08, -39.5, 15.0),   # J3 (3-pin Isolated RS485)
            (+18.88, -39.5, 15.0),  # J4 (3-pin Isolated CAN-Bus)
        ]:
            with Locations((x_c, y_c, Z_PCB_TOP + 6.8)):
                Box(w_tb, 9.4, 13.6)

        # 3. 2x Omron G5Q-1A 10A Industrial Relays (K1, K2)
        for x_r in (+13.0, +25.7):
            with Locations((x_r, +15.0, Z_PCB_TOP + 7.8)):
                Box(10.0, 20.0, 15.6)

        # 4. ESP32-S3-WROOM-1 RF shield module (U3, West antenna overhang inside cavity)
        with Locations((-19.2, +2.5, Z_PCB_TOP + 1.6)):
            Box(18.0, 18.0, 3.2)

        # 5. USB Type-C service connector (J2, East edge)
        with Locations((+32.8, -1.8, Z_PCB_TOP + 1.6)):
            Box(6.4, 8.9, 3.2)

        # 6. CRE1S0505SC 3kV Isolated DC-DC SIP-4 (U5) & SRN6045TA Buck Inductor (L1)
        with Locations((-1.5, -15.5, Z_PCB_TOP + 5.0)):
            Box(11.5, 6.0, 10.0)
        with Locations((-7.5, -13.4, Z_PCB_TOP + 2.25)):
            Box(6.0, 6.0, 4.5)

    part = bp.part
    part.label = "Populated_PCB_Assy"
    return part


def build_din_stepped_top_cover() -> Part:
    with BuildPart() as bp:
        # 1. Lower full-perimeter skirt seated flush on Base Rim at Z = Z_RIM .. Z_STEP_DECK
        skirt_h = Z_STEP_DECK - Z_RIM
        with BuildSketch(Plane.XY.offset(Z_RIM)):
            RectangleRounded(ENC_W, ENC_H, ENC_CORNER_R)
        extrude(amount=skirt_h)

        # 2. EN 43880 raised center instrument hood (Y = -33.0 .. +33.0, Z = Z_STEP_DECK .. Z_TOP_FACE)
        hood_y = 66.0
        hood_h = Z_TOP_FACE - Z_STEP_DECK
        with BuildSketch(Plane.XY.offset(Z_STEP_DECK)):
            RectangleRounded(ENC_W, hood_y, ENC_CORNER_R)
        extrude(amount=hood_h)

        # 3. Hollow interior of lower skirt (Z = Z_RIM .. Z_STEP_DECK - WALL_THICK)
        with BuildSketch(Plane.XY.offset(Z_RIM)):
            RectangleRounded(CAV_W, CAV_H, 1.2)
        extrude(amount=skirt_h - WALL_THICK, mode=Mode.SUBTRACT)

        # 4. Hollow interior of center instrument hood (Z = Z_RIM .. Z_TOP_FACE - WALL_THICK)
        with BuildSketch(Plane.XY.offset(Z_RIM)):
            RectangleRounded(CAV_W, hood_y - 2.0 * WALL_THICK, 1.2)
        extrude(amount=(Z_TOP_FACE - Z_RIM) - WALL_THICK, mode=Mode.SUBTRACT)

        # 5. Open North & South stepped terminal bays for top screwdriver & front wire access!
        # Clears J5, J6 (North, Y = +33.5 .. +48) and J1, J3, J4 (South, Y = -48 .. -33.5)
        bay_w = ENC_W - 2.0 * WALL_THICK - 4.0  # Preserves sturdy corner pillars!
        bay_depth = (ENC_H - hood_y) * 0.5 + 1.0
        for y_sign in (+1.0, -1.0):
            y_bay = y_sign * (hood_y * 0.5 + bay_depth * 0.5 - 0.2)
            with Locations((0.0, y_bay, Z_RIM + skirt_h * 0.5)):
                Box(bay_w, bay_depth, skirt_h + 0.4, mode=Mode.SUBTRACT)

        # 6. Top status LED light-pipe viewing slots (DI1..4, DO1..2, +5V/+3V3/RUN)
        for lx, ly, lw in [
            (-12.5, +18.0, 26.0),   # DI1..DI4 optical window
            (+18.0, +6.0, 14.0),    # DO1..DO2 relay status window
            (-2.0, -5.0, 14.0),     # +5V / +3V3 / RUN status window
        ]:
            with Locations((lx, ly, Z_TOP_FACE - WALL_THICK * 0.5)):
                Box(lw, 2.6, WALL_THICK + 0.6, mode=Mode.SUBTRACT)

        # 7. Recessed RESET (Y=+6.8) & BOOT (Y=-10.4) pinhole actuator ports on top hood
        with BuildSketch(Plane.XY.offset(Z_TOP_FACE - WALL_THICK - 0.2)):
            with Locations([(30.0, +6.8), (30.0, -10.4)]):
                Circle(radius=1.4)
        extrude(amount=WALL_THICK + 0.6, mode=Mode.SUBTRACT)

        # 8. Side passive convection ventilation louvers on East & West hood walls (Z = 37..45)
        for x_side in (-ENC_W * 0.5 + WALL_THICK * 0.5, +ENC_W * 0.5 - WALL_THICK * 0.5):
            for y_slot in (-22.0, -16.0, +16.0, +22.0):  # Keeps Y=-12..+12 RF antenna zone unbroken!
                with Locations((x_side, y_slot, 41.0)):
                    Box(WALL_THICK + 1.2, 2.2, 7.0, mode=Mode.SUBTRACT)

    part = bp.part
    part.label = "DIN_Stepped_Top_Cover"
    return part


base_housing = build_din_base_housing()
pcb_assy = build_populated_pcb_assy()
top_cover = build_din_stepped_top_cover()

# Real ISO 4762 M3x6 socket head cap screws seated flush on PCB top face (Z = Z_PCB_TOP)
screw_proto = SocketHeadCapScrew(size="M3-0.5", length=6, simple=True)
screws = []
for idx, (hx, hy) in enumerate(HOLE_LOCS, start=1):
    sc = Pos(hx, hy, Z_PCB_TOP) * screw_proto
    sc.label = f"M3x6_SHCS_{idx}"
    screws.append(sc)

# Register explicit rigid mating joints for assembly constraint verification
RigidJoint("base_to_pcb", base_housing, Location((0.0, 0.0, Z_PCB_BOT)))
RigidJoint("pcb_to_base", pcb_assy, Location((0.0, 0.0, Z_PCB_BOT)))
RigidJoint("base_to_cover", base_housing, Location((0.0, 0.0, Z_RIM)))
RigidJoint("cover_to_base", top_cover, Location((0.0, 0.0, Z_RIM)))

# Self-assertions on B-Rep bounding boxes & mating planes
assert abs(pcb_assy.bounding_box().min.Z - Z_PCB_BOT) < 1e-3, "PCB must seat flush on Z_PCB_BOT"
assert abs(top_cover.bounding_box().min.Z - Z_RIM) < 1e-3, "Cover must seat flush on Z_RIM"

result = Compound(label="ESP32S3_4Mod_DIN_Enclosure_Assy", children=[base_housing, pcb_assy, top_cover, *screws])
