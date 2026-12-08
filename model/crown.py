import argparse
import json
import math
import shutil
import sys
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--strider", required=True)
parser.add_argument("--out", required=True)
args, _ = parser.parse_known_args()
sys.path.insert(0, str(Path(args.strider) / "walker"))

import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from manifold3d import CrossSection, JoinType, Manifold, OpType  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402

import design as d  # noqa: E402

TRACK_PITCH = 6.0
REAR_N, TOP_N, FRONT_N = 9, 7, 6
TOP_Y, TOP_Z = 1.0, 34.0
REAR_Y = -16.0
FRONT_Y_TARGET = 33.0
CHAIN_SLACK = 0.5

LINK_W = 12.0
FLANGE_T = 1.0
FLANGE_GAP = 0.3
BAND_EDGE = FLANGE_T + FLANGE_GAP
TRACK_W = LINK_W + 2 * BAND_EDGE
KNUCKLE_R = 1.8
KNUCKLE_CUT = 2.15
KNUCKLE_GAP = 0.35
OUTER_KNUCKLE_W = 3.0
BAR_R = 0.95
BAR_T = 0.9
HOOK_R = BAR_R + 0.15
SLOT_W = 1.4
BED_TRIM = 0.3
GROUSER_H = 1.0
GROUSER_W = 2.0
SEAT_R = KNUCKLE_R + 0.2
TIP_CLEAR = 0.3
FLANGE_OVER = 1.0

BASE_BOTTOM = 21.5
DZ_SC = BASE_BOTTOM - d.TABLE_Z1
DISC_T = 3.0
DISC_Z0 = BASE_BOTTOM - DISC_T
TABLE_R = 36.0
ROTOR_CLEAR = 0.4
BASE_SWEEP_R = 40.0
BASE_TOP = BASE_BOTTOM + (44.17 - d.TABLE_Z1)
HEAD_BOTTOM = BASE_BOTTOM + d.SC_HEAD_BOTTOM
PITCH_Z = BASE_BOTTOM + d.SC_PITCH_AXIS_H

CROWN_M = 1.25
CROWN_Z = 46
PINION_Z = 12
CROWN_R_MID = CROWN_M * CROWN_Z / 2
CROWN_R0 = 26.0
CROWN_R1 = 32.0
CROWN_PITCH_Z = DISC_Z0 - 1.25 * CROWN_M
CROWN_TIP_Z = CROWN_PITCH_Z - CROWN_M
AXLE_Z = CROWN_PITCH_Z - CROWN_M * PINION_Z / 2
PINION_X0, PINION_X1 = CROWN_R0, CROWN_R1
GEN_BACKLASH = -0.3
RUN_BACKLASH = 0.35
GEN_ADDENDUM = 1.25

SPUR_M = 1.0
SPUR_Z = 16
SPUR_R = SPUR_M * SPUR_Z / 2
SPUR_BACKLASH = 0.4
SPUR_DEDENDUM = 1.6
assert abs(REAR_Y) == 2 * SPUR_R
G_X0, G_X1 = 36.6, 40.1

PLATE_X0, PLATE_X1 = 40.5, 43.5
TRACK_X0 = PLATE_X1 + 0.5
TRACK_X1 = TRACK_X0 + TRACK_W
HEX_AF = 6.0
HEX_UNDER = 0.1
HEX_BORE = HEX_AF + 0.3
HEX_CIRC = (HEX_AF - HEX_UNDER) / math.sqrt(3)
BEARING_R = HEX_CIRC + 0.3
SPACER_R = 4.6

DECK_TOP = DISC_Z0 - 0.3
DECK_CORE_R = CROWN_R0 - 0.8
DECK_CORE_Z0 = AXLE_Z + SPACER_R + 0.35
LOW_Z0, LOW_Z1 = 11.0, CROWN_TIP_Z - 0.4
THRUST_R = 10.0
SPINDLE_R = 3.0
FRONT_BRIDGE = (10.0, 18.0)
REAR_BRIDGE = (-33.0, -27.0)
PEG_R = 2.4
PEG_FIT = 0.1
PEG_L = 2.5
OUTER_GAP = 0.15
OUTER_T = 3.0
OUTER_X0 = TRACK_X1 + OUTER_GAP
OUTER_X1 = OUTER_X0 + OUTER_T
BRACE_POST = (-4.5, 19.5)
BRACE_POST_R = 4.0
BRACE_R = 5.0

EAR_GAP = 0.2
HEAD_X = d.SC_HEAD_HALF_W
HEAD_PLATE_T = 2.0
EAR_X0 = HEAD_X + HEAD_PLATE_T + EAR_GAP
EAR_T = 3.4
EAR_R = 13.0
YOKE_HALF_W = 8.0
YOKE_FOOT_Z = (HEAD_BOTTOM + 0.5, HEAD_BOTTOM + 3.5)

HEAD_HOLE_Z = 82.0
HEAD_HOLES_Y = (-10.3, -2.3, 5.7)
ARM_HOLE_Y = HEAD_HOLES_Y[0]
HEAD_PEG_HOLES_Y = HEAD_HOLES_Y[1:]
HEAD_PEG_R = 2.3
HEAD_PEG_L = 2.4
HEAD_HUB_R = 7.0
HEAD_LUG_R = 4.0

CLUTCH_SHIFT = 2.4
DOG_N = 3
DOG_DEG = 40.0
POCKET_DEG = 80.0
DOG_R0, DOG_R1 = 3.9, 5.3
RING_R = 5.8
RING_X0, RING_X1 = 25.4, 32.9
CASTLE_DEPTH = 3.7
POCKET_R0 = 3.7
GROOVE_X0, GROOVE_X1 = 26.4, 28.2
GROOVE_R = 4.4
TEETH_L = 1.2
DOG_X0 = 31.9
SLEEVE_X0 = 35.6
DOG_PHASE = 90.0
BRAKE_X0, BRAKE_X1 = 18.0, 21.6
BRAKE_HUB_R = 3.7
SHAFT_X0 = BRAKE_X1 + TEETH_L + 0.1
WALL_X0, WALL_X1 = 35.5, 36.4
WALL_R0, WALL_R1 = 5.6, 8.2

NEUTRAL_DEG = 8.0
STEER_DEG = 6.0
ROD_X, ROD_Y = 31.5, -30.2
ROD_W, ROD_D = 3.0, 2.8
LEVER_L = -ROD_Y
PIN_R = 1.0
PIN_CLEAR = 0.2
ROD_PIN_X0 = HEAD_X + 0.1
BOT_PIN_X = ROD_X + ROD_W / 2 - PIN_R
BOT_PIN_Z = 6.0
ROD_TRAVEL = LEVER_L * math.tan(math.radians(STEER_DEG))
SLOT_K = CLUTCH_SHIFT / ROD_TRAVEL
BRACKET_MARGIN = 1.4
FORK_X = 28.0
FORK_Y0, FORK_Y1 = -26.6, -23.6
FORK_Z0, FORK_Z1 = 7.0, 10.0
BRACKET_Y1 = FORK_Y0 + 2.0
BOT_PIN_Y1 = BRACKET_Y1 + 1.8
TINE_X0, TINE_X1 = GROOVE_X0 + 0.2, GROOVE_X1 - 0.2
TINE_Z0, TINE_Z1 = AXLE_Z - 7.0, AXLE_Z + 1.5
TINE_PRONG = 1.0
ROD_DWELL_UP, ROD_DWELL_DN = 1.6, 0.6
RING_LOAD_SHIFT = -1.2
TINE_R = GROOVE_R + 0.2
ROD_SLOT_PAD = 0.2
ROD_STUD = (35.5, 13.0)
DECK_BED_Z = AXLE_Z - WALL_R1

BASE_HOLES = [(-16.0, 28.0), (16.0, 28.0), (-16.0, -20.0), (16.0, -20.0)]
BASE_HOLE_R = 4.86 / 2
POST_R = BASE_HOLE_R - 0.1
POST_INTO = 4.0
POST_CHAMFER = 0.6



def pin_radius(n: int) -> float:
    return TRACK_PITCH / (2 * math.sin(math.pi / n))


PIN_LINE_Z = AXLE_Z - pin_radius(REAR_N)


def wheel_specs(front_y: float) -> list:
    return [
        dict(name="top", y=TOP_Y, z=TOP_Z, n=TOP_N, pin_r=pin_radius(TOP_N)),
        dict(name="front", y=front_y, z=PIN_LINE_Z + pin_radius(FRONT_N), n=FRONT_N, pin_r=pin_radius(FRONT_N)),
        dict(name="rear", y=REAR_Y, z=AXLE_Z, n=REAR_N, pin_r=pin_radius(REAR_N)),
    ]


def pin_curve(wheels: list, step: float = 0.02) -> np.ndarray:
    pts = []
    for w in wheels:
        a = np.linspace(0, 2 * math.pi, 3600, endpoint=False)
        pts.append(np.column_stack([w["y"] + w["pin_r"] * np.cos(a), w["z"] + w["pin_r"] * np.sin(a)]))
    pts = np.vstack(pts)
    poly = pts[ConvexHull(pts).vertices][::-1]
    closed = np.vstack([poly, poly[:1]])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(closed, axis=0), axis=1))])
    grid = np.arange(0, s[-1], step)
    out = np.column_stack([np.interp(grid, s, closed[:, 0]), np.interp(grid, s, closed[:, 1])])
    mid_y = (wheels[1]["y"] + wheels[2]["y"]) / 2
    bottom = int(np.argmin(np.abs(out[:, 0] - mid_y) + 100 * (out[:, 1] > out[:, 1].min() + 0.5)))
    return np.roll(out, -bottom, axis=0)


def walk_pins(curve: np.ndarray, start: int, count: int):
    n = len(curve)
    step = float(np.linalg.norm(curve[1] - curve[0]))
    window = int(2 * TRACK_PITCH / step)
    pins = [curve[start % n]]
    idx = float(start)
    for _ in range(count):
        base = int(math.floor(idx)) + 1
        cand = curve[np.arange(base, base + window) % n]
        dist = np.linalg.norm(cand - pins[-1], axis=1)
        j = base + int(np.argmax(dist >= TRACK_PITCH))
        a, b = curve[(j - 1) % n], curve[j % n]
        da, db = np.linalg.norm(a - pins[-1]), np.linalg.norm(b - pins[-1])
        f = (TRACK_PITCH - da) / (db - da)
        pins.append(a + f * (b - a))
        idx = j - 1 + f
    return pins[:count], (idx - start - n) * step


def solve_front_y(count: int) -> float:
    lo, hi = 10.0, 80.0
    for _ in range(36):
        mid = (lo + hi) / 2
        _, over = walk_pins(pin_curve(wheel_specs(mid)), 0, count)
        lo, hi = (mid, hi) if over > CHAIN_SLACK else (lo, mid)
    return (lo + hi) / 2


def choose_layout():
    guess = pin_curve(wheel_specs(FRONT_Y_TARGET))
    est = int(round(len(guess) * 0.02 / TRACK_PITCH))
    best = None
    for count in range(est - 3, est + 4):
        y = solve_front_y(count)
        if best is None or abs(y - FRONT_Y_TARGET) < abs(best[1] - FRONT_Y_TARGET):
            best = (count, y)
    return best


LINKS_PER_SIDE, FRONT_Y = choose_layout()
WHEELS = wheel_specs(FRONT_Y)
WHEEL = {w["name"]: w for w in WHEELS}
CURVE = pin_curve(WHEELS)
CURVE_STEP = float(np.linalg.norm(CURVE[1] - CURVE[0]))


def along_x(shape: Manifold) -> Manifold:
    return d.apply(shape, d.AXIS_Z_TO_X)


def polar(r: float, a: float):
    return (r * math.cos(a), r * math.sin(a))


def inv(a: float) -> float:
    return math.tan(a) - a


def spur_section(z: int, phase: float, module: float, backlash: float, dedendum: float = 1.25, addendum: float = 1.0) -> CrossSection:
    alpha = math.radians(20.0)
    r = module * z / 2
    rb = r * math.cos(alpha)
    ra = r + addendum * module
    rf = r - dedendum * module
    psi_p = math.pi / (2 * z) - backlash / (4 * r)

    def half(rho: float) -> float:
        return psi_p + inv(alpha) - inv(math.acos(min(1.0, rb / rho)))

    radii = np.linspace(max(rb, rf), ra, 14)
    pts = []
    for k in range(z):
        c = phase + 2 * math.pi * k / z
        if rf < rb:
            pts.append(polar(rf, c - half(rb)))
        pts += [polar(rho, c - half(rho)) for rho in radii]
        pts += [polar(rho, c + half(rho)) for rho in radii[::-1]]
        if rf < rb:
            pts.append(polar(rf, c + half(rb)))
        pts += [polar(rf, c + math.pi / z + t) for t in np.linspace(-0.4, 0.4, 5) * (math.pi / z - half(rb))]
    return CrossSection([pts])


def angle_of(v) -> float:
    return math.atan2(v[1], v[0])


def wrap(a: float, period: float) -> float:
    return (a + period / 2) % period - period / 2


def wheel_phase(w: dict, pins) -> tuple:
    c = np.array((w["y"], w["z"]))
    seated = [p for p in pins if abs(np.linalg.norm(p - c) - w["pin_r"]) < 0.02]
    pa = 2 * math.pi / w["n"]
    psi = angle_of(seated[0] - c)
    err = max(abs(wrap(angle_of(p - c) - psi, pa)) for p in seated)
    return psi, len(seated), math.degrees(err)


def rotate2(q: np.ndarray, a: float) -> np.ndarray:
    return np.array((math.cos(a) * q[0] - math.sin(a) * q[1], math.sin(a) * q[0] + math.cos(a) * q[1]))


def sprocket_section(n: int, psi: float) -> CrossSection:
    r = pin_radius(n)
    pa = 2 * math.pi / n
    sec = d.circle(r * math.cos(math.pi / n) - TIP_CLEAR, 0, 0, 160)
    seats = [np.array(polar(r, psi + k * pa)) for k in range(n)]
    for k, p in enumerate(seats):
        sec -= d.circle(SEAT_R, p[0], p[1], 48)
        for nb in (seats[k - 1], seats[(k + 1) % n]):
            q = p - nb
            sign = 1.0 if np.linalg.norm(nb + rotate2(q, 1e-3)) > r else -1.0
            prev = None
            for phi in np.linspace(0, 1.2 * pa, 9):
                cur = d.circle(SEAT_R, *(nb + rotate2(q, sign * phi)), 32)
                if prev is not None:
                    sec -= d.hull2(prev, cur)
                prev = cur
    return sec


def wheel_solid(n: int, psi: float) -> Manifold:
    flange = d.circle(pin_radius(n) + FLANGE_OVER, 0, 0, 160)
    teeth = d.plate_yz(sprocket_section(n, psi), TRACK_X0 + FLANGE_T - 0.01, TRACK_X1 - FLANGE_T + 0.01)
    return teeth + d.plate_yz(flange, TRACK_X0, TRACK_X0 + FLANGE_T) + d.plate_yz(flange, TRACK_X1 - FLANGE_T, TRACK_X1)


def hex_bore(x0: float, x1: float) -> Manifold:
    return d.apply(d.hexagon(HEX_BORE).extrude(x1 - x0 + 2), d.AXIS_Z_TO_X).translate((x0 - 1, 0, 0))


def hex_shaft(x0: float, x1: float, tip_in: bool, tip_out: bool, out_clear: float = d.END_GAP + 0.15,
              in_clear: float = d.END_GAP + 0.15) -> Manifold:
    shaft = d.apply(d.hexagon(HEX_AF - HEX_UNDER).extrude(x1 - x0), d.AXIS_Z_TO_X).translate((x0, 0, 0))
    tip = along_x(d.grooved_pin(0, in_clear))
    if tip_out:
        shaft += along_x(d.grooved_pin(0, out_clear)).translate((x1 - 0.01, 0, 0))
    if tip_in:
        shaft += tip.mirror((1, 0, 0)).translate((x0 + 0.01, 0, 0))
    return shaft


def idler_part(name: str, psi: float) -> Manifold:
    return wheel_solid(WHEEL[name]["n"], psi) - d.cyl_x(d.STUD_R + d.HOLE_FIT, TRACK_X0 - 1, TRACK_X1 + 1)


def rear_sprocket(psi: float) -> Manifold:
    return wheel_solid(REAR_N, psi) - hex_bore(TRACK_X0, TRACK_X1)


def spur_gear(phase: float, x0: float, x1: float) -> Manifold:
    return d.plate_yz(spur_section(SPUR_Z, phase, SPUR_M, SPUR_BACKLASH, SPUR_DEDENDUM), x0, x1) - hex_bore(x0, x1)


def spur_hub_gear(spur_right: Manifold) -> Manifold:
    hub = d.cyl_x(SPACER_R, -G_X0 - 0.01, PINION_X0 - 0.1, 0, AXLE_Z)
    return spur_right.mirror((1, 0, 0)) + hub - hex_bore(-G_X1, PINION_X0).translate((0, 0, AXLE_Z))


def pinion_section(phase: float, backlash: float, addendum: float = 1.0) -> CrossSection:
    return spur_section(PINION_Z, phase, CROWN_M, backlash, addendum=addendum).translate((0, AXLE_Z))


def pinion_part(phase: float) -> Manifold:
    teeth = d.plate_yz(pinion_section(phase, RUN_BACKLASH), PINION_X0, PINION_X1)
    hub = d.cyl_x(5.0, PINION_X1 - 0.01, G_X0 - 0.1, 0, AXLE_Z)
    return teeth + hub - hex_bore(PINION_X0, G_X0).translate((0, 0, AXLE_Z))


def about_axle(phi: float) -> np.ndarray:
    return d.translation(0, 0, AXLE_Z) @ d.rot_x(phi) @ d.translation(0, 0, -AXLE_Z)


def crown_cut(n_poses: int = 72) -> Manifold:
    gen = d.plate_yz(pinion_section(0.0, GEN_BACKLASH, GEN_ADDENDUM), PINION_X0 - 2.0, PINION_X1 + 2.0)
    gen = gen ^ d.box(PINION_X0 - 3, PINION_X1 + 3, -12, 12, CROWN_TIP_Z - 0.6, DISC_Z0 + 0.5)
    tooth = 2 * math.pi / PINION_Z
    poses = []
    for k in range(n_poses):
        phi = tooth * (k / n_poses - 0.5) * 2.4
        poses.append(d.apply(gen, d.rot_z(phi * PINION_Z / CROWN_Z) @ about_axle(phi)))
    return Manifold.batch_boolean(poses, OpType.Add)


def turntable(cut_poses: int = 72) -> Manifold:
    disc = d.cyl(TABLE_R, DISC_Z0, BASE_BOTTOM, 160)
    ring = d.cyl(CROWN_R1, CROWN_TIP_Z, DISC_Z0 + 0.01, 192) - d.cyl(CROWN_R0, CROWN_TIP_Z - 1, DISC_Z0 + 0.02, 192)
    cut = crown_cut(cut_poses)
    cuts = Manifold.batch_boolean([d.apply(cut, d.rot_z(2 * math.pi * j / CROWN_Z)) for j in range(CROWN_Z)], OpType.Add)
    body = disc + (ring - cuts)
    body -= d.cyl(SPINDLE_R + d.HOLE_FIT, DISC_Z0 - 1, BASE_BOTTOM - 0.8)
    for x, y in BASE_HOLES:
        body += base_post().translate((x, y, 0))
    return body


def base_post() -> Manifold:
    top = BASE_BOTTOM + POST_INTO
    shaft = d.cyl(POST_R, BASE_BOTTOM - 0.01, top - POST_CHAMFER)
    tip = Manifold.cylinder(POST_CHAMFER, POST_R, POST_R - POST_CHAMFER, 64).translate((0, 0, top - POST_CHAMFER - 0.01))
    return shaft + tip


def deck() -> Manifold:
    core = d.cyl(DECK_CORE_R, DECK_CORE_Z0, DECK_TOP, 128)
    core += d.cyl(THRUST_R, DECK_TOP - 0.01, DISC_Z0)
    core += d.cyl(SPINDLE_R, DISC_Z0 - 0.01, BASE_BOTTOM - 1.0)
    low = Manifold()
    for y0, y1 in (FRONT_BRIDGE, REAR_BRIDGE):
        low += d.box(-PLATE_X0, PLATE_X0, y0, y1, LOW_Z0, LOW_Z1)
    low += d.box(-6, 6, REAR_BRIDGE[0], -DECK_CORE_R + 2, LOW_Z0, LOW_Z1)
    pegs = Manifold()
    for y0, y1 in (FRONT_BRIDGE, REAR_BRIDGE):
        for sx in (1, -1):
            x0, x1 = sorted((sx * (PLATE_X0 - 0.01), sx * (PLATE_X0 + PEG_L)))
            pegs += d.cyl_x(PEG_R, x0, x1, (y0 + y1) / 2, (LOW_Z0 + LOW_Z1) / 2)
    pegs ^= d.box(-60, 60, -60, 60, LOW_Z0, LOW_Z1)
    clutch = brake_block() + thrust_wall()
    deck_shape = core + low + pegs + clutch + clutch.mirror((1, 0, 0))
    return deck_shape - rod_notch() + rod_stud()


def rod_stud() -> Manifold:
    x, z = ROD_STUD
    to_minus_y = d.mat([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])
    return d.apply(d.grooved_pin(0, d.END_GAP + 0.15), to_minus_y).translate((x, REAR_BRIDGE[0] + 0.01, z))


def rod_clip_disc() -> Manifold:
    x, z = ROD_STUD
    y1 = REAR_BRIDGE[0] - d.END_GAP - 0.15
    disc = d.cyl(d.CLIP_R_OUT, y1 - d.CLIP_T, y1) - d.cyl(d.STUD_R - d.GROOVE_DEPTH + 0.05, y1 - 2, y1 + 1)
    return d.apply(disc, d.translation(x, 0, z) @ d.rot_x(-math.pi / 2))


def peg_holes(points) -> Manifold:
    holes = Manifold()
    for y, z in points:
        holes += d.cyl_x(PEG_R + PEG_FIT, PLATE_X0 - 1, PLATE_X1 + 1, y, z)
    return holes


YOKE_PEGS = [(-YOKE_HALF_W / 2, sum(YOKE_FOOT_Z) / 2), (YOKE_HALF_W / 2, sum(YOKE_FOOT_Z) / 2)]
DECK_PEGS = [((y0 + y1) / 2, (LOW_Z0 + LOW_Z1) / 2) for y0, y1 in (FRONT_BRIDGE, REAR_BRIDGE)]


def plate_section() -> CrossSection:
    circles = [d.circle(6.5, 0, AXLE_Z), d.circle(6.5, REAR_Y, AXLE_Z), d.circle(6.0, TOP_Y, TOP_Z),
               d.circle(5.0, WHEEL["front"]["y"], WHEEL["front"]["z"])]
    for y0, y1 in (FRONT_BRIDGE, REAR_BRIDGE):
        circles.append(d.rect(y0, y1, LOW_Z0, LOW_Z1))
    circles.append(d.rect(-YOKE_HALF_W, YOKE_HALF_W, YOKE_FOOT_Z[0] - 2, YOKE_FOOT_Z[1] + 1))
    return d.hull2(*circles)


def side_plate() -> Manifold:
    section = plate_section()
    section -= d.circle(BEARING_R, 0, AXLE_Z)
    section -= d.circle(BEARING_R, REAR_Y, AXLE_Z)
    plate = d.plate_yz(section, PLATE_X0, PLATE_X1)
    plate -= peg_holes(YOKE_PEGS + DECK_PEGS)
    for name in ("top", "front"):
        w = WHEEL[name]
        shoulder = d.cyl_x(d.STUD_R + 1.5, PLATE_X1 - 0.01, TRACK_X0 - 0.15, w["y"], w["z"])
        pin = along_x(d.grooved_pin(0, TRACK_W + d.END_GAP + 0.15)).translate((TRACK_X0 - 0.15, w["y"], w["z"]))
        plate += shoulder + pin
    y, z = BRACE_POST
    plate += d.cyl_x(BRACE_POST_R, PLATE_X1 - 0.01, OUTER_X0, y, z)
    plate += along_x(d.grooved_pin(0, OUTER_T + d.END_GAP + 0.15)).translate((OUTER_X0 - 0.01, y, z))
    return plate


def outer_brace() -> Manifold:
    y, z = BRACE_POST
    section = d.hull2(d.circle(BRACE_R, REAR_Y, AXLE_Z), d.circle(BRACE_R, y, z))
    section -= d.circle(d.STUD_R + d.HOLE_FIT, REAR_Y, AXLE_Z)
    section -= d.circle(d.STUD_R + 0.1, y, z)
    return d.plate_yz(section, OUTER_X0, OUTER_X1)


def yoke_arm() -> Manifold:
    foot = d.box(EAR_X0 + EAR_T - 0.01, PLATE_X0, -YOKE_HALF_W, YOKE_HALF_W, *YOKE_FOOT_Z)
    bar = d.box(EAR_X0, EAR_X0 + EAR_T, -YOKE_HALF_W, YOKE_HALF_W, YOKE_FOOT_Z[0], PITCH_Z)
    pad = d.cyl_x(EAR_R, EAR_X0, EAR_X0 + EAR_T, 0, PITCH_Z)
    pegs = Manifold()
    for y, z in YOKE_PEGS:
        pegs += d.cyl_x(PEG_R, PLATE_X0 - 0.01, PLATE_X0 + PEG_L, y, z)
    return foot + bar + pad + pegs


def sectors(r0: float, r1: float, width_deg: float, phase_deg: float) -> CrossSection:
    out = CrossSection()
    half = math.radians(width_deg) / 2
    for k in range(DOG_N):
        c = math.radians(phase_deg + 360.0 * k / DOG_N)
        out += d.polygon([(0.0, 0.0)] + [polar(r1 * 1.6, c - half + 2 * half * i / 24) for i in range(25)])
    return out ^ (d.circle(r1, 0, 0) - d.circle(r0, 0, 0))


def at_rear(shape: Manifold) -> Manifold:
    return shape.translate((0, REAR_Y, AXLE_Z))


def clutch_ring() -> Manifold:
    ring = d.cyl_x(RING_R, RING_X0, RING_X1)
    ring -= d.plate_yz(sectors(POCKET_R0, RING_R + 1, POCKET_DEG, DOG_PHASE), RING_X1 - CASTLE_DEPTH, RING_X1 + 1)
    ring -= d.cyl_x(RING_R + 1, GROOVE_X0, GROOVE_X1) - d.cyl_x(GROOVE_R, GROOVE_X0 - 1, GROOVE_X1 + 1)
    ring += d.plate_yz(sectors(DOG_R0, DOG_R1, DOG_DEG, DOG_PHASE + 60), RING_X0 - TEETH_L, RING_X0 + 0.01)
    return at_rear(ring - hex_bore(RING_X0 - TEETH_L, RING_X1))


def spur_dog(phase: float) -> Manifold:
    gear = d.plate_yz(spur_section(SPUR_Z, phase, SPUR_M, SPUR_BACKLASH, SPUR_DEDENDUM), G_X0, G_X1)
    gear += d.cyl_x(DOG_R1, SLEEVE_X0, G_X0 + 0.01)
    gear += d.plate_yz(sectors(DOG_R0, DOG_R1, DOG_DEG, DOG_PHASE), DOG_X0, SLEEVE_X0 + 0.01)
    return at_rear(gear - d.cyl_x(BEARING_R, DOG_X0 - 1, G_X1 + 1))


def brake_block() -> Manifold:
    block = d.cyl_x(RING_R, BRAKE_X0, BRAKE_X1)
    block += d.cyl_x(BRAKE_HUB_R, BRAKE_X1 - 0.01, BRAKE_X1 + TEETH_L)
    block += d.plate_yz(sectors(DOG_R0, DOG_R1, DOG_DEG, DOG_PHASE), BRAKE_X1 - 0.01, BRAKE_X1 + TEETH_L)
    block = at_rear(block)
    rib = d.box(BRAKE_X0, BRAKE_X1, REAR_Y - RING_R, REAR_Y + RING_R, DECK_BED_Z, LOW_Z1)
    rib += d.box(BRAKE_X0, BRAKE_X1, REAR_Y - RING_R, REAR_Y + RING_R, AXLE_Z, DECK_CORE_Z0 + 1.5) ^ d.cyl(DECK_CORE_R, AXLE_Z, DECK_TOP, 128)
    return block + rib - d.cyl_x(d.STUD_R + d.HOLE_FIT, BRAKE_X0 - 1, BRAKE_X1 + TEETH_L + 1, REAR_Y, AXLE_Z)


def thrust_wall() -> Manifold:
    outline = d.circle(WALL_R1, REAR_Y, AXLE_Z) + d.rect(REAR_Y - WALL_R1, REAR_Y + WALL_R1, DECK_BED_Z, AXLE_Z)
    opening = d.circle(WALL_R0, REAR_Y, AXLE_Z) + d.rect(REAR_Y - WALL_R0, REAR_Y + WALL_R0, DECK_BED_Z - 1, AXLE_Z)
    wall = d.plate_yz(outline - opening, WALL_X0, WALL_X1)
    strut_z0 = bracket_top() + 0.35
    wall += d.box(ROD_X + ROD_W / 2 + 0.4, WALL_X1, REAR_BRIDGE[0], REAR_Y - 6.0, strut_z0, LOW_Z1)
    return wall


def rod_notch() -> Manifold:
    pad = ROD_SLOT_PAD
    notch = d.box(ROD_X - ROD_W / 2 - pad, ROD_X + ROD_W / 2 + pad, REAR_BRIDGE[0] - 1, ROD_Y + ROD_D / 2 + pad, LOW_Z0 - 1, LOW_Z1 + 1)
    pin_top = BOT_PIN_Z + ROD_TRAVEL + ROD_DWELL_UP + PIN_R + 0.35
    notch += d.box(BOT_PIN_X - PIN_R - 0.4, BOT_PIN_X + PIN_R + 0.4, REAR_BRIDGE[0] - 1, REAR_BRIDGE[1] + 1, LOW_Z0 - 1, pin_top)
    return notch


def about_pitch(a: float) -> np.ndarray:
    return d.translation(0, 0, PITCH_Z) @ d.rot_x(a) @ d.translation(0, 0, -PITCH_Z)


def head_plate(lever: bool) -> Manifold:
    lugs = [d.circle(HEAD_LUG_R, y, HEAD_HOLE_Z) for y in HEAD_PEG_HOLES_Y]
    plate = d.plate_yz(d.hull2(d.circle(HEAD_HUB_R, 0, PITCH_Z), *lugs), HEAD_X, HEAD_X + HEAD_PLATE_T)
    for y in HEAD_PEG_HOLES_Y:
        plate += d.cyl_x(HEAD_PEG_R, HEAD_X - HEAD_PEG_L, HEAD_X + 0.01, y, HEAD_HOLE_Z)
    if lever:
        tip = LEVER_L + 1.2
        arm = d.hull2(d.circle(4.5, 0, PITCH_Z), d.circle(PIN_R + PIN_CLEAR + 1.4, -tip, PITCH_Z))
        slot_r = PIN_R + PIN_CLEAR
        arm -= d.hull2(d.circle(slot_r, -(LEVER_L - 0.3), PITCH_Z), d.circle(slot_r, -(tip + 6), PITCH_Z))
        plate += d.apply(d.plate_yz(arm, HEAD_X, HEAD_X + HEAD_PLATE_T), about_pitch(-math.radians(NEUTRAL_DEG)))
    return plate


def rod_dz(alpha: float) -> float:
    return -LEVER_L * math.tan(alpha)


def bar_shift(alpha: float) -> float:
    return max(-CLUTCH_SHIFT, min(CLUTCH_SHIFT, SLOT_K * rod_dz(alpha)))


def steer_rod() -> Manifold:
    z0, z1 = BOT_PIN_Z - PIN_R - 0.4, PITCH_Z + PIN_R + 0.6
    rod = d.box(ROD_X - ROD_W / 2, ROD_X + ROD_W / 2, ROD_Y - ROD_D / 2, ROD_Y + ROD_D / 2, z0, z1)
    rod += d.cyl_x(PIN_R, ROD_PIN_X0, ROD_X, ROD_Y, PITCH_Z)
    rod += d.apply(d.cyl(PIN_R, ROD_Y, BOT_PIN_Y1), d.translation(BOT_PIN_X, 0, BOT_PIN_Z) @ d.rot_x(-math.pi / 2))
    return rod


def bracket_ends():
    lo = (BOT_PIN_X + CLUTCH_SHIFT, BOT_PIN_Z - ROD_TRAVEL)
    hi = (BOT_PIN_X - CLUTCH_SHIFT, BOT_PIN_Z + ROD_TRAVEL)
    return [(lo[0], lo[1] - ROD_DWELL_DN), lo, hi, (hi[0], hi[1] + ROD_DWELL_UP)]


def bracket_top() -> float:
    return max(z for _, z in bracket_ends()) + PIN_R + PIN_CLEAR + BRACKET_MARGIN


def pitch_limits_deg():
    return (NEUTRAL_DEG - math.degrees(math.atan((ROD_TRAVEL + ROD_DWELL_UP) / LEVER_L)),
            NEUTRAL_DEG + math.degrees(math.atan((ROD_TRAVEL + ROD_DWELL_DN) / LEVER_L)))


def fork_bar() -> Manifold:
    bar = d.box(-FORK_X, FORK_X, FORK_Y0, FORK_Y1, FORK_Z0, FORK_Z1)
    tine = d.rect(FORK_Y0, REAR_Y + TINE_R + TINE_PRONG, TINE_Z0, TINE_Z1)
    tine -= d.circle(TINE_R, REAR_Y, AXLE_Z) + d.rect(REAR_Y - TINE_R, REAR_Y + TINE_R, AXLE_Z, TINE_Z1 + 1)
    for sx in (1, -1):
        x0, x1 = sorted((sx * TINE_X0, sx * TINE_X1))
        bar += d.plate_yz(tine, x0, x1)
    ends = bracket_ends()
    slot_r = PIN_R + PIN_CLEAR
    section = d.hull2(*[d.circle(slot_r + BRACKET_MARGIN, x, z) for x, z in ends])
    section += d.rect(FORK_X - 1.5, ends[2][0], FORK_Z0, FORK_Z1)
    for a, b in zip(ends, ends[1:]):
        section -= d.hull2(d.circle(slot_r, *a), d.circle(slot_r, *b))
    to_xz = d.mat([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]])
    bar += d.apply(section.extrude(BRACKET_Y1 - FORK_Y0), to_xz).translate((0, FORK_Y0, 0))
    spur_room = d.cyl_x(SPUR_R + SPUR_M + 0.4, G_X0 - CLUTCH_SHIFT - 0.4, G_X1 + CLUTCH_SHIFT, REAR_Y, AXLE_Z)
    return bar - spur_room


def track_link() -> Manifold:
    knuckles = d.circle(KNUCKLE_R, 0, 0) + d.circle(KNUCKLE_R, TRACK_PITCH, 0)
    body = knuckles + d.rect(0, TRACK_PITCH, 0, KNUCKLE_R)
    cut0, cut1 = d.circle(KNUCKLE_CUT, 0, 0), d.circle(KNUCKLE_CUT, TRACK_PITCH, 0)
    ox, gap, w = OUTER_KNUCKLE_W, KNUCKLE_GAP, LINK_W
    hook = body - cut1 - d.circle(HOOK_R, 0, 0) - d.rect(-SLOT_W / 2, SLOT_W / 2, -KNUCKLE_R - 1, 0)
    link = d.plate_yz(body - cut0 - cut1, 0, w)
    link += d.plate_yz(hook, ox + gap, w - ox - gap)
    link += d.plate_yz(body - cut0, 0, ox) + d.plate_yz(body - cut0, w - ox, w)
    link += d.plate_yz(link_bar(), ox - 0.01, w - ox + 0.01)
    link += d.box(0, w, TRACK_PITCH / 2 - GROUSER_W / 2, TRACK_PITCH / 2 + GROUSER_W / 2, KNUCKLE_R - 0.05, KNUCKLE_R + GROUSER_H)
    link -= d.box(-1, w + 1, -KNUCKLE_R - 1, TRACK_PITCH + KNUCKLE_R + 1, -KNUCKLE_R - 1, -KNUCKLE_R + BED_TRIM)
    return link


def link_bar():
    return d.circle(BAR_R, TRACK_PITCH, 0) ^ d.rect(TRACK_PITCH - BAR_R - 1, TRACK_PITCH + BAR_R + 1, -BAR_T / 2, BAR_T / 2)


def joint_frame(deg: float, slide: float = 0.0) -> np.ndarray:
    a = math.radians(deg)
    return d.mat([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), TRACK_PITCH + slide], [0, math.sin(a), math.cos(a), 0]])


def lock_margin(deg: float) -> float:
    pts = np.vstack([np.asarray(p) for p in link_bar().to_polygons()]) - (TRACK_PITCH, 0)
    a = math.radians(deg)
    return float(np.max(np.abs(pts @ np.array((math.cos(a), math.sin(a)))))) - SLOT_W / 2


def joint_angles(pins) -> list:
    out = []
    for k in range(len(pins)):
        p, q, r = pins[k], pins[(k + 1) % len(pins)], pins[(k + 2) % len(pins)]
        t, u = q - p, r - q
        out.append(math.degrees(math.atan2(t[0] * u[1] - t[1] * u[0], t @ u)))
    return out


def link_lock_check(link: Manifold, pins, bends: dict) -> dict:
    windows, start = [], None
    for deg in range(-180, 181):
        if lock_margin(deg) <= 0 and start is None:
            start = deg
        if lock_margin(deg) > 0 and start is not None:
            windows.append([start, deg - 1])
            start = None
    joints = joint_angles(pins)
    back = 0
    while back + 1 in bends and bends[back + 1] <= 0.01:
        back += 1
    fold = 0
    while fold - 1 in bends and bends[fold - 1] <= 0.01:
        fold -= 1
    slide = max(overlap(link, d.apply(link, joint_frame(-90, s / 10))) for s in range(0, 27))
    return dict(
        slot_mm=SLOT_W, bar_mm=[2 * BAR_R, BAR_T], hook_bore_mm=2 * HOOK_R,
        unlock_windows_deg=windows, bend_free_deg=[fold, back],
        chain_joint_deg=[round(min(joints), 1), round(max(joints), 1)],
        min_lock_margin_mm=round(min(lock_margin(a) for a in joints), 3),
        straight_lock_margin_mm=round(lock_margin(0), 3),
        insertion_slide_max_overlap_mm3=round(slide, 4),
        all_joints_locked=all(lock_margin(a) > 0 for a in joints),
        back_bend_stops_before_unlock=all(back < w[0] for w in windows if w[0] > 0),
        assembly_fold_reachable=any(lo <= -90 <= hi for lo, hi in windows) and fold <= -90,
    )


def link_frame(p, q, x0: float) -> np.ndarray:
    t = (q - p) / np.linalg.norm(q - p)
    nrm = np.array((-t[1], t[0]))
    return d.mat([[1, 0, 0, x0], [0, t[0], nrm[0], p[0]], [0, t[1], nrm[1], p[1]]])


def chain_pins(shift_mm: float = 0.0):
    return walk_pins(CURVE, int(round(shift_mm / CURVE_STEP)), LINKS_PER_SIDE)


def chain_world(link: Manifold, pins) -> list:
    return [d.apply(link, link_frame(pins[k], pins[(k + 1) % len(pins)], TRACK_X0 + BAND_EDGE)) for k in range(len(pins))]


def bend_test(link: Manifold) -> dict:
    out = {}
    for deg in range(-180, 181):
        out[deg] = round((link ^ d.apply(link, joint_frame(deg))).volume(), 3)
    return out


def lay_flat(shape: Manifold) -> np.ndarray:
    along_y = d.mat([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]])
    best = None
    for k in range(12):
        m = along_y @ d.rot_x(math.pi / 6 * k / 2)
        box = d.apply(shape, m).bounding_box()
        if best is None or box[5] - box[2] < best[0] - 1e-6:
            best = (box[5] - box[2], m)
    return best[1]


def bed_contact_mm2(shape: Manifold, m: np.ndarray) -> float:
    s = d.apply(shape, m)
    z0 = s.bounding_box()[2]
    return (s ^ d.box(-500, 500, -500, 500, z0 - 1, z0 + 0.2)).volume() / 0.2


def at_side(shape: Manifold, side: int) -> Manifold:
    return shape if side > 0 else shape.mirror((1, 0, 0))


def overlap(a: Manifold, b: Manifold) -> float:
    box_a, box_b = a.bounding_box(), b.bounding_box()
    if any(box_a[i] > box_b[i + 3] or box_b[i] > box_a[i + 3] for i in range(3)):
        return 0.0
    return (a ^ b).volume()


def hit(a_name, a, b_name, b, min_vol):
    vol = overlap(a, b)
    if vol <= min_vol:
        return None
    box = (a ^ b).bounding_box()
    if vol < 0.2 and min(box[3] - box[0], box[4] - box[1], box[5] - box[2]) <= 0.05:
        return None
    return (a_name, b_name, round(vol, 3), [round(v, 1) for v in box])


def min_gap2(a: CrossSection, b: CrossSection) -> float:
    if (a ^ b).area() > 1e-6:
        return -1.0
    lo, hi = 0.0, 1.0
    for _ in range(18):
        mid = (lo + hi) / 2
        if (a.offset(mid, JoinType.Round, 2.0, 32) ^ b).area() > 1e-6:
            hi = mid
        else:
            lo = mid
    return lo


def first_contact(hits, step: float = 0.25, limit: float = 20.0):
    lo, deg = 0.0, step
    while deg <= limit and not hits(deg):
        lo, deg = deg, deg + step
    if deg > limit:
        return None
    hi = deg
    while hi - lo > 0.01:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if hits(mid) else (mid, hi)
    return hi


def spur_phases():
    beta = angle_of(np.array((REAR_Y, 0.0)))
    return beta, beta + math.pi + math.pi / SPUR_Z


def spur_check() -> dict:
    p1, p2 = spur_phases()
    out = {}
    for shift in (-0.3, 0.0, 0.3):
        gaps = []
        for k in range(12):
            t = 2 * math.pi / SPUR_Z * k / 12
            a = spur_section(SPUR_Z, p1 + t, SPUR_M, SPUR_BACKLASH, SPUR_DEDENDUM)
            b = spur_section(SPUR_Z, p2 - t, SPUR_M, SPUR_BACKLASH, SPUR_DEDENDUM).translate((REAR_Y - shift, 0))
            gaps.append(min_gap2(a, b))
        out[f"shift_{shift:+.1f}"] = round(min(gaps), 3)
    return out


def crown_check(table: Manifold) -> dict:
    pin = d.plate_yz(pinion_section(0.0, RUN_BACKLASH), PINION_X0, PINION_X1)
    pin = pin ^ d.box(PINION_X0 - 1, PINION_X1 + 1, -12, 12, CROWN_TIP_Z - 1, DISC_Z0 + 1)
    ring = table ^ d.box(-40, 40, -40, 40, CROWN_TIP_Z - 1, DISC_Z0 + 0.005)
    tooth = 2 * math.pi / PINION_Z
    worst = 0.0
    for k in range(16):
        phi = tooth * k / 16
        moved = d.apply(pin, about_axle(phi))
        crown = d.apply(ring, d.rot_z(-phi * PINION_Z / CROWN_Z))
        worst = max(worst, overlap(moved, crown))
    play = {}
    for sign, key in ((1, "plus"), (-1, "minus")):
        firsts = []
        for k in range(16):
            phi0 = tooth * k / 16
            crown = d.apply(ring, d.rot_z(-phi0 * PINION_Z / CROWN_Z))
            firsts.append(first_contact(lambda deg: overlap(d.apply(pin, about_axle(phi0 + sign * math.radians(deg))), crown) > 0.001))
        first = None if None in firsts else min(firsts)
        play[key + "_deg"] = None if first is None else round(first, 2)
        play[key + "_mm_at_pitch"] = None if first is None else round(math.radians(first) * CROWN_M * PINION_Z / 2, 3)
    wrong_sign = overlap(d.apply(pin, about_axle(tooth / 4)), d.apply(ring, d.rot_z(tooth / 4 * PINION_Z / CROWN_Z)))
    return dict(max_overlap_mm3_over_one_tooth=round(worst, 4), pinion_free_play=play,
                wrong_sign_overlap_mm3=round(wrong_sign, 2),
                ratio=round(CROWN_Z / PINION_Z, 3), crown_r=[round(CROWN_R0, 2), round(CROWN_R1, 2)],
                axle_z=round(AXLE_Z, 2))


def engagement(w: dict, pins, shape_fn, link: Manifold) -> dict:
    c = np.array((w["y"], w["z"]))
    near = [k for k, p in enumerate(pins) if np.linalg.norm(p - c) < w["pin_r"] + 7]
    links = [d.apply(link, link_frame(pins[k], pins[(k + 1) % len(pins)], TRACK_X0 + BAND_EDGE)) for k in near]
    psi = wheel_phase(w, pins)[0]
    out = {}
    for sign, key in ((1, "ccw"), (-1, "cw")):
        first = first_contact(lambda deg: max(overlap(shape_fn(psi + sign * math.radians(deg)).translate((0, w["y"], w["z"])), l)
                                              for l in links) > 0.001)
        first = None if first is None else round(first, 2)
        out[key + "_deg"] = first
        out[key + "_mm"] = None if first is None else round(math.radians(first) * w["pin_r"], 2)
    return out


def stackchan_world(pitch: float) -> dict:
    out = {}
    for inst in d.instances(0.0, head_pitch=pitch):
        if inst.part.startswith("sc_"):
            out[inst.name] = d.apply(d.part_shape(inst.part), d.translation(0, 0, DZ_SC) @ inst.matrix)
    return out


def steer_pose(alpha: float, parts: dict) -> dict:
    shift = bar_shift(alpha)
    nod = about_pitch(math.radians(NEUTRAL_DEG) + alpha)
    pose = stackchan_world(math.radians(NEUTRAL_DEG) + alpha)
    pose["head_plate_R"] = d.apply(parts["plate_r"], nod)
    pose["head_plate_L"] = d.apply(at_side(parts["plate_l"], -1), nod)
    pose["steer_rod"] = parts["rod"].translate((0, 0, rod_dz(alpha)))
    pose["fork_bar"] = parts["fork"].translate((shift, 0, 0))
    pose["clutch_ring_R"] = parts["ring"].translate((shift, 0, 0))
    pose["clutch_ring_L"] = at_side(parts["ring"].translate((-shift, 0, 0)), -1)
    return pose


def clutch_state(local_shift: float) -> dict:
    drive = RING_X1 + local_shift - DOG_X0
    brake = BRAKE_X1 + TEETH_L - (RING_X0 - TEETH_L + local_shift)
    state = "drive" if drive > 0 else "brake" if brake > 0 else "free"
    return dict(state=state, dog_engage_mm=round(max(drive, 0.0), 2), brake_engage_mm=round(max(brake, 0.0), 2))


def dogs_lock(ring: Manifold, other: Manifold, local_shift: float) -> bool:
    turned = d.apply(ring.translate((local_shift, 0, 0)), d.translation(0, REAR_Y, AXLE_Z) @ d.rot_x(math.radians((POCKET_DEG - DOG_DEG) / 2 + 5)) @ d.translation(0, -REAR_Y, -AXLE_Z))
    return overlap(turned, other) > 0.05


def sweep_hits(shape: Manifold, step, count: int, against: dict) -> dict:
    found = {}
    for k in range(1, count + 1):
        moved = shape.translate(tuple(v * k for v in step))
        names = [n for n, other in against.items() if overlap(moved, other) > 0.02]
        if names:
            found[str(round(k * max(abs(v) for v in step), 2))] = names
    return found


def rolling_hits(shape: Manifold, count: int, against: dict) -> dict:
    found = {}
    for k in range(1, count + 1):
        drop = 0.5 * k
        best = None
        for sign in (1, -1):
            turn = d.translation(0, REAR_Y, AXLE_Z) @ d.rot_x(sign * drop / SPUR_R) @ d.translation(0, -REAR_Y, -AXLE_Z)
            moved = d.apply(shape, turn).translate((0, 0, -drop))
            names = [n for n, other in against.items() if overlap(moved, other) > 0.02]
            if best is None or len(names) < len(best):
                best = names
        if best:
            found[str(drop)] = best
    return found


def assembly_paths(world: dict, parts: dict) -> dict:
    placed = {n: world[n] for n in ("deck", "side_plate_L", "side_plate_R", "spur1_L", "spur1_R", "pinion", "axle")}
    out = {}
    for tag in ("R", "L"):
        out[f"spur2_{tag}_from_below_rolling"] = rolling_hits(world[f"spur2_{tag}"], 32, placed)
        placed[f"spur2_{tag}"] = world[f"spur2_{tag}"]
    loading = {}
    for tag, side in (("R", 1), ("L", -1)):
        loading[tag] = at_side(parts["ring"].translate((RING_LOAD_SHIFT, 0, 0)), side)
        out[f"clutch_ring_{tag}_from_below"] = sweep_hits(loading[tag], (0, 0, -0.5), 32, placed)
        placed[f"clutch_ring_{tag}"] = loading[tag]
    for tag, side in (("R", 1), ("L", -1)):
        out[f"rear_shaft_{tag}_from_outside"] = sweep_hits(world[f"rear_shaft_{tag}"], (side * 1.0, 0, 0), 40, placed)
        placed[f"rear_shaft_{tag}"] = world[f"rear_shaft_{tag}"]
    for tag in ("R", "L"):
        placed[f"clutch_ring_{tag}"] = world[f"clutch_ring_{tag}"]
    out["fork_bar_from_below"] = sweep_hits(world["fork_bar"], (0, 0, -0.5), 32, placed)
    out["all_clear"] = all(not v for v in out.values())
    return out


def clutch_check(world: dict, parts: dict) -> dict:
    moving = ("steer_rod", "fork_bar", "clutch_ring_R", "clutch_ring_L", "head_plate_R", "head_plate_L")
    head_like = ("head_plate_R", "head_plate_L")
    allowed = {frozenset(m) for m in (("clutch_ring_R", "rear_shaft_R"), ("clutch_ring_L", "rear_shaft_L"),
                                       ("head_plate_R", "sc_head"), ("head_plate_L", "sc_head"))}
    fixed = {n: s for n, s in world.items() if n not in moving and not n.startswith("sc_")}
    ring = parts["ring"]
    poses = {}
    lo_deg, hi_deg = pitch_limits_deg()
    for deg in (-NEUTRAL_DEG, -STEER_DEG, -STEER_DEG / 2, 0.0, STEER_DEG / 2, STEER_DEG, math.floor(hi_deg - NEUTRAL_DEG - 0.05)):
        alpha = math.radians(deg)
        pose = steer_pose(alpha, parts)
        shift = bar_shift(alpha)
        hits = []
        names = list(pose)
        for i, a in enumerate(names):
            if a.startswith("sc_") and a != "sc_head":
                continue
            for n, shape in fixed.items():
                if frozenset((a, n)) in allowed:
                    continue
                h = hit(a, pose[a], n, shape, 0.02)
                if h:
                    hits.append(h)
            for b in names[i + 1:]:
                if frozenset((a, b)) in allowed or (a.startswith("sc_") and b.startswith("sc_")):
                    continue
                if a in head_like and b in head_like:
                    continue
                h = hit(a, pose[a], b, pose[b], 0.02)
                if h:
                    hits.append(h)
        right, left = clutch_state(shift), clutch_state(-shift)
        locks = {}
        for tag, local, state in (("R", shift, right), ("L", -shift, left)):
            if state["state"] == "drive":
                locks[tag] = dogs_lock(ring, world["spur2_R"], local)
            elif state["state"] == "brake":
                locks[tag] = dogs_lock(ring, world["deck"], local)
        poses[f"{deg:+.1f}"] = dict(head_pitch_deg=round(NEUTRAL_DEG + deg, 1), rod_dz_mm=round(rod_dz(alpha), 2),
                                    bar_shift_mm=round(shift, 2), right=right, left=left, locks_when_turned_15deg=locks,
                                    interference=hits)
    clip = rod_clip_disc()
    clip_hits = [n for n, shape in world.items() if not n.startswith("sc_") and n != "deck" and overlap(clip, shape) > 0.02]
    clip_hits += ["deck"] if overlap(clip, world["deck"]) > 0.02 else []
    back_travel = first_contact(lambda t: overlap(parts["rod"].translate((0, -t, 0)), clip) > 0.02, 0.05, 6.0)
    pin_left = BOT_PIN_Y1 - (back_travel or 99) - FORK_Y0
    rod_back = back_travel is not None and pin_left > 0.3
    insert_hits = {}
    for k in range(1, 17):
        moved = parts["rod"].translate((0, -0.5 * k, 0))
        found = [n for n, shape in world.items() if n != "steer_rod" and overlap(moved, shape) > 0.02]
        if found:
            insert_hits[str(0.5 * k)] = found
    clutch_frame = brake_block() + thrust_wall()
    clutch_frame += clutch_frame.mirror((1, 0, 0))
    rotor_gap = [dz for dz in (0.0, -ROTOR_CLEAR) if overlap(parts["table"].translate((0, 0, dz)), clutch_frame) > 0.01]
    disengage = math.degrees(math.atan((RING_X1 - DOG_X0) / SLOT_K / LEVER_L))
    brake_on = math.degrees(math.atan((RING_X0 - TEETH_L - BRAKE_X1 - TEETH_L) / SLOT_K / LEVER_L))
    arm_zone = d.cyl_x(HEAD_PEG_R + 1.0, HEAD_X - HEAD_PEG_L - 1, EAR_X0 + EAR_T + 1, ARM_HOLE_Y, HEAD_HOLE_Z)
    arm_hole_blockers = [k for k, part in (("head_plate", head_plate(True)), ("yoke_arm", yoke_arm())) if (part ^ arm_zone).volume() > 1e-6]
    return dict(arm_hole_blockers=arm_hole_blockers, neutral_pitch_deg=NEUTRAL_DEG, steer_range_deg=[NEUTRAL_DEG - STEER_DEG, NEUTRAL_DEG + STEER_DEG],
                lever_mm=LEVER_L, rod_travel_mm=round(ROD_TRAVEL, 2), slot_ratio=round(SLOT_K, 3),
                drive_releases_at_deg=round(disengage, 2), brake_engages_at_deg=round(brake_on, 2),
                rod_blocked_from_backing_out=rod_back, rod_back_travel_mm=round(back_travel or -1, 2),
                bottom_pin_left_in_bracket_mm=round(pin_left, 2), rod_insert_path_hits=insert_hits, rod_clip_hits=clip_hits, turntable_vs_clutch_frame_hits=rotor_gap,
                fork_lowest_z=round(min(float(world["fork_bar"].bounding_box()[2]), float(world["steer_rod"].bounding_box()[2])), 2),
                mechanical_pitch_limits_deg=[round(v, 2) for v in pitch_limits_deg()],
                dog_entry_window_fraction=round((POCKET_DEG - DOG_DEG) / (360 / DOG_N), 3),
                assembly_paths=assembly_paths(world, parts),
                poses=poses)


COLORS = {"chassis": "#2d3340", "accent": "#e53a2f", "panel": "#c9a227", "link": "#d6d9dc", "track": "#222222",
          "sc": "#d9dbdd", "glass": "#0b0c0e"}


def color_of(name: str) -> str:
    if name.startswith("sc_"):
        return COLORS["glass"] if name == "sc_face" else COLORS["sc"]
    for prefix, key in (("side_plate", "chassis"), ("outer_brace", "chassis"), ("deck", "chassis"), ("yoke", "panel"), ("head_plate", "panel"),
                        ("steer_rod", "link"), ("fork_bar", "chassis"), ("clutch_ring", "accent"), ("turntable", "accent"),
                        ("pinion", "accent"), ("spur", "accent"), ("sprocket", "accent"), ("idler", "accent"),
                        ("axle", "link"), ("rear_shaft", "link"), 
                        ("track", "track")):
        if name.startswith(prefix):
            return COLORS[key]
    return "#888888"


def main() -> None:
    out = Path(args.out)
    for sub in ("stl", "world"):
        shutil.rmtree(out / sub, ignore_errors=True)
        (out / sub).mkdir(parents=True)

    pins, overshoot = chain_pins()
    phases = {w["name"]: wheel_phase(w, pins) for w in WHEELS}
    psi = {k: v[0] for k, v in phases.items()}
    p1, p2 = spur_phases()

    table = turntable()
    pinion = pinion_part(0.0)
    plate = side_plate()
    dk = deck()
    yoke = yoke_arm()
    ring = clutch_ring()
    spur_d = spur_dog(p2)
    plate_r, plate_l = head_plate(True), head_plate(False)
    rod = steer_rod()
    fork = fork_bar()
    link = track_link()
    spur1 = spur_gear(p1, G_X0, G_X1).translate((0, 0, AXLE_Z))
    spur2 = spur_d
    sprocket = rear_sprocket(psi["rear"]).translate((0, REAR_Y, AXLE_Z))
    idlers = {n: idler_part(n, psi[n]).translate((0, WHEEL[n]["y"], WHEEL[n]["z"])) for n in ("top", "front")}
    axle = hex_shaft(-PLATE_X1, PLATE_X1, True, True).translate((0, 0, AXLE_Z))
    rear_shaft = hex_shaft(SHAFT_X0, TRACK_X1, True, True, OUTER_X1 - TRACK_X1 + d.END_GAP + 0.15,
                           SHAFT_X0 - BRAKE_X0 + d.END_GAP + 0.15).translate((0, REAR_Y, AXLE_Z))
    brace = outer_brace()
    spur_hub = spur_hub_gear(spur1)

    to_x_up = d.mat([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]])
    to_x_down = d.rot_x(math.pi) @ to_x_up
    parts = {
        "turntable_crown46_posts_x1": (table, np.eye(4)),
        "pinion12_x1": (pinion, to_x_up),
        "spur16_x1": (spur1, to_x_up),
        "spur16_dog_x2": (spur_d, to_x_down),
        "clutch_ring_x2": (ring, to_x_down),
        "head_plate_R_x1": (plate_r, to_x_down),
        "head_plate_L_x1": (plate_l.mirror((1, 0, 0)), to_x_up),
        "steer_rod_x1": (rod, to_x_down),
        "fork_bar_x1": (fork, d.rot_x(math.pi / 2)),
        "spur16_hub_L_x1": (spur_hub, to_x_up),
        "deck_x1": (dk, np.eye(4)),
        "side_plate_R_x1": (plate, to_x_up),
        "side_plate_L_x1": (plate.mirror((1, 0, 0)), d.rot_x(math.pi) @ to_x_up),
        "yoke_arm_x2": (yoke, to_x_up),
        "sprocket_rear9_x2": (sprocket, to_x_up),
        "outer_brace_x2": (brace, to_x_up),
        "idler_top7_x2": (idlers["top"], to_x_up),
        "idler_front6_x2": (idlers["front"], to_x_up),
        "axle_x1": (axle, lay_flat(axle)),
        "rear_shaft_x2": (rear_shaft, lay_flat(rear_shaft)),
        f"track_link_x{2 * LINKS_PER_SIDE}": (link, np.eye(4)),
    }
    for name, (shape, m) in parts.items():
        s = d.apply(shape, m)
        lo = np.asarray(s.bounding_box()[:3])
        d.to_trimesh(s.translate(tuple(-lo))).export(out / "stl" / f"{name}.stl")

    world = stackchan_world(math.radians(NEUTRAL_DEG))
    world["turntable"] = table
    world["deck"] = dk
    world["pinion"] = pinion
    world["axle"] = axle
    for side, tag in ((1, "R"), (-1, "L")):
        world[f"side_plate_{tag}"] = at_side(plate, side)
        world[f"yoke_{tag}"] = at_side(yoke, side)
        world[f"clutch_ring_{tag}"] = at_side(ring, side)
        world[f"head_plate_{tag}"] = d.apply(plate_r if side > 0 else at_side(plate_l, side), about_pitch(math.radians(NEUTRAL_DEG)))
        world[f"spur1_{tag}"] = spur1 if side > 0 else spur_hub
        world[f"spur2_{tag}"] = at_side(spur2, side)
        world[f"sprocket_{tag}"] = at_side(sprocket, side)
        world[f"rear_shaft_{tag}"] = at_side(rear_shaft, side)
        world[f"outer_brace_{tag}"] = at_side(brace, side)
        for n in ("top", "front"):
            world[f"idler_{n}_{tag}"] = at_side(idlers[n], side)
    world["steer_rod"] = rod
    world["fork_bar"] = fork
    link_r = chain_world(link, pins)
    chains = {"R": link_r, "L": [c.mirror((1, 0, 0)) for c in link_r]}

    mates = {("axle", "pinion"), ("turntable", "deck"), ("head_plate_R", "sc_head"), ("head_plate_L", "sc_head")}
    for tag in ("R", "L"):
        mates |= {("axle", f"spur1_{tag}"), ("axle", f"side_plate_{tag}"), (f"rear_shaft_{tag}", f"spur2_{tag}"),
                  (f"rear_shaft_{tag}", f"sprocket_{tag}"), (f"rear_shaft_{tag}", f"side_plate_{tag}"),
                  (f"rear_shaft_{tag}", f"outer_brace_{tag}"), (f"side_plate_{tag}", f"outer_brace_{tag}"),
                  (f"yoke_{tag}", f"side_plate_{tag}"), ("deck", f"side_plate_{tag}"),
                  (f"idler_top_{tag}", f"side_plate_{tag}"), (f"idler_front_{tag}", f"side_plate_{tag}"),
                  (f"rear_shaft_{tag}", f"clutch_ring_{tag}"), (f"rear_shaft_{tag}", "deck")}
    mates = {frozenset(m) for m in mates}

    names = sorted(world)
    hits = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if frozenset((a, b)) in mates or (a.startswith("sc_") and b.startswith("sc_")):
                continue
            h = hit(a, world[a], b, world[b], 0.05)
            if h:
                hits.append(h)
    for tag, chain in chains.items():
        near = [n for n in names if abs(world[n].bounding_box()[0]) > TRACK_X0 - 2 or abs(world[n].bounding_box()[3]) > TRACK_X0 - 2]
        for k, c in enumerate(chain):
            for n in near:
                h = hit(f"link_{tag}{k:02d}", c, n, world[n], 0.02)
                if h:
                    hits.append(h)
            if k + 1 < len(chain):
                h = hit(f"link_{tag}{k:02d}", c, f"link_{tag}{k + 1:02d}", chain[k + 1], 0.02)
                if h:
                    hits.append(h)
    closing = {tag: round(overlap(chain[-1], chain[0]), 3) for tag, chain in chains.items()}
    mated = {"/".join(sorted(m)): round(overlap(world[sorted(m)[0]], world[sorted(m)[1]]), 3) for m in mates}

    sweep = d.cyl(BASE_SWEEP_R, BASE_BOTTOM, BASE_TOP) + d.cyl(33.0, BASE_TOP - 0.01, HEAD_BOTTOM)
    rotating = {"turntable", "sc_base", "sc_servo"}
    sweep_hits = [n for n in names if n not in rotating and not n.startswith("sc_") and overlap(world[n], sweep) > 0.05]
    table_sweep = d.cyl(TABLE_R + 0.01, DISC_Z0, BASE_BOTTOM) - d.cyl(SPINDLE_R + 0.01, DISC_Z0 - 1, BASE_BOTTOM)
    sweep_hits += [n for n in names if n not in rotating and not n.startswith("sc_") and overlap(world[n], table_sweep) > 0.05]

    rotor_clear_hits = []
    for n in names:
        if n in rotating or n.startswith("sc_") or n in ("deck", "pinion"):
            continue
        for dz in (-ROTOR_CLEAR, ROTOR_CLEAR):
            if overlap(table.translate((0, 0, dz)), world[n]) > 0.01:
                rotor_clear_hits.append((n, dz))

    sc_rigid = [n for n in names if n.startswith("sc_")]
    sc_whole = Manifold.batch_boolean([world[n] for n in sc_rigid], OpType.Add)
    sc_whole = Manifold.batch_boolean([sc_whole, world["head_plate_R"], world["head_plate_L"]], OpType.Add)
    fixed = [n for n in names if not n.startswith(("sc_", "head_plate")) and n != "steer_rod"]
    stackchan_lift_hits = {}
    for dz in [0.5 * k for k in range(1, 41)] + [25, 30, 35, 40]:
        moved = sc_whole.translate((0, 0, dz))
        found = [n for n in fixed if overlap(moved, world[n]) > 0.05]
        if found:
            stackchan_lift_hits[str(dz)] = found
    posts_in_holes = round(overlap(table, world["sc_base"]), 3)

    phase_sweep = {}
    for f in (0.25, 0.5, 0.75):
        p_f, _ = chain_pins(f * TRACK_PITCH)
        ch = chain_world(link, p_f)
        worst = 0.0
        for n in ("rear", "top", "front"):
            w = WHEEL[n]
            ps = wheel_phase(w, p_f)[0]
            shape = (rear_sprocket(ps) if n == "rear" else idler_part(n, ps)).translate((0, w["y"], w["z"]))
            worst = max(worst, max(overlap(shape, c) for c in ch))
        phase_sweep[f"{f:.2f}"] = round(worst, 4)

    engage = {n: engagement(WHEEL[n], pins, (lambda a, n=n: rear_sprocket(a) if n == "rear" else idler_part(n, a)), link)
              for n in ("rear", "top", "front")}
    lock = link_lock_check(link, pins, bend_test(link))
    clutch = clutch_check(world, dict(ring=ring, rod=rod, fork=fork, plate_r=plate_r, plate_l=plate_l, table=table))
    chain_lo = min(float(c.bounding_box()[2]) for c in link_r)
    chain_hi = max(float(c.bounding_box()[5]) for c in link_r)
    chain_y = [float(c.bounding_box()[1]) for c in link_r] + [float(c.bounding_box()[4]) for c in link_r]
    width = max(float(s.bounding_box()[3]) for s in world.values()) * 2
    top = max(float(s.bounding_box()[5]) for s in world.values())
    lowest = min(((n, float(s.bounding_box()[2])) for n, s in world.items()), key=lambda kv: kv[1])
    summary = dict(
        wheels=[{k: round(v, 2) if isinstance(v, float) else v for k, v in w.items()} for w in WHEELS],
        links_per_side=LINKS_PER_SIDE, chain_slack_mm=round(overshoot, 2), track_pitch=TRACK_PITCH,
        ground_z=round(chain_lo, 2), track_height_mm=round(chain_hi - chain_lo, 1),
        track_length_mm=round(max(chain_y) - min(chain_y), 1),
        body_bottom_above_ground=round(HEAD_BOTTOM - chain_lo, 1), height_to_body_top=round(top - chain_lo, 1),
        width_mm=round(width, 1), lowest_non_track=lowest,
        crown=crown_check(table), spur=spur_check(), tooth_engagement=engage,
        teeth_phase={k: dict(seated=v[1], err_deg=round(v[2], 4)) for k, v in phases.items()},
        phase_sweep_max_overlap_mm3=phase_sweep, link_lock=lock, clutch_steering=clutch,
        rotating_sweep_hits=sweep_hits, turntable_clearance_hits=rotor_clear_hits, mated_overlap_mm3=mated, interference=hits,
        chain_closing_pair_overlap_mm3=closing,
        c_clips=2 + 2 * 2 + 2 * 2 + 2 + 1,
        bed_contact_mm2={k: round(bed_contact_mm2(*v), 1) for k, v in parts.items()},
        stackchan_lift_hits=stackchan_lift_hits, post_vs_base_overlap_mm3=posts_in_holes,
        parts_printed=sum(int(n.rsplit("_x", 1)[1]) for n in parts),
        print_volume_cm3={k: round(v[0].volume() / 1000, 3) for k, v in parts.items()},
    )
    for name, shape in world.items():
        d.to_trimesh(shape.translate((0, 0, -chain_lo))).export(out / "world" / f"{name}.stl")
    for tag, chain in chains.items():
        trimesh.util.concatenate([d.to_trimesh(c.translate((0, 0, -chain_lo))) for c in chain]).export(out / "world" / f"track_{tag}.stl")
    names_all = sorted(list(world) + ["track_R", "track_L"])
    lines = [f'color("{color_of(n)}",1) import("world/{n}.stl");' for n in names_all]
    (out / "assembly.scad").write_text("\n".join(lines) + "\n")
    (out / "drive.scad").write_text("\n".join(l for l, n in zip(lines, names_all)
                                              if not n.startswith(("track", "sc_", "side_plate", "yoke", "idler", "sprocket"))) + "\n")
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    print(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
