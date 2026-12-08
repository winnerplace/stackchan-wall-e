import argparse
import html
import json
import sys
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--strider", required=True)
parser.add_argument("--tracks", required=True)
parser.add_argument("--build", required=True)
parser.add_argument("--kr-exporter", required=True)
parser.add_argument("--out", required=True)
parser.add_argument("--spare-links", type=int, default=4)
args = parser.parse_args()

sys.argv = [sys.argv[0], "--strider", args.strider, "--tracks", args.tracks, "--build", args.build,
            "--kr-exporter", args.kr_exporter, "--out", args.out]
sys.path.insert(0, str(Path(args.tracks) / "viewer"))
import export_viewer_v4 as ev4  # noqa: E402

c = ev4.c
PACK_OUT = 40.0

STEP_HERO, STEP_PARTS = 0, 1
STEP_LEFT, STEP_GEARS, STEP_AXLE, STEP_REAR, STEP_LOOP, STEP_TRACK, STEP_BRACE, STEP_TABLE, STEP_YOKE, STEP_SC, STEP_STEER, STEP_DRIVE = range(2, 14)

FIXED = {
    "deck": (STEP_LEFT, 0, 2, (0, 0, 45)),
    "side_plate_L": (STEP_LEFT, 1, 2, (-70, 0, 0)),
    "spur1_L": (STEP_GEARS, 0, 4, (0, 0, -45)),
    "pinion": (STEP_GEARS, 1, 4, (0, 0, -45)),
    "spur1_R": (STEP_GEARS, 2, 4, (0, 0, -45)),
    "side_plate_R": (STEP_GEARS, 3, 4, (70, 0, 0)),
    "axle": (STEP_AXLE, 0, 1, (130, 0, 0)),
    "turntable": (STEP_TABLE, 0, 1, (0, 0, 70)),
    "fork_bar": (STEP_REAR, 3, 4, (0, 0, -45)),
    "steer_rod": (STEP_STEER, 0, 1, (0, -45, 0)),
}


def side_of(name: str) -> int:
    return 1 if name.endswith("_R") else -1


def assembly(inst: dict) -> dict:
    name = inst["name"]
    if name in FIXED:
        step, order, count, origin = FIXED[name]
        return dict(step=step, start=0.12 + 0.55 * order / count, span=0.24, origin=list(origin))
    if name.startswith("sc_"):
        return dict(step=STEP_SC, start=0.4, span=0.3, origin=[0, 0, 110])
    if name.startswith("head_plate"):
        sx = side_of(name)
        return dict(step=STEP_SC, start=0.4, span=0.3, origin=[0, 0, 110], pre=[STEP_SC, 0.05 + 0.08 * (sx < 0)])
    if "chain" in inst:
        side, j = inst["chain"]
        appear = 0.08 + 0.8 * j / c.LINKS_PER_SIDE + (0.0 if side > 0 else 0.01)
        return dict(step=STEP_TRACK, start=0.45, span=0.3, origin=[side * PACK_OUT, 0.0, 0.0], pre=[STEP_LOOP, appear])
    sx = side_of(name)
    order = 0 if name.endswith("_R") else 1
    wheels = {"sprocket": 0, "idler_top": 1, "idler_front": 2}
    for prefix, k in wheels.items():
        if name.startswith(prefix):
            return dict(step=STEP_TRACK, start=0.45, span=0.3, origin=[sx * PACK_OUT, 0, 0], pre=[STEP_TRACK, 0.08 + 0.08 * k + 0.02 * order])
    table = {
        "spur2": (STEP_REAR, 0, 4, (0, 0, -40)),
        "clutch_ring": (STEP_REAR, 1, 4, (0, 0, -45)),
        "rear_shaft": (STEP_REAR, 2, 4, (sx * 70, 0, 0)),
        "outer_brace": (STEP_BRACE, 0, 1, (sx * 40, 0, 0)),
        "yoke": (STEP_YOKE, 0, 1, (-sx * 8, 0, 45)),
    }
    for prefix, (step, k, count, origin) in table.items():
        if name.startswith(prefix):
            slot = (k * 2 + order) / (count * 2)
            return dict(step=step, start=0.1 + 0.6 * slot, span=0.2, origin=list(origin))
    raise SystemExit(f"no assembly entry for {name}")


def bom_table(rows: list) -> str:
    lines = []
    for row in rows:
        size = " × ".join(f"{v:g}" for v in sorted(row["size_mm"], reverse=True))
        lines.append(f'<tr><td>{html.escape(row["label"])}</td><td class="num">{row["count"]}</td><td class="num">{size}</td></tr>')
    return "\n".join(lines)


def main():
    data = ev4.build_data()
    for inst in data["instances"]:
        inst["asm"] = assembly(inst)
    tracks = data["tracks"]
    slim = dict(
        roles=data["roles"], parts=data["parts"], instances=data["instances"], level=data["level"], chain=data["chain"],
        steps=dict(parts=STEP_PARTS, drive=STEP_DRIVE, track=STEP_TRACK),
        travel=tracks["travel_per_turntable_rev_mm"],
    )
    template = (Path(__file__).with_name("guide_template_v4.html")).read_text(encoding="utf-8")
    total = data["bom"]["total_printed_parts"]
    replacements = {
        "<!--__BOM__-->": bom_table(data["bom"]["parts"]),
        "__PARTS_TOTAL__": str(total),
        "__CLIPS__": str(tracks["c_clips"]),
        "__SLOT__": f'{tracks["link_lock"]["slot_mm"]:.1f}',
        "__JOINT__": f'{abs(tracks["link_lock"]["chain_joint_deg"][0]):.0f}',
        "__UNLOCK__": str(abs(tracks["link_lock"]["unlock_windows_deg"][0][1])),
        "__SPARE__": str(args.spare_links),
        "__LINKS__": str(tracks["links_per_side"]),
        "__TRAVEL__": f'{tracks["travel_per_turntable_rev_mm"]:.0f}',
        "__RATIO__": f'{tracks["crown"]["ratio"]:.2f}',
        "__WIDTH__": f'{tracks["width_mm"]:.0f}',
        "__NEUTRAL__": f'{tracks["clutch_steering"]["neutral_pitch_deg"]:.0f}',
    }
    for key, value in replacements.items():
        if key not in template:
            raise SystemExit(f"placeholder missing: {key}")
        template = template.replace(key, value)
    payload = json.dumps(slim, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    page = template.replace("/*__DATA__*/", payload)
    license_text = (Path(args.strider) / "LICENSE").read_text(encoding="utf-8").replace("--", "- -")
    page = page.replace("<!--__LICENSE__-->", "<!--\nStackchan Strider\n" + license_text + "-->")
    Path(args.out).write_text(page, encoding="utf-8")
    print(f"guide: {args.out} ({len(page) / 1e6:.2f} MB), instances {len(slim['instances'])}")


if __name__ == "__main__":
    main()
