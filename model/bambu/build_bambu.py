import argparse
import json
import sys
import zipfile
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

parser = argparse.ArgumentParser()
parser.add_argument("--strider", required=True)
parser.add_argument("--stl", required=True)
parser.add_argument("--out", required=True)
parser.add_argument("--spare-links", type=int, default=4)
args = parser.parse_args()

STRIDER = Path(args.strider)
sys.path.insert(0, str(STRIDER / "walker"))
import build as sb  # noqa: E402

LAYER_HEIGHT = "0.16"
ELEPHANT_FOOT = "0.15"
FILAMENT_COLOURS = ["#2D3340", "#E53A2F", "#D6D9DC"]
SLOT = {"frame": 1, "accent": 2, "light": 3}
PLATE_TITLES = {"frame": "Frame", "accent": "Accent", "light": "Shafts + clips"}

SUPPORT = {"enable_support": "1", "support_type": "tree(auto)", "support_on_build_plate_only": "1"}
STRONG = {"wall_loops": "4", "sparse_infill_density": "40%"}
PARTS = {
    "turntable_crown46_posts": ("Turntable (crown 46T + posts)", "accent", SUPPORT),
    "deck": ("Deck", "frame", dict(SUPPORT, brim_type="outer_only", brim_width="5")),
    "side_plate_L": ("Side plate L", "frame", {}),
    "side_plate_R": ("Side plate R", "frame", {}),
    "outer_brace": ("Outer brace", "frame", {}),
    "track_link": ("Track link", "frame", {}),
    "pinion12": ("Pinion 12T", "accent", STRONG),
    "spur16": ("Spur 16T", "accent", STRONG),
    "spur16_dog": ("Spur 16T + dogs", "accent", STRONG),
    "clutch_ring": ("Clutch ring", "accent", STRONG),
    "head_plate_R": ("Head plate R (lever)", "frame", {}),
    "head_plate_L": ("Head plate L", "frame", {}),
    "fork_bar": ("Fork bar", "frame", {}),
    "steer_rod": ("Steering rod", "light", dict(STRONG, sparse_infill_density="100%")),
    "spur16_hub_L": ("Spur 16T + hub (left)", "accent", dict(STRONG, brim_type="outer_only", brim_width="5")),
    "sprocket_rear9": ("Rear sprocket 9", "accent", STRONG),
    "idler_top7": ("Top idler 7", "accent", {}),
    "idler_front6": ("Front idler 6", "accent", {}),
    "yoke_arm": ("Yoke arm", "frame", {}),
    "axle": ("Cross hex axle", "light", dict(STRONG, sparse_infill_density="100%")),
    "rear_shaft": ("Rear hex shaft", "light", dict(STRONG, sparse_infill_density="100%")),
    "clip": ("C-clip", "light", {}),
}
CLIP_COUNT = 13


def manifold_of(mesh: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(mesh.vertices, np.float32), tri_verts=np.asarray(mesh.faces, np.uint32)))


def load_parts() -> dict:
    found = {}
    for path in sorted(Path(args.stl).glob("*.stl")):
        stem, count = path.stem.rsplit("_x", 1)
        if stem not in PARTS:
            raise SystemExit(f"unknown STL: {path.name}")
        found[stem] = (trimesh.load(path), int(count))
    found["clip"] = (trimesh.load(STRIDER / "print" / "stl" / "clip_x22.stl"), CLIP_COUNT)
    if "track_link" in found:
        mesh, count = found["track_link"]
        found["track_link"] = (mesh, count + args.spare_links)
    missing = set(PARTS) - set(found)
    if missing:
        raise SystemExit(f"missing STL: {sorted(missing)}")
    return found


def project_settings() -> dict:
    with zipfile.ZipFile(STRIDER / "print" / "stackchan_strider.3mf") as archive:
        config = json.loads(archive.read("Metadata/project_settings.config"))
    config.update(layer_height=LAYER_HEIGHT, elefant_foot_compensation=ELEPHANT_FOOT, filament_colour=FILAMENT_COLOURS)
    return config


def write_project(path: Path, plates: list) -> None:
    model = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
             'xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">',
             f' <metadata name="Application">BambuStudio-{sb.BS_VERSION}</metadata>',
             ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
             ' <metadata name="Title">StackChan tracked robot v3</metadata>',
             " <resources>"]
    items, config, plate_config, assemble = [], ['<?xml version="1.0" encoding="UTF-8"?>', "<config>"], [], []
    next_id = 1
    for plate_index, (plate_name, slot, entries) in enumerate(plates):
        origin = sb.plate_origin(plate_index, len(plates))
        instances = []
        for label, mesh, k, x, y, shape, overrides in entries:
            mesh_id, object_id = next_id, next_id + 1
            next_id += 2
            model.append(f'  <object id="{mesh_id}" type="model"><mesh><vertices>')
            model.append("".join(f'<vertex x="{v[0]:.4f}" y="{v[1]:.4f}" z="{v[2]:.4f}"/>' for v in mesh.vertices))
            model.append("</vertices><triangles>")
            model.append("".join(f'<triangle v1="{f[0]}" v2="{f[1]}" v3="{f[2]}"/>' for f in mesh.faces))
            model.append("</triangles></mesh></object>")
            model.append(f'  <object id="{object_id}" type="model"><components>'
                         f'<component objectid="{mesh_id}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/></components></object>')
            transform = sb.placement_transform(shape, k, x, y, origin)
            items.append(f'  <item objectid="{object_id}" transform="{transform}" printable="1"/>')
            extra = "".join(f'    <metadata key="{key}" value="{value}"/>\n' for key, value in overrides.items())
            config.append(f'  <object id="{object_id}">\n    <metadata key="name" value="{label}"/>\n    <metadata key="extruder" value="{slot}"/>\n'
                          + extra +
                          f'    <part id="{mesh_id}" subtype="normal_part">\n      <metadata key="name" value="{label}"/>\n'
                          f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n    </part>\n  </object>')
            instances.append(f'    <model_instance>\n      <metadata key="object_id" value="{object_id}"/>\n'
                             f'      <metadata key="instance_id" value="0"/>\n      <metadata key="identify_id" value="{100 + object_id}"/>\n    </model_instance>')
            assemble.append(f'   <assemble_item object_id="{object_id}" instance_id="0" transform="{transform}" offset="0 0 0" />')
        plate_config.append(f'  <plate>\n    <metadata key="plater_id" value="{plate_index + 1}"/>\n    <metadata key="plater_name" value="{plate_name}"/>\n'
                            f'    <metadata key="locked" value="false"/>\n' + "\n".join(instances) + "\n  </plate>")
    model += [" </resources>", " <build>"] + items + [" </build>", "</model>"]
    config += plate_config + ["  <assemble>"] + assemble + ["  </assemble>", "</config>"]
    content_types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
                     ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
                     ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n</Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
            ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("[Content_Types].xml", content_types)
        archive.writestr("_rels/.rels", rels)
        archive.writestr("3D/3dmodel.model", "\n".join(model))
        archive.writestr("Metadata/model_settings.config", "\n".join(config))
        archive.writestr("Metadata/project_settings.config", json.dumps(project_settings(), ensure_ascii=False, indent=4))


def main() -> None:
    parts = load_parts()
    plates, report = [], []
    for role in ("frame", "accent", "light"):
        shapes, meshes, overrides, items = {}, {}, {}, {}
        for key, (label, part_role, extra) in PARTS.items():
            if part_role != role:
                continue
            mesh, count = parts[key]
            mesh = mesh.copy()
            mesh.apply_translation(-mesh.bounds[0])
            meshes[key], shapes[key], overrides[key] = mesh, manifold_of(mesh), extra
            mask = sb._footprint(shapes[key])
            for _ in range(count):
                items[len(items)] = (key, mask)
        packed = sb.nest(items)
        for number, plate in enumerate(packed, start=1):
            name = PLATE_TITLES[role] + (f" {number}" if len(packed) > 1 else "")
            plates.append((name, SLOT[role], [(PARTS[key][0], meshes[key], k, x, y, shapes[key], overrides[key]) for key, k, x, y in plate]))
            counts = {}
            for key, *_ in plate:
                counts[PARTS[key][0]] = counts.get(PARTS[key][0], 0) + 1
            report.append(dict(plate=len(plates), name=name, filament=SLOT[role], parts=len(plate), contents=counts))
    report.append(dict(spare_track_links=args.spare_links))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    write_project(out, plates)
    (out.with_suffix(".plates.json")).write_text(json.dumps(report, ensure_ascii=False, indent=1))
    for row in report:
        print(row)
    print(f"wrote {out} ({out.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
