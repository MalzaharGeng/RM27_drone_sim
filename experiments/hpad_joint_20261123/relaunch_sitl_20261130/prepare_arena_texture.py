"""Build a texture-only copy of the existing RM27 arena for diagnostics."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from prepare_board_texture import (
    FACET, MESH, PATCH_HI, PATCH_LO, SOURCE, UV_HI, UV_LO, weathered_panel,
)

AXES = ((1, 2), (0, 2), (0, 1))
LOW = np.array([-0.5, -0.5, -0.2])
HIGH = np.array([29., 17., 4.2])
PROJECTIONS = ("yz", "xz", "xy", "panel")


def surface_relief(axis):
    """One non-repeating sheet per projection, with colored pits and lit edges."""
    rng = np.random.default_rng(271131 + axis)
    scale = 96  # pixels per metre
    w, h = np.ceil((HIGH - LOW)[list(AXES[axis])] * scale).astype(int)
    hmap = np.zeros((h, w), np.float32)
    wear = np.zeros_like(hmap)
    for _ in range(round(w * h / (scale**2) * 24)):
        x, y = rng.uniform(0, w), rng.uniform(0, h)
        angle = rng.uniform(0, 2 * np.pi)
        a = np.arange(7) * (2 * np.pi / 7) + angle
        radius = (0.022 + 0.155 * rng.random()**2) * scale * rng.uniform(.56, 1.2, len(a))
        coords = np.rint(np.column_stack((x + np.cos(a)*radius,
                                          y + np.sin(a)*radius*rng.uniform(.53, 1.2)))).astype(np.int32)
        cv2.fillPoly(hmap, [coords], float(rng.uniform(-1, -.2)))
        cv2.fillPoly(wear, [coords], float(rng.uniform(-.70, -.18) if rng.random() < .72
                                         else rng.uniform(.16, .53)))
    blur = cv2.GaussianBlur(hmap, (0, 0), 1.08)
    dx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3) / 4
    dy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3) / 4
    coarse = cv2.resize(rng.normal(0, .115, (max(2, h//21), max(2, w//21))).astype(np.float32),
                        (w, h), interpolation=cv2.INTER_CUBIC)
    fine = rng.normal(0, .022, (h, w)).astype(np.float32)
    return np.clip(cv2.GaussianBlur(wear, (0, 0), .65) + .52 * dx - .68 * dy + coarse + fine, -.9, .77)


def save_material_images(directory, name, tint, sheets):
    strength = .70 if tint.min() < .5 < tint.max() else .86
    if tint.min() > .8:
        strength = .42
    for label, sheet in zip(PROJECTIONS, sheets):
        # Preserve the team's colors and the original sign/line contrast.
        bgr = tint[::-1] * (1 + strength * sheet[..., None])
        if tint.max() < .06:
            bgr = bgr + .039 * np.maximum(sheet[..., None], 0)
        out = directory / f"{name}_{label}.png"
        rgb8 = np.rint(np.clip(bgr, 0, 1) * 255).astype(np.uint8)
        if not cv2.imwrite(str(out), rgb8):
            raise OSError(f"failed to write {out}")


def board_faces(facets, xyz):
    xz = xyz[:, :, [0, 2]]
    mask = np.abs(facets["normal"][:, 1]) > .92
    mask &= (xyz[:, :, 1].min(axis=1) > 11.30) & (xyz[:, :, 1].max(axis=1) < 11.86)
    return mask & (xz.min(axis=1) < PATCH_HI).all(axis=1) & (xz.max(axis=1) > PATCH_LO).all(axis=1)


def mesh_with_uv(source, target):
    with source.open("rb") as stream:
        stream.seek(80)
        count = int.from_bytes(stream.read(4), "little")
    if source.stat().st_size != 84 + count * FACET.itemsize:
        raise ValueError(f"unexpected STL structure: {source}")
    facets = np.fromfile(source, dtype=FACET, offset=84)
    xyz = facets["xyz"]
    if np.any(xyz < LOW) or np.any(xyz > HIGH):
        raise ValueError(f"mesh outside texture atlas: {source}")
    points, vi = np.unique(xyz.reshape(-1, 3), axis=0, return_inverse=True)
    normals, ni = np.unique(facets["normal"], axis=0, return_inverse=True)
    vi = vi.reshape(-1, 3)
    np.testing.assert_array_equal(points[vi], xyz)
    selector = np.argmax(np.abs(facets["normal"]), axis=1)
    if source.name == MESH:
        # Keep the panel pattern that was already checked at the flip pose.
        selector[board_faces(facets, xyz)] = 3
    hist = np.bincount(selector, minlength=4)
    if int(hist.sum()) != count:
        raise ValueError(f"mesh triangle count changed: {source}")

    with target.open("w", encoding="ascii", newline="\n") as out:
        out.write(f"mtllib {target.stem}.mtl\n")
        np.savetxt(out, points, fmt="v %.9g %.9g %.9g")
        np.savetxt(out, normals, fmt="vn %.9g %.9g %.9g")
        uv_offset = 1
        for axis, label in enumerate(PROJECTIONS):
            if not hist[axis]:
                continue
            keep = selector == axis
            vi_group, ni_group = vi[keep], ni[keep] + 1
            unique, inverse = np.unique(vi_group, return_inverse=True)
            plane = 1 if axis == 3 else axis
            dims = list(AXES[plane])
            low, high = (UV_LO, UV_HI) if axis == 3 else (LOW[dims], HIGH[dims])
            uv = (points[unique][:, dims] - low) / (high - low)
            if not np.all((uv >= 0) & (uv <= 1)):
                raise ValueError(f"invalid {label} UV coordinates: {source}")
            np.savetxt(out, uv, fmt="vt %.8f %.8f")
            ti = inverse.reshape(-1, 3) + uv_offset
            uv_offset += len(uv)
            out.write(f"usemtl {target.stem}_{label}\n")
            ni_group = np.broadcast_to(ni_group[:, None], vi_group.shape)
            np.savetxt(out, np.stack((vi_group + 1, ti, ni_group), axis=2).reshape(-1, 9),
                       fmt="f %d/%d/%d %d/%d/%d %d/%d/%d")
    return dict(zip(PROJECTIONS, map(int, hist)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("resource_root", type=Path)
    args = parser.parse_args()
    destination = args.resource_root.resolve() / "rmuc_2027"
    destination.mkdir(parents=True, exist_ok=False)
    (destination / "model.config").symlink_to(SOURCE / "model.config")
    meshes = destination / "meshes"
    meshes.mkdir()

    tree = ET.parse(SOURCE / "model.sdf")
    arena = tree.getroot().find("./model/link")
    for ref in arena.findall(".//uri"):
        path = Path(ref.text)
        if path.parent != Path("meshes") or not (SOURCE / path).is_file():
            raise ValueError(f"unexpected arena resource: {ref.text}")
        link = destination / path
        if not link.is_symlink():
            link.symlink_to(SOURCE / path)

    sheets = [surface_relief(i) for i in range(3)]
    total = {}
    for visual in arena.findall("visual"):
        uri = visual.find("./geometry/mesh/uri")
        source = SOURCE / uri.text
        material = visual.find("material")
        name = visual.get("name")
        tint = np.array(list(map(float, material.findtext("diffuse").split()[:3])))
        ambient = " ".join(material.findtext("ambient").split()[:3])
        specular = " ".join(material.findtext("specular").split()[:3])
        save_material_images(meshes, name, tint, sheets)
        hist = mesh_with_uv(source, meshes / f"{name}.obj")
        if hist["panel"]:
            weathered_panel(meshes / f"{name}_panel.png")
        mtl = []
        for label in hist:
            if hist[label]:
                key = f"{name}_{label}"
                mtl.append(f"newmtl {key}\nKa {ambient}\nKd 1 1 1\nKs {specular}\n"
                           f"Ns 2\nillum 2\nmap_Kd {key}.png\n")
            elif label != "panel":
                (meshes / f"{name}_{label}.png").unlink()
        (meshes / f"{name}.mtl").write_text("\n".join(mtl))
        uri.text = f"meshes/{name}.obj"
        visual.remove(material)
        total[name] = hist
        print(name, sum(hist.values()), flush=True)
    tree.write(destination / "model.sdf", encoding="utf-8", xml_declaration=True)
    (args.resource_root / "texture_manifest.json").write_text(json.dumps(total, indent=2) + "\n")
    print(f"Candidate: {destination}; {sum(sum(x.values()) for x in total.values())} unchanged triangles.")


if __name__ == "__main__":
    main()
