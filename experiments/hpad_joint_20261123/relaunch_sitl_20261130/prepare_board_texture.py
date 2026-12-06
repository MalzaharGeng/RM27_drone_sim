"""Create a diagnostic model copy with a texture on the existing board-side panel."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[2] / "rm27_sim/models/rmuc_2027"
FACET = np.dtype([("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attr", "<u2")])
VISUAL = "arena_beige_b"
MESH = "color_beige_b.stl"
PATCH_LO, PATCH_HI = np.array([21.88, 0.29]), np.array([24.72, 0.74])
UV_LO, UV_HI = np.array([-0.5, -0.2]), np.array([29.0, 3.5])


def weathered_panel(path):
    # XZ projection with one non-tiling atlas; color changes stay on the existing panel.
    w, h = 4096, 512
    x = np.linspace(UV_LO[0], UV_HI[0], w)
    y = np.linspace(UV_HI[1], UV_LO[1], h)
    rng = np.random.default_rng(271130)
    paint = np.zeros((h, w), np.float32)
    def pixel(px, py):
        return np.column_stack(((px - x[0]) / (x[-1] - x[0]) * (w - 1),
                                (y[0] - py) / (y[0] - y[-1]) * (h - 1)))
    def chips(count, xlim, ylim, radius):
        for _ in range(count):
            px, py = rng.uniform(*xlim), rng.uniform(*ylim)
            major, minor = rng.uniform(*radius), rng.uniform(0.42, 0.93)
            a = np.linspace(0, 2 * np.pi, rng.integers(5, 10), endpoint=False)
            size = rng.uniform(0.44, 1, len(a)) * major
            t = rng.uniform(0, 2 * np.pi)
            sx, sy = size * np.cos(a), size * np.sin(a) * minor
            pts = np.rint(pixel(px + np.cos(t) * sx - np.sin(t) * sy,
                                py + np.sin(t) * sx + np.cos(t) * sy)).astype(np.int32)
            value = rng.uniform(-0.41, -0.17) if rng.random() < 0.67 else rng.uniform(0.14, 0.24)
            cv2.fillPoly(paint, [pts], float(value))
    chips(135, (PATCH_LO[0], PATCH_HI[0]), (PATCH_LO[1], PATCH_HI[1]), (0.017, 0.075))
    soft = cv2.GaussianBlur(paint, (0, 0), 0.56)
    coarse = cv2.resize(rng.normal(0, 0.025, (92, 154)).astype(np.float32),
                        (w, h), interpolation=cv2.INTER_CUBIC)
    def edge(a, lo, hi):
        return np.clip(np.minimum(a - lo, hi - a) / 0.065, 0, 1)
    mask = edge(y, PATCH_LO[1], PATCH_HI[1])[:, None] * edge(x, PATCH_LO[0], PATCH_HI[0])
    tint = np.array([0.49, 0.59, 0.62], np.float32)  # BGR for OpenCV.
    rgb = np.rint(np.clip(tint + ((soft + coarse) * mask)[..., None], 0, 1) * 255).astype(np.uint8)
    if not cv2.imwrite(str(path), rgb):
        raise OSError(f"failed to write {path}")


def export_existing_triangles(src, dst):
    with src.open("rb") as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), "little")
    if src.stat().st_size != 84 + count * FACET.itemsize:
        raise ValueError("unexpected source STL structure")
    a = np.fromfile(src, dtype=FACET, offset=84)
    xyz = a["xyz"]
    xz = xyz[:, :, [0, 2]]
    wall = np.abs(a["normal"][:, 1]) > 0.92
    wall &= (xyz[:, :, 1].min(axis=1) > 11.30) & (xyz[:, :, 1].max(axis=1) < 11.86)
    texture = wall & (xz.min(axis=1) < PATCH_HI).all(axis=1) & (xz.max(axis=1) > PATCH_LO).all(axis=1)
    if not texture.any():
        raise ValueError("no candidate surfaces for texture")
    points, v = np.unique(xyz.reshape(-1, 3), axis=0, return_inverse=True)
    ns, n = np.unique(a["normal"], axis=0, return_inverse=True)
    v = v.reshape(-1, 3) + 1
    n += 1
    # Round-trip exact original float32 vertices, crossing no geometry boundary.
    np.testing.assert_array_equal(points[v - 1], xyz)
    ids, uv_index = np.unique(v[texture], return_inverse=True)
    uv = (points[ids - 1][:, [0, 2]] - UV_LO) / (UV_HI - UV_LO)
    if not np.all((uv >= 0) & (uv <= 1)):
        raise ValueError("texture coordinates outside atlas")
    with dst.open("w", encoding="ascii", newline="\n") as f:
        f.write("mtllib board_panel.mtl\n")
        np.savetxt(f, points, fmt="v %.9g %.9g %.9g")
        np.savetxt(f, ns, fmt="vn %.9g %.9g %.9g")
        np.savetxt(f, uv, fmt="vt %.8f %.8f")
        f.write("usemtl arena_base\n")
        flat = v[~texture]
        norm = n[~texture]
        np.savetxt(f, np.column_stack((flat[:, 0], norm, flat[:, 1], norm, flat[:, 2], norm)),
                   fmt="f %d//%d %d//%d %d//%d")
        f.write("usemtl board_panel\n")
        flat = v[texture]
        norm = n[texture]
        t = uv_index.reshape(-1, 3) + 1
        np.savetxt(f, np.column_stack((flat[:, 0], t[:, 0], norm, flat[:, 1], t[:, 1], norm,
                                       flat[:, 2], t[:, 2], norm)), fmt="f %d/%d/%d %d/%d/%d %d/%d/%d")
    return count, int(texture.sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("resource_root", type=Path)
    args = ap.parse_args()
    model = args.resource_root.resolve() / "rmuc_2027"
    model.mkdir(parents=True, exist_ok=False)
    meshes = model / "meshes"
    meshes.mkdir()
    (model / "model.config").symlink_to(SOURCE / "model.config")
    tree = ET.parse(SOURCE / "model.sdf")
    arena = tree.getroot().find("./model/link")
    visual = arena.find(f"./visual[@name='{VISUAL}']")
    uri = visual.find("./geometry/mesh/uri")
    assert uri.text == f"meshes/{MESH}"
    for ref in arena.findall(".//uri"):
        filename = Path(ref.text).name
        link = meshes / filename
        if not link.is_symlink():
            link.symlink_to(SOURCE / "meshes" / filename)
    uri.text = "meshes/board_panel.obj"
    visual.remove(visual.find("material"))
    tree.write(model / "model.sdf", encoding="utf-8", xml_declaration=True)
    (meshes / "board_panel.mtl").write_text(
        "newmtl arena_base\nKa 0.310 0.295 0.235\nKd 0.620 0.590 0.470\n"
        "Ks 0.030 0.030 0.030\nNs 2\nillum 2\n\n"
        "newmtl board_panel\nKa 0.310 0.295 0.235\nKd 1 1 1\n"
        "Ks 0.030 0.030 0.030\nNs 2\nillum 2\nmap_Kd board_panel.png\n")
    weathered_panel(meshes / "board_panel.png")
    count, textured = export_existing_triangles(SOURCE / "meshes" / MESH, meshes / "board_panel.obj")
    print(f"Preserved {count} original triangles; {textured} assigned to the panel texture.")
    print(f"Candidate model: {model}")


if __name__ == "__main__":
    main()
