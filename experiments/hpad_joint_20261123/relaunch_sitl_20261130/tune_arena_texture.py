"""Retexture the arena candidate while reusing its meshes and collision data."""
import argparse
import json
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from prepare_arena_texture import AXES, HIGH, LOW, PROJECTIONS, SOURCE, UV_HI, UV_LO


def noise(rng, shape, period):
    h, w = shape
    grid = rng.random((max(2, round(h / period)), max(2, round(w / period))),
                      dtype=np.float32)
    return cv2.resize(grid - .5, (w, h), interpolation=cv2.INTER_CUBIC)


def wear_pattern(shape, seed, metres_per_pixel, *, elongated=False):
    """Mix angular marks of different sizes and a fine, non-repeating grain."""
    rng = np.random.default_rng(seed)
    h, w = shape
    marks = np.zeros(shape, np.float32)
    mx, my = metres_per_pixel
    area = w * h * mx * my
    for density, r_min, r_max, amp in ((12, .065, .19, .54), (47, .023, .069, .62),
                                        (110, .008, .026, .40)):
        size = round(area * density)
        for x, y, r, angle, skew, value in rng.uniform(0, 1, (size, 6)):
            radius = r_min + (r_max - r_min) * r
            tips = 5 + int(angle * 3)
            t = np.arange(tips) * (2 * np.pi / tips) + angle * 2 * np.pi
            scale = radius * rng.uniform(.56, 1.25, tips)
            px = x*w + scale * np.cos(t) / mx
            py = y*h + scale * np.sin(t) * (.64 + .65*skew) * (1.55 if elongated else 1) / my
            p = np.rint(np.column_stack((px, py))).astype(np.int32)
            contrast = (-1 if value < .57 else 1) * (.48 + .52 * rng.random()) * amp
            cv2.fillPoly(marks, [p], float(contrast))
    marks = cv2.GaussianBlur(marks, (0, 0), .54)
    edge_x = cv2.Sobel(marks, cv2.CV_32F, 1, 0) / 4
    edge_y = cv2.Sobel(marks, cv2.CV_32F, 0, 1) / 4
    return np.clip(marks + .31*edge_x - .37*edge_y
                   + .14*noise(rng, shape, 6) + .13*noise(rng, shape, 27), -.85, .77)


def make_panel(width, height, extra=False):
    # Work only on the strip that is visible after the flip. Keep the rest tan.
    lo = np.array([21.82, .24])
    hi = np.array([24.79, .78])
    dims = np.array([width-1, height-1])
    s, t = np.rint((lo - UV_LO) / (UV_HI - UV_LO) * dims).astype(int)
    e, b = np.rint((hi - UV_LO) / (UV_HI - UV_LO) * dims).astype(int)
    h, w = b-t+1, e-s+1
    detail = wear_pattern((h, w), 271152, (UV_HI - UV_LO)/dims)
    if extra:
        # Make smaller surface chips distinct rather than turning up the broad pattern.
        grains = wear_pattern((h, w), 271167, (UV_HI - UV_LO)/dims * 1.65)
        detail = np.clip(detail * 1.19 + grains * .57, -.94, .87)
    gy, gx = np.ogrid[:h, :w]
    fade = np.minimum(np.minimum(gx, w-1-gx), np.minimum(gy, h-1-gy))/6
    sheet = np.zeros((height, width), np.float32)
    sheet[height-1-b:height-t, s:e+1] = detail*np.clip(fade, 0, 1)
    return sheet


def colored(sheet, tint):
    if tint.max() < .06:
        # Fine contrast on the dark deck while keeping the H and tags bright.
        return np.repeat(np.clip(.10 + .37 * sheet, .018, .37)[..., None], 3, axis=2)
    strength = .55 if tint.min() > .8 else 1.06
    return tint[::-1] * (1 + strength * sheet[..., None])


def balance_weight(name, label, width, height):
    if label == "panel":
        return 1.
    if label == "yz":
        # East-facing surfaces viewed from the tilted landing pose.
        y = np.linspace(LOW[1], HIGH[1], width)
        keep = np.clip((np.abs(y - 7.64) - .85) / 1.1, 0, 1)
        return (.12 + .88*keep)[None, :, None]
    if label == "xy":
        # Save most of the existing texture in the close, low-angle landing view.
        x = np.linspace(LOW[0], HIGH[0], width)
        y = np.linspace(HIGH[1], LOW[1], height)
        zone = np.clip((x - 22.3) / 1.1, 0, 1)[None, :] * np.clip((8.55 - y) / .68, 0, 1)[:, None]
        return (1 - .94*zone)[..., None]
    if name not in ("arena_black", "arena_white"):
        # Lateral colors on wide surfaces already provide a stable octave mix.
        return .38
    return .70


def protected_weight(name, label, width, height):
    if label == "panel":
        return 1.
    if label == "xz":
        x = np.linspace(LOW[0], HIGH[0], width)
        return (1 - np.clip((x - 23.2) / 1.25, 0, 1))[None, :, None]
    if label == "yz":
        y = np.linspace(LOW[1], HIGH[1], width)
        return np.clip((np.abs(y - 7.8) - 1.45) / .65, 0, 1)[None, :, None]
    x = np.linspace(LOW[0], HIGH[0], width)
    y = np.linspace(HIGH[1], LOW[1], height)
    landing = np.clip((x - 22.) / 1.4, 0, 1)[None, :]
    landing = landing * (1 - np.clip((y - 9.1) / .8, 0, 1))[:, None]
    weight = (1 - landing)[..., None]
    if name == "arena_black":
        # Keep the black deck contrast; strengthen markings on the deck only.
        deck = (1 - np.clip((np.abs(x - 13.12) - 1.4) / .7, 0, 1))[None, :]
        deck = deck * (1 - np.clip((np.abs(y - 7.03) - .9) / .5, 0, 1))[:, None]
        weight = weight * (1 + .3*deck[..., None])
    return weight


def dark_deck_mask(label, width, height):
    ix = PROJECTIONS.index(label)
    u, v = AXES[ix]
    def zone(axis, count, reverse=False):
        lo, hi = LOW[axis], HIGH[axis]
        center, half, feather = ((13.12, 2.3, 1.), (7.03, 1.1, .5), (1.65, .66, .40))[axis]
        dist = np.abs((np.linspace(hi, lo, count) if reverse else np.linspace(lo, hi, count)) - center)
        return 1 - np.clip((dist - half) / feather, 0, 1)
    return (zone(v, height, True)[:, None] * zone(u, width)[None, :])[..., None]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("base", type=Path, help="generated full-arena texture resource root")
    p.add_argument("output", type=Path, help="new resource root")
    p.add_argument("--balance-landing", action="store_true", help="blend with the base texture in the tilted landing area")
    p.add_argument("--protect-landing", action="store_true", help="preserve proven surface appearance in the close landing view")
    p.add_argument("--extra-detail", action="store_true", help="add finer panel and deck texture to the protected landing variant")
    args = p.parse_args()
    if args.extra_detail and not args.protect_landing:
        p.error("--extra-detail requires --protect-landing")
    if args.protect_landing and args.balance_landing:
        p.error("choose one landing blend")
    base, target = args.base.resolve(), args.output.resolve()
    src_model = base / "rmuc_2027"
    src, dst = src_model / "meshes", target / "rmuc_2027/meshes"
    manifest = json.loads((base / "texture_manifest.json").read_text())
    tints = {}
    for visual in ET.parse(SOURCE / "model.sdf").findall("./model/link/visual"):
        tints[visual.get("name")] = np.array(visual.findtext("material/diffuse").split()[:3], float)
    if manifest.keys() != tints.keys():
        raise ValueError("arena visual roster changed")

    target.mkdir(exist_ok=False)
    dst.mkdir(parents=True)
    for name in ("model.sdf", "model.config"):
        shutil.copyfile(src_model / name, dst.parent / name)
    shutil.copyfile(base / "texture_manifest.json", target / "texture_manifest.json")
    for resource in src.iterdir():
        destination = dst / resource.name
        if resource.suffix == ".obj":
            os.link(resource, destination)
        elif resource.suffix == ".mtl":
            shutil.copyfile(resource, destination)
        elif resource.is_symlink():
            destination.symlink_to(resource.resolve(strict=True))
    cache = {}
    for name, counts in manifest.items():
        for axis, label in enumerate(PROJECTIONS):
            if not counts[label]:
                continue
            filename = f"{name}_{label}.png"
            previous = cv2.imread(str(src / filename), cv2.IMREAD_COLOR)
            if previous is None:
                raise OSError(f"could not read {filename}")
            h, w = previous.shape[:2]
            key = (label, h, w)
            if key not in cache:
                if label == "panel":
                    cache[key] = make_panel(w, h, args.extra_detail)
                else:
                    dims = list(AXES[axis])
                    spacing = (HIGH - LOW)[dims] / np.array([w-1, h-1])
                    cache[key] = wear_pattern((h, w), 271140 + axis, spacing, elongated=(label == "xy"))
            rgb = np.clip(colored(cache[key], tints[name]), 0, 1) * 255
            if args.balance_landing or args.protect_landing:
                fn = protected_weight if args.protect_landing else balance_weight
                weight = fn(name, label, w, h)
                rgb = previous * (1 - weight) + rgb * weight
            if args.extra_detail and name == "arena_black":
                deck = dark_deck_mask(label, w, h)
                detail = 255 * np.clip(.155 + .63 * cache[key][..., None], .012, .52)
                rgb = rgb * (1 - deck) + detail * deck
            rgb = np.rint(np.clip(rgb, 0, 255)).astype(np.uint8)
            if not cv2.imwrite(str(dst / filename), rgb):
                raise OSError(f"could not write {filename}")
    print(f"Texture-only candidate: {target}")


if __name__ == "__main__":
    main()
