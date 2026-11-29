#!/usr/bin/env python3
"""在新目录重建 H 台试验使用的场景差异资源，并核对冻结哈希。"""
import argparse
from hashlib import file_digest
from pathlib import Path
import shutil
import struct
import tempfile

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
REPO = HERE.parents[2]
FROZEN = HERE / "frozen_inputs"
ARENA = Path("rm27_sim/models/rmuc_2027")
TAGS = Path("rm27_sim/models/rm27_hangar_apriltags/meshes")
RECORD_SIZE = 50
CHUNK_SIZE = RECORD_SIZE * 8192


def sha256(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def double_sided(source, target):
    """保留原三角面，再附加反向法线和绕序的背面。"""
    with source.open("rb") as stream:
        header = stream.read(80)
        size = stream.read(4)
        if len(header) != 80 or len(size) != 4:
            raise ValueError(f"二进制 STL 头不完整：{source}")
        count, = struct.unpack("<I", size)
        if source.stat().st_size != 84 + RECORD_SIZE * count:
            raise ValueError(f"STL 面数与文件长度不一致：{source}")
        with target.open("xb") as out:
            out.write(header + struct.pack("<I", 2 * count))
            shutil.copyfileobj(stream, out, CHUNK_SIZE)
            stream.seek(84)
            while chunk := stream.read(CHUNK_SIZE):
                reverse = bytearray(chunk)
                for offset in range(0, len(reverse), RECORD_SIZE):
                    for sign in (3, 7, 11):
                        reverse[offset + sign] ^= 0x80
                    reverse[offset + 24:offset + 36] = chunk[offset + 36:offset + 48]
                    reverse[offset + 36:offset + 48] = chunk[offset + 24:offset + 36]
                out.write(reverse)


def materialize(directory):
    if directory.exists() or directory.is_symlink() or not directory.parent.is_dir():
        raise ValueError("输出目录必须尚不存在，且其父目录已存在")
    pinned = {Path(path): digest for digest, path in
              (line.split("  ", 1) for line in (HERE / "baseline.sha256").read_text().splitlines())}
    meshes = sorted(p for p in pinned if p.parent == ARENA / "meshes" and p.suffix == ".stl")
    if len(meshes) != 10:
        raise ValueError("冻结清单缺少场地网格")
    with tempfile.TemporaryDirectory(prefix=".hpad-scene-", dir=directory.parent) as temp:
        bundle = Path(temp) / "scene"
        for relative in meshes:
            source, target = REPO / relative, bundle / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            if sha256(source) == pinned[relative]:
                shutil.copy2(source, target)
            else:
                double_sided(source, target)
            if sha256(target) != pinned[relative]:
                raise ValueError(f"无法从当前仓库重建冻结网格：{relative}")
        assets = {
            ARENA / "model.config": FROZEN / ARENA / "model.config",
            ARENA / "model.sdf": REPO / ARENA / "model.sdf",
            **{p: FROZEN / p for p in pinned if p.parent == TAGS and p.suffix == ".obj"},
        }
        for asset in ("rm27_hangar_front_tag.sdf", "meshes/arena_safety_net.obj"):
            path = EXP.relative_to(REPO) / "hangar_front_tag" / asset
            assets[path] = REPO / path
        for relative, source in assets.items():
            target = bundle / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
            if relative in pinned and sha256(target) != pinned[relative]:
                raise ValueError(f"冻结资源校验不一致：{relative}")
        if directory.exists():
            raise ValueError("输出目录已存在")
        bundle.rename(directory)
    return len(meshes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        count = materialize(args.output.absolute())
    except (OSError, ValueError, struct.error) as exc:
        parser.exit(1, f"{exc}\n")
    print(f"已重建并校验 {count} 个双面 STL：{args.output}")


if __name__ == "__main__":
    main()
