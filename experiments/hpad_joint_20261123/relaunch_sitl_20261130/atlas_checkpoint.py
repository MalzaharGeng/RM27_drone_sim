"""Versioned Atlas + H-pad reference storage; no filter state or flight permission."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import shutil


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def identifier(name):
    if not isinstance(name, str) or not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,63}", name):
        raise ValueError("invalid storage identifier")
    return name


def sha(value):
    if not isinstance(value, str) or not re.fullmatch(r"[a-f0-9]{64}", value):
        raise ValueError("invalid fingerprint")


@dataclass(frozen=True)
class Reference:
    site: str
    version: str
    run_id: str
    scene_sha256: str
    calibration_sha256: str
    vocabulary_sha256: str
    producer_sha256: str
    map_id: int
    reference_epoch: int
    clock_epoch: int
    last_healthy_sim_us: int
    pad_origin_in_map_m: tuple
    pad_to_map_quat_wxyz: tuple

    def validate(self):
        for name in (self.site, self.version, self.run_id):
            identifier(name)
        for value in (self.scene_sha256, self.calibration_sha256, self.vocabulary_sha256, self.producer_sha256):
            sha(value)
        for value in (self.map_id, self.reference_epoch, self.clock_epoch, self.last_healthy_sim_us):
            if type(value) is not int or value < 0:
                raise ValueError("invalid map/time identity")
        if self.last_healthy_sim_us == 0:
            raise ValueError("missing healthy observation time")
        p, q = self.pad_origin_in_map_m, self.pad_to_map_quat_wxyz
        if len(p) != 3 or len(q) != 4 or not all(map(math.isfinite, (*p, *q))) or abs(math.hypot(*q)-1) > 1e-5:
            raise ValueError("invalid H-pad rigid transform")


def publish(store, archive, reference, *, saved_map_id, keyframes, save_succeeded):
    """Call after the asynchronous Atlas saver returns success for this map.

    The manifest is the commit marker; a partially written directory cannot
    be opened by a reader. Reserve an independent version for every candidate.
    """
    reference.validate()
    if (save_succeeded is not True or type(saved_map_id) is not int or saved_map_id != reference.map_id
            or type(keyframes) is not int or keyframes <= 0):
        raise ValueError("no successful save for this map")
    if archive.suffix != ".osa" or not archive.is_file() or archive.stat().st_size == 0:
        raise ValueError("empty or missing Atlas archive")
    version = Path(store) / reference.site / reference.calibration_sha256 / reference.version
    version.mkdir(parents=True, exist_ok=False)
    target = version / "atlas.osa"
    shutil.copyfile(archive, target)
    pending = version / "manifest.pending"
    pending.write_text(json.dumps(dict(schema_version=1, atlas_sha256=digest(target), keyframes=keyframes,
                                       reference=asdict(reference)), indent=2, allow_nan=False)+"\n",
                       encoding="utf-8")
    pending.rename(version/"manifest.json")
    return version


def open_candidate(version, *, site, scene_sha256, calibration_sha256, vocabulary_sha256):
    """Check integrity/identity; callers still have to load and relocalize."""
    version = Path(version)
    manifest = json.loads((version/"manifest.json").read_text(encoding="utf-8"))
    if not isinstance(manifest, dict) or set(manifest) != {"schema_version", "atlas_sha256", "keyframes", "reference"}:
        raise ValueError("invalid checkpoint manifest")
    if (type(manifest["schema_version"]) is not int or manifest["schema_version"] != 1
            or type(manifest["keyframes"]) is not int or manifest["keyframes"] <= 0):
        raise ValueError("unsupported schema or missing keyframes")
    ref = Reference(**manifest["reference"])
    ref.validate()
    if (ref.site, ref.scene_sha256, ref.calibration_sha256, ref.vocabulary_sha256) != (
            site, scene_sha256, calibration_sha256, vocabulary_sha256):
        raise ValueError("checkpoint does not match the site, scene, calibration or vocabulary")
    path = version/"atlas.osa"
    sha(manifest["atlas_sha256"])
    if not path.is_file() or path.stat().st_size == 0 or digest(path) != manifest["atlas_sha256"]:
        raise ValueError("Atlas missing, empty or corrupt")
    return path, ref
