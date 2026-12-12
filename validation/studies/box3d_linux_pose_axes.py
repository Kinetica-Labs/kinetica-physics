"""Проверяет мировой pose после i против независимой записи того же тела до i+1."""
import argparse
import json
import struct
from pathlib import Path

import numpy as np

from box3d_linux_run import ENGINES, SCENES, sha


def compare(poses_path, tape_path):
    raw = tape_path.read_bytes()
    magic, bodies, frames = struct.unpack_from("<8sII", raw)
    record = np.dtype([("frame", "<u4"), ("body", "<f4", (bodies, 13))])
    tape = np.frombuffer(raw, offset=16, dtype=record)
    poses = np.loadtxt(poses_path)
    if magic != b"KPSTATE1" or frames != 600 or poses.shape != (frames, 7 * bodies):
        raise ValueError("incompatible pose table and tape")
    if not np.array_equal(tape["frame"], np.arange(frames)) or not np.isfinite(poses).all():
        raise ValueError("missing frame or nonfinite pose")
    pose = poses.reshape(frames, bodies, 7)
    expected = tape["body"][1:, :, :7].copy()
    observed = pose[:-1].astype("<f4")
    different = np.any(observed.view("<u4") != expected.view("<u4"), axis=2)
    delta_p = np.linalg.norm(observed[:, :, :3] - expected[:, :, :3], axis=2)
    actual_q, reference_q = observed[:, :, 3:], expected[:, :, 3:]
    q1 = np.linalg.norm(actual_q - reference_q, axis=2)
    q2 = np.linalg.norm(actual_q + reference_q, axis=2)
    norm_error = np.abs(np.linalg.norm(pose[:, :, 3:], axis=2) - 1)
    return dict(bodies=bodies, frame_transitions=frames-1, poses_checked=int(different.size),
                differing_binary32_body_poses=int(different.sum()), max_position_m=float(delta_p.max()),
                max_quaternion_chord=float(np.minimum(q1, q2).max()),
                max_written_unit_norm_error=float(norm_error.max()), tape_sha256=sha(tape_path),
                poses_sha256=sha(poses_path))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("poses", "tapes", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    results = {}
    for scene in SCENES:
        for engine in ENGINES:
            name = f"{scene}-{engine}"
            results[name] = compare(args.poses/(name+".poses"), args.tapes/(name+".kpstate"))
    args.output.write_text(json.dumps(results, indent=2)+"\n")
