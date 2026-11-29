"""Read world positions from dMapper little-endian snapshot v1, without changing it.

Source contract: src/infrastructure/odometry_snapshot_file.cpp. This reader does
not certify the stored settings hash against a TOML; run provenance does that.
Snapshot seconds are converted to decimal nanoseconds identically within this
stage. Never match them approximately to the rounded final CSV timestamps.
"""
from pathlib import Path
from decimal import Decimal
import struct
import math


def load_snapshot(path, with_metadata=False, with_poses=False):
    from trajectory_seams import validate
    data = Path(path).read_bytes()
    offset = 0

    def take(fmt):
        nonlocal offset
        size = struct.calcsize("<" + fmt)
        if offset + size > len(data):
            raise ValueError("truncated odometry snapshot")
        values = struct.unpack_from("<" + fmt, data, offset)
        offset += size
        return values

    def array(width):
        count, = take("Q")
        if count > 100_000_000 or count > (len(data) - offset) // (8 * width):
            raise ValueError("invalid snapshot list length")
        return [take(str(width) + "d") for _ in range(count)]

    magic, version, settings_hash, windows = take("8sIQQ")
    if magic != b"DMSNAP01" or version not in (1, 2):
        raise ValueError("unsupported odometry snapshot format")
    if windows > 1_000_000 or windows > len(data) // 256:
        raise ValueError("invalid snapshot window count")
    rows = []
    poses_out = []
    starts = []
    for _ in range(windows):
        poses, model, stamps, angles, accel = array(16), array(16), array(2), array(3), array(3)
        state = take("27d")
        if not poses or not (len(poses) == len(model) == len(stamps) == len(angles)) or len(accel) not in (0, len(poses)):
            raise ValueError("inconsistent snapshot window arrays")
        starts.append({"time_s": stamps[0][0], "position": poses[0][12:15]})
        for values in (*poses, *model, *stamps, *angles, *accel, state):
            if not all(math.isfinite(v) for v in values):
                raise ValueError("non-finite snapshot data")
        for p, t in zip(poses, stamps):
            if any(abs(p[i] - v) > 1e-12 for i, v in ((3, 0), (7, 0), (11, 0), (15, 1))):
                raise ValueError("invalid snapshot affine matrix")
            poses_out.append(p)
            rows.append((Decimal(str(t[0])) * Decimal(1_000_000_000), p[12], p[13], p[14]))
    tail = take("18d")
    if version >= 2:  # the windows' readings (odometry_snapshot_file.h): a count, then per window a flag and 65 bytes if set
        if take("Q")[0] != windows:
            raise ValueError("invalid snapshot readings count")
        for _ in range(windows):
            if take("B")[0]:
                offset += 65
    if offset != len(data) or not all(math.isfinite(v) for v in tail):
        raise ValueError("invalid snapshot tail or trailing bytes")
    validate(rows)
    if with_poses:  # the 16 numbers of each node's pose, column-major as stored (rotation: p[0:3], p[4:7], p[8:11] are its columns)
        return rows, poses_out
    return (rows, {"settings_hash": settings_hash, "windows": starts}) if with_metadata else rows


def _translation_offsets(data):
    """The byte offsets of every node's translation (p[12:15]) in the windows' poses and in their motion-model poses,
    in node order (the layout load_snapshot reads). -> (pose offsets, motion-model offsets)"""
    offset = 8 + 4 + 8
    windows, = struct.unpack_from("<Q", data, offset)
    offset += 8
    poses, model = [], []
    for _ in range(windows):
        for width, out in ((16, poses), (16, model), (2, None), (3, None), (3, None)):
            count, = struct.unpack_from("<Q", data, offset)
            offset += 8
            if out is not None:
                out.extend(offset + 8 * (16 * i + 12) for i in range(count))
            offset += 8 * width * count
        offset += 8 * 27
    return poses, model


def write_positions(path, out, positions):
    """A copy of the odometry snapshot `path` at `out` with every node's position replaced by `positions` ((n, 3), node
    order as load_snapshot gives it), in the windows' poses and in their motion-model poses (after the odometry both
    are the same poses). Rotations, times, the settings hash and everything else stay byte for byte. The copy is read
    back with load_snapshot and checked. -> the largest position change [m]"""
    data = bytearray(Path(path).read_bytes())
    rows, before = load_snapshot(path, with_poses=True)
    poses, model = _translation_offsets(data)
    if not (len(poses) == len(model) == len(rows) == len(positions)):
        raise ValueError(f"{len(positions)} positions for a snapshot of {len(rows)} nodes")
    for i, xyz in enumerate(positions):
        xyz = [float(v) for v in xyz]
        if not all(math.isfinite(v) for v in xyz):
            raise ValueError("non-finite position")
        old_model = struct.unpack_from("<3d", data, model[i])
        old_pose = struct.unpack_from("<3d", data, poses[i])
        if old_model != old_pose:
            raise ValueError(f"node {i}: the motion-model pose is not the pose (not an odometry snapshot as written)")
        struct.pack_into("<3d", data, poses[i], *xyz)
        struct.pack_into("<3d", data, model[i], *xyz)
    Path(out).write_bytes(bytes(data))
    rows2, after = load_snapshot(out, with_poses=True)
    for p, q, xyz in zip(before, after, positions):
        if p[:12] != q[:12] or p[15] != q[15] or tuple(q[12:15]) != tuple(float(v) for v in xyz):
            raise ValueError("the written snapshot does not read back as written")
    if [r[0] for r in rows2] != [r[0] for r in rows]:
        raise ValueError("node times changed")
    return max(math.dist(p[12:15], q[12:15]) for p, q in zip(before, after))
