# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""New base_link -> lidar_cc rotation, with the lidar_cc children kept where they are in base_link.

imu_link and the two mirror mounts (and so lidar_ne / lidar_nw) are children of lidar_cc in the URDF,
so changing the lidar_cc joint alone would move them. This reads the current joints from the xacros,
applies the new lidar_cc rotation, and re-expresses the three child joints so that their base_link
poses do not change. Use it when only the lidar moved; if the IMU or a mirror lidar was re-measured
too, put that measurement in its joint instead.

    python3 tools/lidar_extrinsic/rederive_lidar_children.py <roll_deg> <pitch_deg> <yaw_deg> [--write]

The angles are base_link -> lidar_cc as lidar_vehicle_extrinsic_v2.py reports them. Without --write
it prints the new origins; with --write it edits these in place:
  eve_roof_mount.xacro   joint lidar_cc_mount_yaw
  eve_kia_soul_ev.xacro  roof_mount imu_xyz / imu_rpy, mirror_mount_ne / mirror_mount_nw origins
  lidar_lidar_calib config_ne.yaml / config_nw.yaml  initial guesses (= the mirror origins)
"""

import argparse
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
URDF = REPO / "src/interfacing/eve_description/urdf"
ROOF = URDF / "eve_roof_mount.xacro"
CAR = URDF / "eve_kia_soul_ev.xacro"
LL_CONFIG = REPO / "src/interfacing/calibration/lidar_lidar_calib/config"
XACRO = "{http://ros.org/wiki/xacro}"


def rpy_to_R(r, p, y):
    """URDF rpy (fixed axes X, Y, Z) -> rotation matrix Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def R_to_rpy(R):
    return (
        math.atan2(R[2, 1], R[2, 2]),
        math.asin(max(-1.0, min(1.0, -R[2, 0]))),
        math.atan2(R[1, 0], R[0, 0]),
    )


def T(xyz, rpy):
    M = np.eye(4)
    M[:3, :3] = rpy_to_R(*rpy)
    M[:3, 3] = xyz
    return M


def nums(s):
    return [float(v) for v in s.split()]


def fmt(M):
    r = R_to_rpy(M[:3, :3])
    xyz = " ".join(f"{v:.6f}" for v in M[:3, 3])
    return (
        xyz,
        " ".join(f"{v:.6f}" for v in r),
        " ".join(f"{math.degrees(v):+.3f}" for v in r),
    )


def read_joints():
    """Current origins as {name: (xyz string, rpy string)}."""
    out = {}
    for j in ET.parse(ROOF).iter("joint"):
        if j.get("name") == "lidar_cc_mount_yaw":
            o = j.find("origin")
            out["lidar_cc"] = (o.get("xyz"), o.get("rpy"))
    root = ET.parse(CAR).getroot()
    roof = root.find(f"{XACRO}roof_mount")
    if roof is None or roof.get("parent") != "base_link":
        raise SystemExit(f"{CAR.name}: expected xacro:roof_mount with parent base_link")
    out["imu"] = (roof.get("imu_xyz"), roof.get("imu_rpy"))
    for side in ("ne", "nw"):
        m = root.find(f"{XACRO}mirror_mount_{side}")
        if m is None or m.get("parent") != "lidar_cc":
            raise SystemExit(
                f"{CAR.name}: expected xacro:mirror_mount_{side} with parent lidar_cc"
            )
        o = m.find("origin")
        out[f"mirror_{side}"] = (o.get("xyz"), o.get("rpy"))
    missing = {"lidar_cc", "imu", "mirror_ne", "mirror_nw"} - out.keys()
    if missing or any(None in v for v in out.values()):
        raise SystemExit(
            f"could not read {sorted(missing) or 'all origins'} from the xacros"
        )
    return out


def replace_once(path, old, new):
    text = path.read_text()
    if text.count(old) != 1:
        raise SystemExit(
            f"{path.name}: expected exactly one {old!r}, found {text.count(old)}"
        )
    path.write_text(text.replace(old, new))


def write_lidar_lidar_guess(path, M):
    """Set the initial_translation_* / initial_rotation_* lines of a lidar_lidar_calib config."""
    text = path.read_text()
    rpy = R_to_rpy(M[:3, :3])
    values = dict(zip(("translation_x", "translation_y", "translation_z"), M[:3, 3]))
    values.update(zip(("rotation_roll", "rotation_pitch", "rotation_yaw"), rpy))
    for key, v in values.items():
        note = f"  # {math.degrees(v):.1f} degrees" if key == "rotation_yaw" else ""
        text, n = re.subn(
            rf"^(\s*initial_{key}:).*$", rf"\g<1> {v:.6f}{note}", text, flags=re.M
        )
        if n != 1:
            raise SystemExit(f"{path.name}: expected one initial_{key} line, found {n}")
    path.write_text(text)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("roll_deg", type=float)
    ap.add_argument("pitch_deg", type=float)
    ap.add_argument("yaw_deg", type=float)
    ap.add_argument("--write", action="store_true", help="edit the xacros in place")
    args = ap.parse_args()

    cur = read_joints()
    lid_xyz = nums(cur["lidar_cc"][0])
    old = T(lid_xyz, nums(cur["lidar_cc"][1]))
    new = T(
        lid_xyz,
        [math.radians(a) for a in (args.roll_deg, args.pitch_deg, args.yaw_deg)],
    )
    rel = np.linalg.inv(new) @ old  # new lidar_cc <- old lidar_cc

    rows = [("lidar_cc", cur["lidar_cc"], new)]
    for name in ("imu", "mirror_ne", "mirror_nw"):
        child = T(nums(cur[name][0]), nums(cur[name][1]))
        moved = rel @ child
        # the child's base_link pose must be unchanged
        assert np.allclose(new @ moved, old @ child, atol=1e-9), name
        rows.append((name, cur[name], moved))

    print(f"{'joint':<10} {'':<4} {'xyz':<32} {'rpy (rad)':<30} rpy (deg)")
    for name, (xyz0, rpy0), M in rows:
        deg0 = " ".join(f"{math.degrees(v):+.3f}" for v in nums(rpy0))
        xyz, rpy, deg = fmt(M)
        print(f"{name:<10} {'now':<4} {xyz0:<32} {rpy0:<30} {deg0}")
        print(f"{'':<10} {'new':<4} {xyz:<32} {rpy:<30} {deg}")

    if not args.write:
        print("\n(dry run; pass --write to edit the xacros)")
        return
    _, (lx, lr), M = rows[0]  # the lidar_cc translation is not changed, keep its text
    replace_once(
        ROOF,
        f'<origin xyz="{lx}" rpy="{lr}"/>',
        f'<origin xyz="{lx}" rpy="{fmt(M)[1]}"/>',
    )
    _, (ix, ir), M = rows[1]
    xyz, rpy, _ = fmt(M)
    replace_once(CAR, f'imu_xyz="{ix}"', f'imu_xyz="{xyz}"')
    replace_once(CAR, f'imu_rpy="{ir}"', f'imu_rpy="{rpy}"')
    for name, (mx, mr), M in rows[2:]:
        replace_once(
            CAR,
            f'<origin xyz="{mx}" rpy="{mr}"/>',
            '<origin xyz="{}" rpy="{}"/>'.format(*fmt(M)[:2]),
        )
        write_lidar_lidar_guess(LL_CONFIG / f"config_{name.split('_')[1]}.yaml", M)
    for p in (ROOF, CAR, LL_CONFIG / "config_ne.yaml", LL_CONFIG / "config_nw.yaml"):
        print(f"wrote {p.relative_to(REPO)}")


if __name__ == "__main__":
    main()
