"""Export a ROS-free rig_calib manifest and an independent SciPy solution.

The centre records come from the legacy hole board and are used strictly as
offline backend measurements; this script never reads a bag or calls the
annulus front-end. Pairing, deduplication, centre permutation, initialization
and the scalar Cauchy objective follow joint_solve_reference.py unchanged.

Example (run from the repository root, with Python's isolated mode):
  python3 -I tools/reference/export_joint_fixture.py \
    --camera-config <reference-data>/camera_config.yaml \
    --corners /tmp/fast_calib2_corners.json \
    --records <reference-data>/output/cam*_scene*/circle_center_record.txt \
    --output /tmp/fast_calib2_joint_fixture.json

Alternatively pass --images cam*_scene*.jpg to detect and fit the corners.
The resulting manifest is accepted by rig_calib and by the C++ regression
test via ORBVI_JOINT_FIXTURE; expected_* fields are independent test metadata.
"""

import argparse
import json
import os
import re
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board_pose_check import board_corners, detect, solve_pose
from check_center_records import ang, best_order, kabsch, pts
from joint_solve_reference import HOLES, se3, tf, vec
from ts_model import load_camera_config


def observations(args, rig):
    result = []
    model = board_corners(args.half_width, args.half_height, args.marker_size)
    if args.corners:
        items = json.loads(Path(args.corners).read_text())
    else:
        items = []
        for path in sorted(args.images):
            matches = re.findall(r"cam(\d+)", str(path))
            if not matches:
                raise ValueError(f"Cannot infer camera index from {path}")
            camera_index = int(matches[-1])
            image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError(f"Cannot read image {path}")
            detected, ids = detect(image)
            keep = [k for k, marker_id in enumerate(ids) if marker_id in model]
            if not keep:
                raise ValueError(f"No configured board markers in {path}")
            board_points = np.vstack([model[ids[k]] for k in keep])
            pixels = np.vstack([detected[k].reshape(4, 2) for k in keep]).astype(float)
            pose, _, _ = solve_pose(rig[camera_index][0], board_points, pixels)
            items.append(dict(image=os.path.basename(path), cam=camera_index,
                              ids=[int(ids[k]) for k in keep],
                              board_pts=board_points.tolist(), corners_px=pixels.tolist(),
                              rvec=pose[:3].tolist(), t_m=pose[3:].tolist()))
    for item in items:
        camera_index = int(item["cam"])
        if camera_index not in rig:
            raise ValueError(f"Unknown camera index {camera_index}")
        ids = [int(marker_id) for marker_id in item["ids"]]
        points = np.vstack([model[marker_id] for marker_id in ids])
        pixels = np.asarray(item["corners_px"], dtype=float)
        if pixels.shape != (len(points), 2):
            raise ValueError(f"Corner count mismatch in {item['image']}")
        # Reuse exported poses only when the exported board geometry matches.
        # This permits explicit board-size experiments without stale poses.
        old_points = np.asarray(item.get("board_pts", []), dtype=float)
        if ("rvec" in item and "t_m" in item and old_points.shape == points.shape
                and np.allclose(old_points, points, rtol=0, atol=1e-12)):
            pose = np.r_[item["rvec"], item["t_m"]]
        else:
            pose, _, _ = solve_pose(rig[camera_index][0], points, pixels)
        T_camera_board = se3(pose)
        result.append(dict(name=os.path.basename(item["image"]), cam=camera_index,
                           ids=ids, O=points, I=pixels, T_cb=T_camera_board,
                           T_0b=rig[camera_index][1] @ T_camera_board, lidar=None))
    if len({s["name"] for s in result}) != len(result):
        raise ValueError("Image basenames must uniquely identify scenes")
    return sorted(result, key=lambda scene: scene["name"])


def pair_records(scenes, paths):
    seen = set()
    for path in paths:
        camera_matches = re.findall(r"cam(\d+)", str(path))
        if not camera_matches:
            raise ValueError(f"Cannot infer camera index from {path}")
        camera_index = int(camera_matches[-1])
        text = Path(path).read_text()
        lidar_rows = re.findall(r"lidar_centers: (.*)", text)
        camera_rows = re.findall(r"qr_centers: (.*)", text)
        if len(lidar_rows) != len(camera_rows):
            raise ValueError(f"Unpaired centre record entries in {path}")
        for lidar_row, camera_row in zip(lidar_rows, camera_rows):
            lidar, camera = pts(lidar_row), pts(camera_row)
            if lidar.shape != (4, 3) or camera.shape != (4, 3):
                raise ValueError(f"Exactly four finite centres are required in {path}")
            if not np.isfinite(lidar).all() or not np.isfinite(camera).all():
                raise ValueError(f"Nonfinite centre in {path}")
            key = tuple(sorted(map(tuple, np.round(lidar, 4))))
            if key in seen:
                continue
            seen.add(key)
            best = None
            for scene in scenes:
                if scene["cam"] != camera_index:
                    continue
                predicted = tf(scene["T_cb"], HOLES)
                distance = max(np.min(np.linalg.norm(predicted[:, None] - camera[None], axis=2), axis=1))
                if best is None or distance < best[0]:
                    best = distance, scene
            if best is None or best[0] > 0.03:
                print(f"Unmatched record in {path}", file=sys.stderr)
                continue
            distance, scene = best
            if scene["lidar"] is not None:
                print(f"Duplicate scene match ignored: {scene['name']}", file=sys.stderr)
                continue
            lidar_ordered, _ = best_order(lidar, camera)
            slots = [int(np.argmin(np.linalg.norm(tf(scene["T_cb"], HOLES) - point, axis=1)))
                     for point in camera]
            if len(set(slots)) != 4:
                raise ValueError(f"Record in {path} does not map to four distinct board slots")
            # The reference residual is Lo[k] against HOLES[slot[k]]. Sorting
            # both into slot order leaves its scalar objective unchanged.
            scene["lidar"] = np.empty((4, 3))
            for k, slot in enumerate(slots):
                scene["lidar"][slot] = lidar_ordered[k]
            scene["match_m"] = float(distance)
    return [scene for scene in scenes if scene["lidar"] is not None]


def solve_reference(rig, scenes, sigma_pixel, sigma_lidar):
    source = np.vstack([scene["lidar"] for scene in scenes])
    target = np.vstack([tf(scene["T_0b"], HOLES) for scene in scenes])
    rotation, translation = kabsch(source, target)
    initial_lidar = np.eye(4)
    initial_lidar[:3, :3], initial_lidar[:3, 3] = rotation, translation

    def solve(selected):
        initial = np.r_[vec(initial_lidar), np.concatenate([vec(scene["T_0b"]) for scene in selected])]

        def residual(unknown):
            T_0l, values = se3(unknown[:6]), []
            for k, scene in enumerate(selected):
                T_0b = se3(unknown[6 + 6 * k:12 + 6 * k])
                camera, T_0c = rig[scene["cam"]]
                projected = camera.project(tf(np.linalg.inv(T_0c) @ T_0b, scene["O"]))
                values.append(((projected - scene["I"]) / sigma_pixel).ravel())
                values.append(((tf(T_0l, scene["lidar"]) - tf(T_0b, HOLES)) / sigma_lidar).ravel())
            return np.concatenate(values)

        return least_squares(residual, initial, loss="cauchy", f_scale=2.0)

    solution = solve(scenes)
    if not solution.success:
        raise RuntimeError(f"SciPy reference did not converge: {solution.message}")
    T_0l = se3(solution.x[:6])
    changes = []
    if len(scenes) > 1:
        for omitted in range(len(scenes)):
            validation = solve(scenes[:omitted] + scenes[omitted + 1:])
            if not validation.success:
                raise RuntimeError(f"SciPy leave-one-out did not converge for {scenes[omitted]['name']}")
            transform = se3(validation.x[:6])
            changes.append(dict(omitted_scene=scenes[omitted]["name"],
                                rotation_change_deg=float(ang(transform[:3, :3].T @ T_0l[:3, :3])),
                                translation_change_m=float(np.linalg.norm(transform[:3, 3] - T_0l[:3, 3]))))
    return T_0l, float(solution.cost), changes


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera-config", required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--corners", help="JSON from board_pose_check.py --dump-corners")
    source.add_argument("--images", nargs="+")
    parser.add_argument("--records", nargs="+", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--marker-size", type=float, default=0.20)
    parser.add_argument("--half-width", type=float, default=0.55)
    parser.add_argument("--half-height", type=float, default=0.35)
    parser.add_argument("--sigma-px", type=float, default=1.0)
    parser.add_argument("--sigma-lidar", type=float, default=0.005)
    args = parser.parse_args()
    if any(not np.isfinite(v) or v <= 0 for v in
           (args.marker_size, args.half_width, args.half_height, args.sigma_px, args.sigma_lidar)):
        parser.error("Board dimensions and noise scales must be positive and finite")
    rig = load_camera_config(args.camera_config)
    scenes = pair_records(observations(args, rig), args.records)
    if not scenes:
        raise ValueError("No image/centre scene pairs were found")
    T_0l, cost, changes = solve_reference(rig, scenes, args.sigma_px, args.sigma_lidar)
    fixture = dict(camera_config_path=str(Path(args.camera_config).resolve()),
                   board=dict(marker_size=args.marker_size, marker_half_width=args.half_width,
                              marker_half_height=args.half_height, center_width=0.5, center_height=0.4),
                   solver=dict(max_board_reproj_rms_px=2.0, sigma_pixel_px=args.sigma_px,
                               sigma_center_m=args.sigma_lidar, cauchy_scale=2.0),
                   scenes=[], expected_T_cam0_lidar=T_0l.tolist(), expected_scipy_cost=cost,
                   expected_leave_one_out=changes)
    for scene in scenes:
        fixture["scenes"].append(dict(name=scene["name"], lidar_centers=scene["lidar"].tolist(),
            lidar_centers_are_ordered=1, initial_T_cam0_board=scene["T_0b"].tolist(),
            observations=[dict(camera_index=scene["cam"], ids=scene["ids"],
                               pixels=scene["I"].tolist(), board_points=scene["O"].tolist())]))
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(fixture, indent=2, allow_nan=False) + "\n")
    print(f"Exported {len(scenes)} scenes to {output}; scalar Cauchy cost {cost:.9f}")
    if changes:
        print("SciPy leave-one-out: max rotation %.6f deg, translation %.6f mm" % (
            max(c["rotation_change_deg"] for c in changes),
            1000 * max(c["translation_change_m"] for c in changes)))


if __name__ == "__main__":
    main()
