"""M3 reference: ONE T_cam0_lidar from all cameras/scenes jointly (centre-only prototype).

Unknowns : T_cam0_lidar (6) + one board pose T_cam0_board per scene (6 each).
Residuals: (a) ArUco corners re-projected through the observing camera
               (TS intrinsics + T_camN_cam0 from camera_config.yaml, both FIXED), Cauchy, sigma 1 px
           (b) LiDAR hole/annulus centres  T_cam0_lidar * l_k  vs  T_cam0_board * C_k, sigma 5 mm
           (c) [C++ only, not here] board-plane points, point-to-plane.
Scene pairing: a record entry is matched to the image whose board pose predicts its qr_centers.

Outputs the joint T_cam0_lidar, the per-camera Rcl/Pcl derived from it (FAST-LIVO2 format,
T_camN_lidar), how far each independent result is from it, residuals per camera, and a
leave-one-scene-out spread.

Example:
  python3 -I joint_solve_reference.py --camera-config <reference-data>/camera_config.yaml \
      --images <reference-data>/calib_data/cam*_scene*.jpg \
      --records <reference-data>/output/cam*_scene*/circle_center_record.txt \
      --results <reference-data>/output/final/cam?_multi_calib_result.txt
"""
import argparse, os, re, sys
import cv2
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ts_model import load_camera_config
from board_pose_check import board_corners, detect, solve_pose
from check_center_records import pts, kabsch, best_order, read_result, ang

HOLES = np.array([[-0.25, 0.20, 0], [0.25, 0.20, 0], [0.25, -0.20, 0], [-0.25, -0.20, 0]])  # board frame


def se3(v):
    T = np.eye(4); T[:3, :3] = cv2.Rodrigues(np.asarray(v[:3], float))[0]; T[:3, 3] = v[3:]; return T


def vec(T):
    return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]


def tf(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera-config", required=True)
    ap.add_argument("--images", nargs="+", required=True)
    ap.add_argument("--records", nargs="+", required=True)
    ap.add_argument("--results", nargs="*", default=[])
    ap.add_argument("--marker-size", type=float, default=0.20)
    ap.add_argument("--half-width", type=float, default=0.55)
    ap.add_argument("--half-height", type=float, default=0.35)
    ap.add_argument("--sigma-px", type=float, default=1.0)
    ap.add_argument("--sigma-lidar", type=float, default=0.005)
    a = ap.parse_args()
    rig = load_camera_config(a.camera_config)
    cid = lambda f: int(re.findall(r"cam(\d)", f)[-1])  # camN from file or parent dir name
    B = board_corners(a.half_width, a.half_height, a.marker_size)

    # 1. camera observations + single-image board pose per image
    scenes = []
    for f in sorted(a.images):
        c = cid(f); cam, T0c = rig[c]
        corners, ids = detect(cv2.imread(f, cv2.IMREAD_GRAYSCALE))
        keep = [k for k, i in enumerate(ids) if i in B]
        O = np.vstack([B[ids[k]] for k in keep]); I = np.vstack([corners[k].reshape(4, 2) for k in keep]).astype(float)
        x, e, _ = solve_pose(cam, O, I)
        scenes.append(dict(name=os.path.basename(f), cam=c, O=O, I=I, T_cb=se3(x), lidar=None))

    # 2. pair unique record entries with images via predicted hole centres (camera frame)
    seen = []
    for f in a.records:
        c = cid(f); txt = open(f).read()
        for l, q in zip(re.findall(r"lidar_centers: (.*)", txt), re.findall(r"qr_centers: (.*)", txt)):
            L, Q = pts(l), pts(q)
            key = tuple(sorted(map(tuple, np.round(L, 4))))
            if key in seen:
                continue
            seen.append(key)
            best = None
            for s in scenes:
                if s["cam"] != c:
                    continue
                pred = tf(s["T_cb"], HOLES)
                d = max(np.min(np.linalg.norm(pred[:, None] - Q[None], axis=2), axis=1))
                if best is None or d < best[0]:
                    best = (d, s)
            if best is None or best[0] > 0.03:
                print(f"   unmatched record in {os.path.basename(os.path.dirname(f))} (best {best and best[0]*1000:.0f} mm)")
                continue
            s = best[1]
            Lo, _ = best_order(L, Q)                       # lidar centres ordered like Q
            slot = [int(np.argmin(np.linalg.norm(tf(s["T_cb"], HOLES) - qq, axis=1))) for qq in Q]
            if s["lidar"] is not None:
                print(f"   {s['name']}: second record entry ignored")
                continue
            s["lidar"] = (Lo, np.array(slot)); s["match_mm"] = best[0] * 1000
    scenes = [s for s in scenes if s["lidar"] is not None]
    print(f"{len(scenes)} scenes with image + LiDAR centres: " + ", ".join(f"{s['name']}({s['match_mm']:.1f}mm)" for s in scenes))

    # 3. initial T_cam0_lidar from stacked centres in cam0 frame
    A = np.vstack([s["lidar"][0] for s in scenes])
    C = np.vstack([tf(rig[s["cam"]][1] @ s["T_cb"], HOLES[s["lidar"][1]]) for s in scenes])
    R0, t0 = kabsch(A, C); T0 = np.eye(4); T0[:3, :3] = R0; T0[:3, 3] = t0

    def solve(sel):
        x0 = np.r_[vec(T0)] ; xs = []
        for s in sel:
            xs.append(vec(rig[s["cam"]][1] @ s["T_cb"]))
        x0 = np.r_[x0, np.concatenate(xs)]

        def res(x):
            T_0l = se3(x[:6]); r = []
            for k, s in enumerate(sel):
                T_0b = se3(x[6 + 6 * k: 12 + 6 * k]); cam, T0c = rig[s["cam"]]
                T_cb = np.linalg.inv(T0c) @ T_0b
                r.append(((cam.project(tf(T_cb, s["O"])) - s["I"]) / a.sigma_px).ravel())
                Lo, slot = s["lidar"]
                r.append(((tf(T_0l, Lo) - tf(T_0b, HOLES[slot])) / a.sigma_lidar).ravel())
            return np.concatenate(r)

        sol = least_squares(res, x0, loss="cauchy", f_scale=2.0)
        return sol

    sol = solve(scenes)
    T_0l = se3(sol.x[:6])
    J = sol.jac; cov = np.linalg.pinv(J.T @ J)[:6, :6]
    print("\njoint T_cam0_lidar: rot 1σ (deg) %s, trans 1σ (mm) %s" % (np.round(np.degrees(np.sqrt(np.diag(cov)[:3])), 3), np.round(1000 * np.sqrt(np.diag(cov)[3:]), 2)))

    results = {cid(f): read_result(f) for f in a.results}
    print("per camera (derived T_camN_lidar = inv(T_cam0_camN) * T_cam0_lidar):")
    for c in sorted({s["cam"] for s in scenes}):
        T_cl = np.linalg.inv(rig[c][1]) @ T_0l
        line = f"  cam{c}: Rcl row0 {np.round(T_cl[0,:3],5)}  Pcl {np.round(T_cl[:3,3],4)}"
        if c in results:
            Rs, Ps = results[c]
            line += f"   | vs independent: {ang(Rs.T @ T_cl[:3,:3]):.2f} deg, {np.linalg.norm(Ps - T_cl[:3,3])*1000:.1f} mm"
        print(line)
    # residuals per scene
    print("residuals per scene (joint):")
    for k, s in enumerate(scenes):
        T_0b = se3(sol.x[6 + 6 * k: 12 + 6 * k]); cam, T0c = rig[s["cam"]]
        px = np.linalg.norm(cam.project(tf(np.linalg.inv(T0c) @ T_0b, s["O"])) - s["I"], axis=1)
        Lo, slot = s["lidar"]; lm = np.linalg.norm(tf(T_0l, Lo) - tf(T_0b, HOLES[slot]), axis=1) * 1000
        print(f"  {s['name']:16s} corners rms {np.sqrt((px**2).mean()):.2f} px | lidar centres mean {lm.mean():.1f} max {lm.max():.1f} mm")
    # leave-one-scene-out
    spread = []
    for k in range(len(scenes)):
        T = se3(solve(scenes[:k] + scenes[k + 1:]).x[:6])
        spread.append((ang(T[:3, :3].T @ T_0l[:3, :3]), np.linalg.norm(T[:3, 3] - T_0l[:3, 3]) * 1000))
    sp = np.array(spread)
    print(f"leave-one-scene-out: rotation change max {sp[:,0].max():.3f} deg, translation change max {sp[:,1].max():.1f} mm")


if __name__ == "__main__":
    main()
