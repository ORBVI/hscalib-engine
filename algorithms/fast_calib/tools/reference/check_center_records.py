"""LiDAR-side reference check on FAST-Calib circle_center_record.txt / *_multi_calib_result.txt.

Reports, per camera:
  * entries vs unique scenes (record files are opened in append mode -> re-runs duplicate scenes)
  * LiDAR hole-centre spacing error vs the nominal 500 x 400 mm layout
  * re-solve of the multi-scene SVD (with FAST-Calib's per-scene correspondence search) on the
    unique scenes, compared with the stored result
and across cameras:
  * camera-to-camera rotation / baseline implied by the 4 independent LiDAR results vs the
    fisheye extrinsics in camera_config.yaml (Twc convention, mm).

Example:
  python3 -I check_center_records.py --camera-config <reference-data>/camera_config.yaml \
      --records <reference-data>/output/final/cam?_circle_center_record.txt \
      --results <reference-data>/output/final/cam?_multi_calib_result.txt
"""
import argparse, itertools, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ts_model import load_camera_config

NOM = np.array(sorted([0.4, 0.4, 0.5, 0.5, np.hypot(0.4, 0.5), np.hypot(0.4, 0.5)]))
pts = lambda s: np.array([[float(v) for v in g.split(",")] for g in re.findall(r"\{(.*?)\}", s)])


def ang(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))


def kabsch(A, B):
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, mb - R @ ma


def best_order(L, C):
    """Legacy chooseBestLidarCenterOrder: min RMSE + 0.02*|t| over 24 permutations."""
    best = None
    for perm in itertools.permutations(range(4)):
        A = L[list(perm)]
        R, t = kabsch(A, C)
        rmse = np.sqrt(np.mean(np.sum((A @ R.T + t - C) ** 2, 1)))
        s = rmse + 0.02 * np.linalg.norm(t)
        if best is None or s < best[0]:
            best = (s, A, rmse)
    return best[1], best[2]


def read_result(path):
    t = open(path).read()
    R = np.array([float(x) for x in re.search(r"Rcl:\s*\[(.*?)\]", t, re.S).group(1).replace("\n", " ").split(",")]).reshape(3, 3)
    P = np.array([float(x) for x in re.search(r"Pcl:\s*\[(.*?)\]", t, re.S).group(1).split(",")])
    return R, P


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera-config", required=True)
    ap.add_argument("--records", nargs="+", required=True, help="files with camN in the name")
    ap.add_argument("--results", nargs="*", default=[], help="camN_multi_calib_result.txt files")
    a = ap.parse_args()
    rig = load_camera_config(a.camera_config)
    cid = lambda f: int(re.search(r"cam(\d)", os.path.basename(f)).group(1))
    results = {cid(f): read_result(f) for f in a.results}
    for f in sorted(a.records, key=cid):
        c = cid(f); txt = open(f).read()
        L = re.findall(r"lidar_centers: (.*)", txt); Q = re.findall(r"qr_centers: (.*)", txt)
        uniq, A, C = [], [], []
        print(f"cam{c}: {len(L)} entries")
        for l, q in zip(L, Q):
            P = pts(l); key = tuple(sorted(map(tuple, np.round(P, 4))))
            d = np.array(sorted(np.linalg.norm(P[i] - P[j]) for i, j in itertools.combinations(range(4), 2)))
            dup = key in uniq
            print(f"   range {np.linalg.norm(P.mean(0)):.2f} m  spacing err (mm) {np.round((d - NOM) * 1000, 1)}"
                  + ("   <-- duplicate scene" if dup else ""))
            if dup:
                continue
            uniq.append(key)
            Ao, r = best_order(P, pts(q)); A.append(Ao); C.append(pts(q))
        R, t = kabsch(np.vstack(A), np.vstack(C))
        res = np.linalg.norm(np.vstack(A) @ R.T + t - np.vstack(C), axis=1)
        line = f"   unique scenes {len(uniq)}; joint residual mean {res.mean()*1000:.1f} / max {res.max()*1000:.1f} mm"
        if c in results:
            Rs, Ps = results[c]
            line += f"; vs stored result {ang(R.T @ Rs):.3f} deg, {np.linalg.norm(t - Ps)*1000:.1f} mm"
        print(line)
    if len(results) >= 2:
        print("cross-camera consistency (LiDAR results vs fisheye extrinsics):")
        cams = sorted(results)
        for i, j in zip(cams, cams[1:] + cams[:1]):
            if i == j or i not in rig or j not in rig:
                continue
            Ri, Pi = results[i]; Rj, Pj = results[j]
            R_lidar = Ri @ Rj.T                                   # cam_j -> cam_i via LiDAR
            Ti, Tj = rig[i][1], rig[j][1]                          # T_cam0_camN
            T_ij = np.linalg.inv(Ti) @ Tj                          # cam_j -> cam_i via fisheye calib
            cj = Ri @ (-Rj.T @ Pj) + Pi
            print(f"   cam{i}<-cam{j}: rotation diff {ang(T_ij[:3, :3].T @ R_lidar):.2f} deg; "
                  f"baseline {np.linalg.norm(cj)*1000:.1f} mm (LiDAR chain) vs {np.linalg.norm(T_ij[:3, 3])*1000:.1f} mm (fisheye)")


if __name__ == "__main__":
    main()
