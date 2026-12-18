"""Camera-side reference check: ArUco board pose on raw fisheye images with the TS model.

For each image (camera index taken from a 'camN' token in the file name) it reports:
  * reprojection RMS / max of all marker corners under one board pose   (4-marker fit)
  * RMS of each marker fitted on its own, averaged                      (corner precision)
  * best uniform scale of the marker LAYOUT (spacing) vs config          (board-geometry check)
  * 1-sigma pose uncertainty from the Gauss-Newton covariance
The C++ port in M1 must reproduce the 4-marker numbers on the same corners.

Example:
  python3 -I board_pose_check.py --camera-config <reference-data>/camera_config.yaml \
      <reference-data>/calib_data/cam*_scene*.jpg --dump-corners corners.json
"""
import argparse, json, os, re, sys
import cv2
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ts_model import load_camera_config

# Board layout as in FAST-Calib qr_detect.hpp: marker slots 0..3 = TL, TR, BR, BL (board frame,
# +y up), ArUco IDs in slot order 1, 2, 4, 3; corners per marker in OpenCV order TL, TR, BR, BL.
SLOT_IDS = [1, 2, 4, 3]


def board_corners(half_w, half_h, marker, layout_scale=1.0):
    B = {}
    for i, bid in enumerate(SLOT_IDS):
        xq = -1 if i % 3 == 0 else 1
        yq = 1 if i < 2 else -1
        B[bid] = np.array([[layout_scale * xq * half_w + (-1 if j % 3 == 0 else 1) * marker / 2,
                            layout_scale * yq * half_h + (1 if j < 2 else -1) * marker / 2, 0.0]
                           for j in range(4)])
    return B


def detect(img):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    if hasattr(cv2.aruco, "ArucoDetector"):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        corners, ids, _ = cv2.aruco.ArucoDetector(d, p).detectMarkers(img)
    else:
        p = cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        corners, ids, _ = cv2.aruco.detectMarkers(img, d, parameters=p)
    return corners, (ids.ravel() if ids is not None else np.array([], int))


def solve_pose(cam, O, I):
    """Recentered PnP on unit bearings, then Cauchy-robust refinement in TS pixel space."""
    b = cam.unproject(I)
    if not np.all(np.isfinite(b)):
        raise ValueError("corner outside TS model domain")
    z = b.mean(0); z /= np.linalg.norm(z)
    x = np.cross([0.0, 1.0, 0.0], z); x /= np.linalg.norm(x)
    Rr = np.stack([x, np.cross(z, x), z])  # rows: recentered axes
    br = b @ Rr.T
    ok, rv, tv = cv2.solvePnP(O, br[:, :2] / br[:, 2:3], np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    R0 = Rr.T @ cv2.Rodrigues(rv)[0]
    t0 = Rr.T @ tv.ravel()

    def res(v):
        return (cam.project(O @ cv2.Rodrigues(v[:3])[0].T + v[3:]) - I).ravel()

    sol = least_squares(res, np.r_[cv2.Rodrigues(R0)[0].ravel(), t0], loss="cauchy", f_scale=1.0)
    e = np.linalg.norm(res(sol.x).reshape(-1, 2), axis=1)
    cov = np.linalg.inv(sol.jac.T @ sol.jac) * (e ** 2).mean()
    return sol.x, e, cov


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="+")
    ap.add_argument("--camera-config", required=True)
    ap.add_argument("--marker-size", type=float, default=0.20)
    ap.add_argument("--half-width", type=float, default=0.55, help="delta_width_qr_center")
    ap.add_argument("--half-height", type=float, default=0.35, help="delta_height_qr_center")
    ap.add_argument("--dump-corners", help="write detected corners + reference poses to JSON")
    a = ap.parse_args()
    rig = load_camera_config(a.camera_config)
    dump = []
    print("image                 cam  mk  dist(m) inc(deg)  4-mk rms/max(px)  1-marker rms(px)  "
          "best layout scale (rms)  pose 1σ rot(deg)/trans(mm)")
    for f in a.images:
        m = re.search(r"cam(\d)", os.path.basename(f))
        if not m:
            print(f, "skip: no camN in name"); continue
        ci = int(m.group(1)); cam = rig[ci][0]
        img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        corners, ids = detect(img)
        B = board_corners(a.half_width, a.half_height, a.marker_size)
        keep = [k for k, i in enumerate(ids) if i in B]
        if len(keep) < 3:
            print(f, f"skip: {len(keep)} board markers"); continue
        O = np.vstack([B[ids[k]] for k in keep])
        I = np.vstack([corners[k].reshape(4, 2) for k in keep]).astype(float)
        x, e, cov = solve_pose(cam, O, I)
        single = []
        for k in range(len(keep)):
            Ok = O[4 * k:4 * k + 4] - [O[4 * k:4 * k + 4, 0].mean(), O[4 * k:4 * k + 4, 1].mean(), 0]
            single.append(np.sqrt((solve_pose(cam, Ok, I[4 * k:4 * k + 4])[1] ** 2).mean()))
        best = (1.0, 1e9)
        for sc in np.linspace(0.97, 1.03, 61):
            Bs = board_corners(a.half_width, a.half_height, a.marker_size, sc)
            r = np.sqrt((solve_pose(cam, np.vstack([Bs[ids[k]] for k in keep]), I)[1] ** 2).mean())
            if r < best[1]:
                best = (sc, r)
        inc = np.degrees(np.arccos(cam.unproject(I).mean(0)[2] / np.linalg.norm(cam.unproject(I).mean(0))))
        print(f"{os.path.basename(f):20s}  {ci}   {len(keep)}   {np.linalg.norm(x[3:]):.3f}   {inc:5.1f}"
              f"     {np.sqrt((e**2).mean()):.2f} / {e.max():.2f}         {np.mean(single):.2f}"
              f"            {best[0]:.3f} ({best[1]:.2f})           "
              f"{np.degrees(np.sqrt(np.diag(cov)[:3])).max():.2f} / {1000*np.sqrt(np.diag(cov)[3:]).max():.1f}")
        dump.append(dict(image=os.path.basename(f), cam=ci, ids=[int(ids[k]) for k in keep],
                         corners_px=I.tolist(), board_pts=O.tolist(),
                         rvec=x[:3].tolist(), t_m=x[3:].tolist(),
                         rms_px=float(np.sqrt((e ** 2).mean()))))
    if a.dump_corners:
        json.dump(dump, open(a.dump_corners, "w"), indent=1)
        print("wrote", a.dump_corners)


if __name__ == "__main__":
    main()
