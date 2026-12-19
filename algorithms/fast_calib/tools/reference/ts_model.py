"""Triple-Sphere (TS) fisheye camera model -- Python reference implementation.

Used to cross-check the C++ port numerically. Parameter order matches
camera_config.yaml: [fx, fy, cx, cy, xi, lamda, alpha, b, c] (b = c = 0 on Orbvi).

camera_config.yaml conventions (verified on two devices):
  * camN  : 1x9 intrinsics, pixels.
  * TwcN  : 3x4 [R | t] mapping camN coordinates INTO cam0 coordinates (T_cam0_camN),
            translation in MILLIMETRES.
"""
import re
import numpy as np


class TSCamera:
    def __init__(self, k):
        self.fx, self.fy, self.cx, self.cy, self.xi, self.la, self.al = [float(v) for v in k[:7]]
        self.b = float(k[7]) if len(k) > 7 else 0.0
        self.c = float(k[8]) if len(k) > 8 else 0.0
        # Validity threshold of the last (double-sphere-like) stage, as in the
        # Double Sphere paper: w1 = alpha/(1-alpha) if alpha <= 0.5 else (1-alpha)/alpha.
        w1 = self.al / (1 - self.al) if self.al <= 0.5 else (1 - self.al) / self.al
        self._w1 = w1

    def project(self, P):
        """P: (N,3) points in camera frame -> (N,2) pixels."""
        P = np.atleast_2d(np.asarray(P, float))
        X, Y, Z = P[:, 0], P[:, 1], P[:, 2]
        d1 = np.sqrt(X * X + Y * Y + Z * Z)
        z2 = Z + self.xi * d1
        d2 = np.sqrt(X * X + Y * Y + z2 * z2)
        z3 = z2 + self.la * d2
        d3 = np.sqrt(X * X + Y * Y + z3 * z3)
        ks = z3 + self.al / (1 - self.al) * d3
        mx, my = X / ks, Y / ks
        return np.stack([self.fx * mx + self.b * my + self.cx,
                         self.c * mx + self.fy * my + self.cy], 1)

    def unproject(self, uv):
        """(N,2) pixels -> (N,3) unit bearings. Rows outside the model domain are NaN."""
        uv = np.atleast_2d(np.asarray(uv, float))
        x, y = uv[:, 0] - self.cx, uv[:, 1] - self.cy
        det = self.fx * self.fy - self.b * self.c
        mx = (self.fy * x - self.b * y) / det
        my = (-self.c * x + self.fx * y) / det
        k = self.al / (1 - self.al)
        r2 = mx * mx + my * my
        with np.errstate(invalid="ignore"):
            g = (k + np.sqrt(1 + (1 - k * k) * r2)) / (r2 + 1)
            y_ = self.la * (g - k) + np.sqrt(((g - k) ** 2 - 1) * self.la ** 2 + 1)
            mz = y_ * (g - k)
            mu = self.xi * (mz - self.la) + np.sqrt(self.xi ** 2 * ((mz - self.la) ** 2 - 1) + 1)
        B = np.stack([mu * y_ * g * mx, mu * y_ * g * my, mu * (mz - self.la) - self.xi], 1)
        return B / np.linalg.norm(B, axis=1, keepdims=True)


def load_camera_config(path):
    """Return {cam_index: (TSCamera, T_cam0_camN 4x4 in metres)}."""
    txt = open(path).read()

    def mat(name):
        m = re.search(name + r":.*?data:\s*\[(.*?)\]", txt, re.S)
        return None if m is None else np.array([float(v) for v in m.group(1).replace("\n", " ").split(",")])

    rig = {}
    for i in range(8):
        k = mat(f"cam{i}")
        if k is None:
            continue
        T = np.eye(4)
        Twc = mat(f"Twc{i}")
        if Twc is not None:
            Twc = Twc.reshape(3, 4)
            T[:3, :3] = Twc[:, :3]
            T[:3, 3] = Twc[:, 3] / 1000.0  # mm -> m
        rig[i] = (TSCamera(k), T)
    return rig


if __name__ == "__main__":
    # Self-test: project -> unproject round trip over 0..115 deg incidence.
    import sys
    rig = load_camera_config(sys.argv[1])
    for i, (cam, _) in rig.items():
        worst = 0.0
        for th in np.radians(np.arange(0, 116, 5)):
            for ph in np.radians(np.arange(0, 360, 30)):
                p = np.array([[np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)]])
                b = cam.unproject(cam.project(p))
                worst = max(worst, np.degrees(np.arccos(np.clip(float((b @ p.T).item()), -1, 1))))
        print(f"cam{i}: max round-trip error {worst:.2e} deg over 0-115 deg incidence")
