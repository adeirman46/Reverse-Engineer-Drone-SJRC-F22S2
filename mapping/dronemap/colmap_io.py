"""COLMAP's text model (cameras.txt, images.txt, points3D.txt): read, move, write. No pycolmap (no arm64 wheels);
`colmap model_converter` turns COLMAP's binary models into this text form.

Poses are COLMAP's: world -> camera, x = R X + t, R from the quaternion (qw, qx, qy, qz).
"""
import os

import numpy as np


def qvec_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
        [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
        [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y]])


def rot_to_qvec(R):
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0)
        q = [0.25 / s, (m[2, 1] - m[1, 2]) * s, (m[0, 2] - m[2, 0]) * s, (m[1, 0] - m[0, 1]) * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


class Model:
    def __init__(self):
        self.cameras = {}   # id -> {"model", "width", "height", "params" (np)}
        self.images = {}    # id -> {"q", "t", "camera_id", "name", "points2d" (raw line)}
        self.points = None  # {"id", "xyz", "rgb", "error", "track" (raw strings)}

    # ---------- read / write ----------
    @staticmethod
    def read(folder):
        m = Model()
        for line in _lines(os.path.join(folder, "cameras.txt")):
            p = line.split()
            m.cameras[int(p[0])] = {"model": p[1], "width": int(p[2]), "height": int(p[3]),
                                    "params": np.array([float(v) for v in p[4:]])}
        lines = _lines(os.path.join(folder, "images.txt"), keep_empty=True)
        for k in range(0, len(lines) - 1, 2):
            p = lines[k].split()
            if not p:
                continue
            m.images[int(p[0])] = {"q": np.array([float(v) for v in p[1:5]]), "t": np.array([float(v) for v in p[5:8]]),
                                   "camera_id": int(p[8]), "name": " ".join(p[9:]), "points2d": lines[k + 1]}
        ids, xyz, rgb, err, tracks = [], [], [], [], []
        for line in _lines(os.path.join(folder, "points3D.txt")):
            p = line.split(maxsplit=8)
            ids.append(int(p[0]))
            xyz.append([float(v) for v in p[1:4]])
            rgb.append([int(v) for v in p[4:7]])
            err.append(float(p[7]))
            tracks.append(p[8] if len(p) > 8 else "")
        m.points = {"id": np.array(ids, dtype=np.int64), "xyz": np.array(xyz, dtype=np.float64).reshape(-1, 3),
                    "rgb": np.array(rgb, dtype=np.uint8).reshape(-1, 3), "error": np.array(err),
                    "track": tracks}
        return m

    def write(self, folder):
        os.makedirs(folder, exist_ok=True)
        with open(os.path.join(folder, "cameras.txt"), "w") as fh:
            fh.write("# Camera list with one line of data per camera:\n")
            for cid, c in sorted(self.cameras.items()):
                fh.write(f"{cid} {c['model']} {c['width']} {c['height']} " +
                         " ".join(repr(float(v)) for v in c["params"]) + "\n")
        with open(os.path.join(folder, "images.txt"), "w") as fh:
            fh.write("# Image list with two lines of data per image:\n")
            for iid, im in sorted(self.images.items()):
                q, t = im["q"], im["t"]
                fh.write(f"{iid} {q[0]!r} {q[1]!r} {q[2]!r} {q[3]!r} {t[0]!r} {t[1]!r} {t[2]!r} "
                         f"{im['camera_id']} {im['name']}\n{im['points2d']}\n")
        with open(os.path.join(folder, "points3D.txt"), "w") as fh:
            fh.write("# 3D point list with one line of data per point:\n")
            P = self.points
            for i in range(len(P["id"])):
                x, y, z = P["xyz"][i]
                r, g, b = P["rgb"][i]
                fh.write(f"{P['id'][i]} {x!r} {y!r} {z!r} {r} {g} {b} {P['error'][i]!r} {P['track'][i]}\n")

    # ---------- geometry ----------
    def rotation(self, iid):
        return qvec_to_rot(self.images[iid]["q"])

    def center(self, iid):
        im = self.images[iid]
        return -qvec_to_rot(im["q"]).T @ im["t"]

    def centers(self):
        ids = sorted(self.images)
        return ids, np.array([self.center(i) for i in ids]).reshape(-1, 3)

    def transform(self, s, R, t):
        """World X -> s R X + t for every camera and point (a similarity: scale, rotation, translation)."""
        for im in self.images.values():
            Rc = qvec_to_rot(im["q"])
            Rn = Rc @ R.T
            im["t"] = s * im["t"] - Rn @ t
            im["q"] = rot_to_qvec(Rn)
        self.points["xyz"] = (s * (R @ self.points["xyz"].T)).T + t


def _lines(path, keep_empty=False):
    out = []
    with open(path) as fh:
        for line in fh:
            if line.startswith("#"):
                continue
            line = line.rstrip("\n")
            if line.strip() or keep_empty:
                out.append(line)
    return out
