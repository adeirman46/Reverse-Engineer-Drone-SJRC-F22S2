"""Tests of the mapping pipeline's own logic (no GPU, no flight; about 20 s).

    ./map.sh --test                      (in the drone-map:dgx image)
    python3 tests/test_dronemap.py       (anywhere with numpy, scipy, opencv)
"""
import csv
import json
import math
import os
import sys
import tempfile

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from dronemap.align import georegister, rotvec_to_matrix  # noqa: E402
from dronemap.colmap_io import Model, qvec_to_rot, rot_to_qvec  # noqa: E402
from dronemap.flightpkg import FlightPackage, _change_points  # noqa: E402
from dronemap.geo import Enu, haversine_m  # noqa: E402
from dronemap.georaster import Grid  # noqa: E402


def test_enu():
    """Metres east / north of a datum, as the UGV's ugv_mission/geo.py: round trip, and distances right."""
    e = Enu(-6.9350276, 107.6503744)
    x, y = e.to_xy(-6.9360276, 107.6523744)
    lat, lon = e.to_ll(x, y)
    assert abs(lat + 6.9360276) < 1e-10 and abs(lon - 107.6523744) < 1e-10
    assert abs(math.hypot(x, y) - haversine_m(-6.9350276, 107.6503744, -6.9360276, 107.6523744)) < 0.05
    assert x > 0 and y < 0  # east and south of the datum


def test_change_points():
    """A GPS that repeats its fix between updates: steady flight interpolates as a line, a hover as a hover."""
    t = np.arange(0, 3, 0.1)
    v = np.floor(t * 5) / 5            # 5 Hz updates sampled at 10 Hz (each value twice)
    v[20:] = v[19]                     # then a hover from t = 2.0
    tc, (vc,) = _change_points(t, v)
    mid = np.interp(1.05, tc, vc)
    assert abs(mid - 1.05) < 0.11, mid
    assert np.interp(2.5, tc, vc) == v[19]  # the hover stays put, no drift to the next change


def _flight_folder(tmp, n=300, latency=0.15):
    """A small flight log on disk: frames at 30 fps with jittery arrival, telemetry going north at 5 m/s."""
    rng = np.random.default_rng(1)
    cam = np.arange(n) / 30.0
    arrival = cam + latency + rng.exponential(0.03, n)
    with open(os.path.join(tmp, "frames.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["index", "t", "offset", "size", "key", "drone_us"])
        for i in range(n):
            w.writerow([i, f"{arrival[i]:.4f}", i * 10, 10, int(i % 30 == 0), (4294000000 + i * 33333) % (1 << 32)])
    lat0, lon0 = -6.935, 107.65
    with open(os.path.join(tmp, "telemetry.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "msg", "lat", "lon", "alt", "hasFix", "yaw", "roll", "pitch", "gimbalPos", "armed"])
        for k in range(0, 120):
            t = k * 0.1
            lat = lat0 + (5 * t) / 6371008.8 * 180 / math.pi
            w.writerow([f"{t:.4f}", "9D", f"{lat:.7f}", f"{lon0:.7f}", "30.0", 1, "", "", "", "", ""])
            w.writerow([f"{t:.4f}", "8B", "", "", "", "", "359.0" if k % 2 else "1.0", "0", "0", "", 2])
    open(os.path.join(tmp, "video.h265"), "wb").write(b"\0" * (n * 10))
    json.dump({"home": {"lat": lat0, "lon": lon0}}, open(os.path.join(tmp, "meta.json"), "w"))
    return cam


def test_flight_package_and_clock():
    """Telemetry interpolated at any moment; the camera's clock (wrapping at 2^32 us) takes the arrival jitter out."""
    tmp = tempfile.mkdtemp()
    cam = _flight_folder(tmp)
    pkg = FlightPackage(tmp, tmp)
    assert pkg.has_gps and pkg.codec == "h265"
    s = pkg.state_at(np.array([2.0]))
    x, y = Enu(-6.935, 107.65).to_xy(s["lat"], s["lon"])
    assert abs(y[0] - 10.0) < 0.05 and abs(x[0]) < 0.01, (x, y)
    assert abs(((s["yaw"][0] + 180) % 360) - 180) < 1.01  # 359 / 1 degrees: around north, not through south
    t_est, how = pkg.frame_capture_times(latency=0.15)
    assert how.startswith("camera clock"), how
    err = t_est - cam
    assert abs(np.median(err)) < 0.02 and err.std() < 0.005, (np.median(err), err.std())


def test_georegister():
    """Back and forth at 40 m, GPS noise 2 m, barometer 0.2 m: the model lands within a metre, the ground level."""
    rng = np.random.default_rng(0)
    P = []
    for lane in range(5):
        xs = np.linspace(0, 120, 25) if lane % 2 == 0 else np.linspace(120, 0, 25)
        P += [[x, lane * 20.0, 40.0 + rng.normal(0, 0.5)] for x in xs]
    P = np.array(P)
    ground = np.c_[rng.uniform(-10, 130, 3000), rng.uniform(-10, 90, 3000), rng.normal(0, 0.2, 3000)]
    Rt = rotvec_to_matrix(np.array([0.3, -0.5, 1.2]))
    s_true, t_true = 0.037, np.array([3.0, -1.0, 2.0])
    to_model = lambda X: (Rt.T @ ((X - t_true) / s_true).T).T  # noqa: E731
    C, pts = to_model(P), to_model(ground)
    gps = P + np.c_[rng.normal(0, 2, len(P)), rng.normal(0, 2, len(P)), rng.normal(0, 0.2, len(P))]
    gps[::17, :2] += 25  # a few bad fixes
    s, R, t, st = georegister(C, gps, pts, log=lambda m: None)
    err = np.linalg.norm((s * (R @ C.T)).T + t - P, axis=1)
    assert np.median(err) < 0.8 and abs(s / s_true - 1) < 0.02, (np.median(err), s)
    g = (s * (R @ pts.T)).T + t
    assert np.abs(g[:, 2]).mean() < 0.6 and st["ground_tilt_deg"] < 1.0, st

    # A straight line: positions cannot fix the roll about it; the ground does.
    line = np.c_[np.linspace(0, 200, 60), np.zeros(60), np.full(60, 40.0)]
    gps = line + np.c_[rng.normal(0, 2, 60), rng.normal(0, 2, 60), rng.normal(0, 0.2, 60)]
    s, R, t, st = georegister(to_model(line), gps, to_model(ground * [1.6, 1, 1]), log=lambda m: None)
    assert st["straight_flight"] and st["ground_tilt_deg"] < 2.0, st


def test_model_transform():
    """Moving a COLMAP model by a similarity keeps every point where every camera saw it."""
    m = Model()
    m.cameras[1] = {"model": "PINHOLE", "width": 100, "height": 80, "params": np.array([50.0, 50.0, 50.0, 40.0])}
    R0 = rotvec_to_matrix(np.array([0.1, 0.2, 0.3]))
    m.images[1] = {"q": rot_to_qvec(R0), "t": np.array([0.5, -0.2, 3.0]), "camera_id": 1, "name": "a.jpg",
                   "points2d": ""}
    X = np.array([[0.2, 0.1, 1.0], [-0.3, 0.4, 0.5]])
    m.points = {"id": np.array([1, 2]), "xyz": X.copy(), "rgb": np.zeros((2, 3), np.uint8),
                "error": np.zeros(2), "track": ["", ""]}

    def project(model):
        im = model.images[1]
        Xc = (qvec_to_rot(im["q"]) @ model.points["xyz"].T).T + im["t"]
        return Xc[:, :2] / Xc[:, 2:]
    before = project(m)
    m.transform(2.5, rotvec_to_matrix(np.array([-0.4, 0.9, 0.2])), np.array([10.0, -3.0, 7.0]))
    assert np.allclose(project(m), before, atol=1e-9)
    tmp = tempfile.mkdtemp()
    m.write(tmp)
    m2 = Model.read(tmp)
    assert np.allclose(m2.points["xyz"], m.points["xyz"]) and np.allclose(m2.center(1), m.center(1))


def test_costmap_and_route():
    """A flat field with a wall across it (one gap) and a road around: the route takes the road through the gap."""
    from dronemap import costmap, plan
    out = tempfile.mkdtemp()
    os.makedirs(os.path.join(out, "work"))
    datum = {"lat": -6.935, "lon": 107.65}
    res, W, H = 0.05, 1200, 800                      # 60 x 40 m
    g = Grid(0.0, 40.0, res, W, H, datum)
    g.save(os.path.join(out, "grid.json"))
    h = np.zeros((H, W), np.float32)
    h[:, 590:610] = 2.0                              # a wall 2 m high at x = 30 m...
    h[600:700, 590:610] = 0.0                        # ...with a 5 m gap at y = 5-10 m
    h[:20, :] = np.nan                               # a strip never seen
    np.save(os.path.join(out, "work", "height.npy"), h)
    sg = g.resampled(0.1)
    sg.save(os.path.join(out, "work", "seg_grid.json"))
    risk = np.full((sg.height, sg.width), 0.3, np.float32)   # grass
    owner = np.full((sg.height, sg.width), 1, np.int16)
    road = slice(310, 340)                                   # a road at y = 6-9 m, through the gap
    risk[road, :], owner[road, :] = 0.05, 0
    np.save(os.path.join(out, "work", "risk.npy"), risk)
    np.save(os.path.join(out, "work", "owner.npy"), owner)
    json.dump({"labels": [{"label": "dirt road", "risk": 0.05}, {"label": "grass", "risk": 0.3}]},
              open(os.path.join(out, "classes.json"), "w"))
    rgba = np.full((H, W, 4), 255, np.uint8)
    cv2.imwrite(os.path.join(out, "ortho.png"), rgba)
    cv2.imwrite(os.path.join(out, "ortho_preview.jpg"), rgba[:, :, :3])
    e = Enu(datum["lat"], datum["lon"])
    st = costmap.build(out, e, plan_res=0.2, log=lambda m: None)
    assert 0.01 < st["lethal_share"] < 0.05, st
    start, goal = e.to_ll(5.0, 30.0), e.to_ll(55.0, 30.0)
    p = plan.plan_route(out, e, start=f"{start[0]},{start[1]}", goal=f"{goal[0]},{goal[1]}", log=lambda m: None)
    rows = list(csv.DictReader(open(os.path.join(out, "route.csv"))))
    xs, ys = np.array([float(r["east_m"]) for r in rows]), np.array([float(r["north_m"]) for r in rows])
    at_wall = np.abs(xs - 30) < 2
    assert at_wall.any() and np.all((ys[at_wall] > 5) & (ys[at_wall] < 10)), list(zip(xs[at_wall], ys[at_wall]))
    assert p["length_m"] > 70 and p["max_cost"] < 1.0, p
    for f in ("costmap.png", "costmap.yaml", "costmap.tif", "route.geojson", "route_preview.jpg", "layers/slope.tif"):
        assert os.path.exists(os.path.join(out, f)), f
    y = open(os.path.join(out, "costmap.yaml")).read()
    assert "mode: scale" in y and "origin: [0.0, " in y


def _down_camera(x, y, alt, R_flip=np.diag([1.0, -1.0, -1.0])):
    """A camera at (x, y, alt) looking straight down (image x east, image y south): world -> camera."""
    C = np.array([x, y, alt])
    return rot_to_qvec(R_flip), -R_flip @ C


def test_viewer_export():
    """The browser's splat (3d/splat.splat): 32 bytes each in antimatter15's layout, positions from the origin, the
    most visible first; the faint, the oversized, the needles, the ones few frames saw and the sky ones are left out."""
    from dronemap import viewer as V
    # a 4-camera model 50 m above a flat field (the map's frame: east, north, up)
    m = Model()
    m.cameras[1] = {"model": "PINHOLE", "width": 400, "height": 300, "params": np.array([300.0, 300.0, 200.0, 150.0])}
    for i, (x, y) in enumerate([(0, 0), (10, 0), (0, 10), (10, 10)], start=1):
        q, t = _down_camera(x, y, 50.0)
        m.images[i] = {"q": q, "t": t, "camera_id": 1, "name": f"f{i:03d}.jpg", "points2d": ""}
    m.points = {"id": np.array([1]), "xyz": np.zeros((1, 3)), "rgb": np.zeros((1, 3), np.uint8),
                "error": np.zeros(1), "track": [""]}
    tmp = tempfile.mkdtemp()
    m.write(tmp)
    cams, looks = V.camera_path(tmp)
    assert np.allclose(cams[0], [0, 0, 50]) and np.allclose(looks[0], [0, 0, -1])
    # Gaussians: 0 good ground, 1 faint, 2 huge, 3 needle, 4 far away (no frame sees it), 5 in the sky, 6 good tree
    xyz = np.array([[5, 5, 0], [5, 4, 0], [4, 5, 0], [6, 5, 0], [400, 400, 0], [5, 5, 45], [6, 6, 8]], float)
    n = len(xyz)
    logit = lambda v: np.log(v / (1 - v))  # noqa: E731
    p = {"means": xyz, "opacities": logit(np.array([0.9, 0.01, 0.9, 0.9, 0.9, 0.9, 0.6])),
         "scales": np.log(np.array([[0.2, 0.2, 0.05], [0.2, 0.2, 0.2], [6, 6, 1], [3, 0.1, 0.1], [0.2] * 3,
                                     [0.2] * 3, [0.5, 0.5, 0.5]])),
         "quats": np.array([[1.0, 0, 0, 0]] * n), "sh0": np.zeros((n, 1, 3))}
    p["quats"][6] = [0.0, 0, 0, 2.0]  # unnormalised: 180 degrees about z
    p["sh0"][0, 0] = [(1.0 - 0.5) / V.C0, 0, (0.25 - 0.5) / V.C0]  # red 255, green 128, blue 64
    views, limit = V.view_counts(xyz, tmp)
    assert list(views[:4]) == [4, 4, 4, 4] and views[4] == 0 and 50 < limit < 200, (views, limit)
    ground = {"x_min": -10.0, "y_max": 20.0, "res": 1.0, "w": 30, "h": 30,
              "z_dm_int16_b64": __import__("base64").b64encode(np.zeros((30, 30), "<i2").tobytes()).decode()}
    lo, hi = np.array([-50.0, -50, -10]), np.array([60.0, 60, 60])
    keep = V.keep_mask(p, lo, hi, ground, views=views)
    assert list(np.nonzero(keep)[0]) == [0, 6], keep
    path = os.path.join(tmp, "s.splat")
    order = V.export_splat(p, path, np.array([1.0, 2.0, 0.0]), keep)
    raw = np.fromfile(path, V.SPLAT_DTYPE)
    assert os.path.getsize(path) == 32 * 2 and V.SPLAT_DTYPE.itemsize == 32
    assert list(order) == [6, 0]  # the bigger one first (opacity x volume)
    assert np.allclose(raw["pos"][1], [4, 3, 0]) and np.allclose(raw["scale"][1], [0.2, 0.2, 0.05], rtol=1e-5)
    assert list(raw["rgba"][1][:3]) == [255, 128, 64] and abs(int(raw["rgba"][1][3]) - 229.5) < 1, raw["rgba"][1]
    assert list(raw["rot"][0]) == [128, 128, 128, 255] and list(raw["rot"][1]) == [255, 128, 128, 128]
    # the preview's camera looks at the scene's middle, with up pointing up in the picture
    V_ = V.look_at(np.array([0.0, -100, 60]), np.array([0.0, 0, 0]), np.array([0.0, 0, 1]))
    c = V_ @ np.array([0, 0, 0, 1.0])
    assert abs(c[0]) < 1e-9 and abs(c[1]) < 1e-9 and c[2] > 0
    above = V_ @ np.array([0, 0, 10, 1.0])
    assert above[1] / above[2] < 0  # higher in the world = higher in the picture (image y points down)


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            print("ok  ", name)
    print("all passed")
