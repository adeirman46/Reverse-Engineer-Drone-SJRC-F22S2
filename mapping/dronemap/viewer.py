"""The map in 3D, in a web browser (./map.sh --view): the Gaussian splat with the drone's path and the UGV's route, and
the UGV itself live over rosbridge (its GPS, FAST-LIO2 odometry and LiDAR points) once it drives in the mapped place.

Writes into the map's folder:
  3d/index.html, viewer.js, viewer.css, vendor/   the viewer (mapping/viewer; three.js and Spark, both MIT)
  3d/splat.splat    the splat for the browser: position, scale, colour and opacity, rotation, 32 bytes each, the
                    biggest and most opaque first (antimatter15's .splat). Positions are metres from scene.json's
                    origin (the browser keeps them at reduced precision). The full splat stays in splat/splat.ply.
  3d/scene.json     the frame (metres east, north and up of the datum), the origin, the ground's height every metre,
                    the drone's path, the route, and the UGV's topics
  3d_preview.jpg    the splat seen from above at an angle (the report shows it)
A page opened from disk (file://) may not read the files next to it, so ./map.sh --view serves the folder over HTTP.
"""
import base64
import json
import os
import shutil
import warnings

import numpy as np

from .colmap_io import Model, qvec_to_rot

C0 = 0.28209479177387814
SPLAT_DTYPE = np.dtype([("pos", "<f4", 3), ("scale", "<f4", 3), ("rgba", "u1", 4), ("rot", "u1", 4)])
APP = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "viewer")
# The UGV's own topics (~/UGV: ugv_fcu, FAST-LIO2, rosbridge in autonomy.launch.py); the viewer lets the operator
# change them.
UGV_TOPICS = {"rosbridge": "ws://UGV:9090", "gps": "/ugv/gnss/fix", "odom": "/Odometry", "cloud": "/cloud_registered"}


def _np(params):
    return {k: v.detach().float().cpu().numpy() for k, v in params.items()}


def scene_box(p, cams, up):
    """Where the scene is: the middle 98 % of the splat's opaque Gaussians, never far above the cameras."""
    op = 1 / (1 + np.exp(-p["opacities"]))
    xyz = p["means"][op > 0.2]
    if len(xyz) < 100:
        xyz = p["means"]
    lo, hi = np.percentile(xyz, 1, axis=0), np.percentile(xyz, 99, axis=0)
    pad = 0.1 * (hi - lo) + 2.0
    lo, hi = lo - pad, hi + pad
    if up is not None and len(cams):
        k = int(np.argmax(np.abs(up)))
        top = (cams @ up).max() + 10.0
        if up[k] > 0:
            hi[k] = min(hi[k], top)
    return lo, hi


def view_counts(xyz, model_dir, depth_factor=2.5):
    """How many of the drone's frames saw each point (inside the picture, in front), not counting views from much
    farther than the frames' typical distance to what they look at (the horizon of a tilted camera)."""
    m = Model.read(model_dir)
    views = []
    for im in m.images.values():
        cam = m.cameras[im["camera_id"]]
        fx, fy, cx, cy = cam["params"][:4]
        views.append((qvec_to_rot(im["q"]), np.asarray(im["t"]), fx, fy, cx, cy, cam["width"], cam["height"]))
    pts = xyz.astype(np.float32)
    depths, seen = [], []
    for R, t, fx, fy, cx, cy, W, H in views:
        pc = pts @ R.T.astype(np.float32) + t.astype(np.float32)
        z = pc[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u, v = fx * pc[:, 0] / z + cx, fy * pc[:, 1] / z + cy
        ok = (z > 0.3) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        if ok.any():
            depths.append(np.median(z[ok]))
        seen.append((ok, z))
    limit = depth_factor * float(np.median(depths)) if depths else np.inf
    count = np.zeros(len(pts), np.int32)
    for ok, z in seen:
        count += ok & (z < limit)
    return count, limit


def keep_mask(p, lo, hi, ground=None, views=None, min_views=3, min_opacity=0.02, max_size=4.0, needle=10.0,
              below=5.0, above=40.0):
    """The Gaussians worth showing: visible (MCMC leaves most of them nearly transparent), inside the scene, seen
    by at least min_views frames from a sensible distance, over ground the drone saw (any angle) and not far above
    or below it (with GPS), and not the huge or needle-thin ones that fill the edges and the sky with streaks."""
    op = 1 / (1 + np.exp(-p["opacities"]))
    m = p["means"]
    sc = np.sort(np.exp(p["scales"]), axis=1)
    keep = (op >= min_opacity) & np.all((m >= lo) & (m <= hi), axis=1)
    if views is not None:
        keep &= views >= min_views
    keep &= sc[:, 2] <= max_size
    keep &= ~((sc[:, 2] > 0.5) & (sc[:, 2] > needle * sc[:, 1]))
    if ground is not None:
        z = np.frombuffer(base64.b64decode(ground["z_dm_int16_b64"]), "<i2").reshape(ground["h"], ground["w"])
        seen = z != -32768
        grown = seen.copy()  # a cell of margin around what was seen
        grown[1:] |= seen[:-1]; grown[:-1] |= seen[1:]; grown[:, 1:] |= seen[:, :-1]; grown[:, :-1] |= seen[:, 1:]
        c = np.floor((m[:, 0] - ground["x_min"]) / ground["res"]).astype(int)
        r = np.floor((ground["y_max"] - m[:, 1]) / ground["res"]).astype(int)
        inside = (c >= 0) & (r >= 0) & (c < ground["w"]) & (r < ground["h"])
        ok = np.ones(len(m), bool)
        if views is None:  # no view count: only over the ground seen from above (the orthophoto's mask)
            ok[:] = False
            ok[inside] = grown[r[inside], c[inside]]
        gz = np.full(len(m), np.nan)
        gz[inside] = np.where(seen[r[inside], c[inside]], z[r[inside], c[inside]] / 10.0, np.nan)
        with np.errstate(invalid="ignore"):
            ok &= ~((m[:, 2] < gz - below) | (m[:, 2] > gz + above))
        keep &= ok
    return keep


def export_splat(p, path, origin, keep, max_splats=2_000_000):
    """The splat as .splat, the most visible first (a browser can stop early). Returns the indices written."""
    op = 1 / (1 + np.exp(-p["opacities"]))
    m = p["means"]
    idx = np.nonzero(keep)[0]
    weight = op[idx] * np.exp(p["scales"][idx].sum(1))  # opacity x volume, as antimatter15 orders them
    order = idx[np.argsort(-weight)][:max_splats]
    n = len(order)
    out = np.zeros(n, SPLAT_DTYPE)
    out["pos"] = m[order] - origin
    out["scale"] = np.exp(p["scales"][order])
    rgb = 0.5 + C0 * p["sh0"][order, 0, :]
    out["rgba"][:, :3] = np.clip(rgb * 255, 0, 255).round()
    out["rgba"][:, 3] = np.clip(op[order] * 255, 0, 255).round()
    q = p["quats"][order]
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    out["rot"] = np.clip(np.round(q * 128 + 128), 0, 255)  # w x y z
    with open(path, "wb") as fh:
        fh.write(out.tobytes())
    return order


def ground_grid(out_dir, cell=1.0, max_side=1024):
    """The height map (ortho stage) in cells of about `cell` metres, as int16 decimetres (-32768 = not seen)."""
    gp, hp = os.path.join(out_dir, "grid.json"), os.path.join(out_dir, "work", "height.npy")
    if not (os.path.exists(gp) and os.path.exists(hp)):
        return None
    g = json.load(open(gp))
    h = np.load(hp, mmap_mode="r")
    s = max(1, int(round(cell / g["res"])), int(np.ceil(max(h.shape) / max_side)))
    rows, cols = h.shape[0] // s, h.shape[1] // s
    blocks = np.asarray(h[:rows * s, :cols * s], dtype=np.float32).reshape(rows, s, cols, s)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN cells
        z = np.nanmedian(blocks, axis=(1, 3))
    q = np.where(np.isfinite(z), np.clip(np.round(z * 10), -32767, 32767), -32768).astype("<i2")
    return {"x_min": g["x_min"], "y_max": g["y_max"], "res": g["res"] * s, "w": cols, "h": rows,
            "z_dm_int16_b64": base64.b64encode(q.tobytes()).decode()}


def _ground_at(ground, x, y):
    if ground is None:
        return np.zeros_like(np.asarray(x, float))
    z = np.frombuffer(base64.b64decode(ground["z_dm_int16_b64"]), "<i2").reshape(ground["h"], ground["w"])
    c = np.clip(((np.asarray(x) - ground["x_min"]) / ground["res"]).astype(int), 0, ground["w"] - 1)
    r = np.clip(((ground["y_max"] - np.asarray(y)) / ground["res"]).astype(int), 0, ground["h"] - 1)
    v = z[r, c].astype(float)
    return np.where(v == -32768, np.nan, v / 10)


def camera_path(model_dir):
    """The drone's camera positions in flight order (COLMAP's model, in the map's frame), and where they look."""
    m = Model.read(model_dir)
    cams, looks = [], []
    for i in sorted(m.images, key=lambda k: m.images[k]["name"]):
        im = m.images[i]
        R = qvec_to_rot(im["q"])
        cams.append(-R.T @ np.asarray(im["t"]))
        looks.append(R.T @ np.array([0.0, 0.0, 1.0]))
    return np.array(cams), np.array(looks)


def look_at(eye, target, up):
    """World -> camera (OpenCV: x right, y down, z forward), 4x4."""
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-6:
        r = np.cross(f, np.array([0.0, 1.0, 0.0]))
    r /= np.linalg.norm(r)
    d = np.cross(f, r)
    R = np.stack([r, d, f])
    V = np.eye(4)
    V[:3, :3] = R
    V[:3, 3] = -R @ eye
    return V


def preview_camera(lo, hi, ground_z, up, azimuth_deg=200.0, elevation_deg=38.0, fov_deg=50.0):
    """A view from above at an angle that holds the whole scene (azimuth: from north, clockwise)."""
    centre = (lo + hi) / 2
    k = int(np.argmax(np.abs(up)))
    centre[k] = ground_z
    span = float(np.max(np.delete(hi - lo, k)))
    dist = 0.62 * span / np.tan(np.radians(fov_deg / 2))
    a, e = np.radians(azimuth_deg), np.radians(elevation_deg)
    if k == 2:  # east, north, up
        offset = np.array([np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), np.sin(e)])
    else:  # no GPS: any two axes across the up axis
        u = up / np.linalg.norm(up)
        e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)
        offset = np.cos(e) * (np.cos(a) * e1 + np.sin(a) * e2) + np.sin(e) * u
    eye = centre + dist * offset
    return look_at(eye, centre, up), fov_deg


def render_preview(ckpt, path, lo, hi, ground_z, up, subset=None, w=1600, h=900, log=print):
    import cv2
    import torch
    from .splat import load, render
    params, deg = load(ckpt)
    if subset is not None:  # what the browser gets
        sel = torch.as_tensor(np.sort(subset), device="cuda")
        params = torch.nn.ParameterDict({k: torch.nn.Parameter(v.detach()[sel]) for k, v in params.items()})
    V, fov = preview_camera(lo, hi, ground_z, up)
    f = 0.5 * w / np.tan(np.radians(fov / 2))
    K = torch.tensor([[[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]]], dtype=torch.float32, device="cuda")
    Vt = torch.tensor(V[None], dtype=torch.float32, device="cuda")
    with torch.no_grad():
        out, _, _ = render(params, Vt, K, w, h, sh_degree=deg)
    img = (out[0].clamp(0, 1).cpu().numpy()[:, :, ::-1] * 255).astype(np.uint8)
    bg = np.array([22, 18, 17], np.uint8)  # the viewer's background, where nothing was seen
    dark = img.max(axis=2) < 3
    img[dark] = bg
    cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
    del params
    torch.cuda.empty_cache()


def build(r, max_splats=2_000_000):
    from .splat import load
    out, st = r.out, r.state
    d3 = os.path.join(out, "3d")
    if os.path.isdir(d3):
        shutil.rmtree(d3)
    shutil.copytree(APP, d3, ignore=shutil.ignore_patterns("*.md", "test*"))
    fr = st.get("frames", {})
    datum = fr.get("datum") or {}
    has_gps = not str(datum.get("source", "")).startswith("none")
    cams, looks = camera_path(st["sfm"]["model"])
    up = np.array([0.0, 0.0, 1.0]) if has_gps else -looks.mean(0) / np.linalg.norm(looks.mean(0))
    params, _ = load(st["splat"]["checkpoint"], device="cpu")
    p = _np(params)
    del params
    lo, hi = scene_box(p, cams, up)
    ground = ground_grid(out) if has_gps else None
    zs = _ground_at(ground, cams[:, 0], cams[:, 1]) if ground else np.array([np.nan])
    k = int(np.argmax(np.abs(up)))
    ground_z = float(np.nanmedian(zs)) if np.isfinite(zs).any() else float(np.percentile(p["means"][:, k], 20))
    origin = np.round((lo + hi) / 2, 1)
    origin[k] = round(ground_z, 1)
    op = 1 / (1 + np.exp(-p["opacities"]))
    cand = np.nonzero(op >= 0.02)[0]
    views = np.zeros(len(op), np.int32)
    views[cand], limit = view_counts(p["means"][cand], st["sfm"]["model"])
    keep = keep_mask(p, lo, hi, ground, views=views)
    if keep.sum() > 1000:  # the view: around what is kept (a tilted camera's map is much smaller than its box)
        km = p["means"][keep]
        klo, khi = np.percentile(km, 0.5, axis=0), np.percentile(km, 99.5, axis=0)
        pad = 0.05 * (khi - klo) + 2.0
        lo, hi = np.maximum(lo, klo - pad), np.minimum(hi, khi + pad)
        origin = np.round((lo + hi) / 2, 1)
        origin[k] = round(ground_z, 1)
    order = export_splat(p, os.path.join(d3, "splat.splat"), origin, keep, max_splats=max_splats)
    n = len(order)
    r.log(f"  3d/splat.splat: {n:,} of {len(p['means']):,} Gaussians ({n * 32 / 1e6:.0f} MB; the rest nearly "
          f"transparent, oversized, or seen by fewer than 3 frames within {limit:.0f} m), "
          f"box {np.round(hi - lo).astype(int).tolist()} m")
    route = []
    rp = os.path.join(out, "route.csv")
    if has_gps and os.path.exists(rp):
        a = np.genfromtxt(rp, delimiter=",", names=True)
        if a.size:
            a = np.atleast_1d(a)
            rz = _ground_at(ground, a["east_m"], a["north_m"])
            rz = np.where(np.isfinite(rz), rz, ground_z)
            route = [[round(float(x), 2), round(float(y), 2), round(float(z), 2)]
                     for x, y, z in zip(a["east_m"], a["north_m"], rz)]
    scene = {
        "format": "dronemap-3d", "version": 1,
        "name": (fr.get("flight") or {}).get("name", os.path.basename(out)),
        "frame": ("metres east (x), north (y) and up (z) of the datum; z = metres above the drone's take-off point"
                  if has_gps else "no GPS in the flight log: COLMAP's frame, not in metres"),
        "datum": {"lat": datum.get("lat"), "lon": datum.get("lon")} if has_gps else None,
        "up": up.round(4).tolist(), "origin": origin.tolist(),
        "box": {"min": np.round(lo, 2).tolist(), "max": np.round(hi, 2).tolist()}, "ground_z": round(ground_z, 2),
        "splat": {"file": "splat.splat", "count": n, "bytes": n * 32},
        "ground": ground,
        "drone_path": np.round(cams, 2).tolist(),
        "route": route,
        "ugv": UGV_TOPICS,
    }
    with open(os.path.join(d3, "scene.json"), "w") as fh:
        json.dump(scene, fh, separators=(",", ":"))
    del p
    try:
        render_preview(st["splat"]["checkpoint"], os.path.join(out, "3d_preview.jpg"), lo, hi, ground_z, up,
                       subset=order, log=r.log)
        r.log("  3d_preview.jpg")
    except Exception as e:  # the viewer works without it
        r.log(f"  no 3D preview picture: {e}")
    r.log(f"  3d/: open it with  ./map.sh --view \"{os.environ.get('DRONEMAP_HOST_OUT', out)}\"")
    return {"splats": n, "origin": origin.tolist(), "has_gps": has_gps}
