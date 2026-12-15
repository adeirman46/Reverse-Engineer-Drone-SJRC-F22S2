"""SAM 3.1 on the drone's own frames, voted onto the map: what the ground is, with the UGV's segmenter and risk scale.

Why the frames and not the orthophoto: SAM was trained on photographs, and the splat's rendering is not one. On the
test flight SAM found road, grass, trees, a pond and a building in a real frame and nothing but "tree" in the
rendered orthophoto. So SAM looks at the real frames, and every map cell takes the vote of all the frames that saw
it: the cell's ground point (its height from the height map) projected into each frame through the camera COLMAP
solved, weighted towards straight-down views and away from the picture's edges. One frame's mistake is outvoted.

The code is the UGV's (~/UGV, mounted at /ugv): ugv_semantics.sam3_segmenter.Sam3Segmenter (with its fix for the
GB10's wrong bf16 patch-embedding convolution) and ugv_semantics.risk_image.compose_risk. So the same label means
the same risk here as in the UGV's own camera: 0 = ideal road ... 1 = never. A cell two labels claim gets the
riskier one (max, never an average); a cell no label claims gets 0.5, "unknown, not free".
"""
import json
import os
import time

import cv2
import numpy as np
import torch

from .colmap_io import Model, qvec_to_rot
from .georaster import Grid, preview, write_geotiff, write_world_file

# Seen from above (the UGV's camera labels, "tree trunk", "fallen log", are not what a drone sees). The UGV's risk
# scale (ugv_semantics/terrain_schema.py RISK_SCALE); risk <= 0.2 is a surface the route prefers.
AERIAL_LABELS = [
    ("paved road", 0.0), ("parking lot", 0.05), ("dirt road", 0.05), ("path", 0.1), ("grass", 0.3),
    ("bush", 0.7), ("tree", 1.0), ("water", 0.9), ("building", 1.0), ("car", 1.0),
]
PALETTE = [(150, 150, 150), (110, 110, 130), (196, 152, 96), (235, 215, 150), (120, 200, 80), (60, 140, 60),
           (20, 90, 30), (40, 110, 230), (200, 60, 60), (240, 120, 40), (180, 80, 200), (80, 200, 200),
           (230, 230, 60), (250, 150, 180), (110, 80, 50)]


def parse_labels(items):
    """["dirt road=0.05", "tree=1"] -> [(label, risk)]; risk 0.5 when not given."""
    out = []
    for it in items:
        name, _, risk = it.partition("=")
        out.append((name.strip(), float(risk) if risk else 0.5))
    return out


def _block_height(height, grid, sg):
    """The height map on the (coarser) segmentation grid: the mean of the cells that have one."""
    ok = np.isfinite(height)
    hs = cv2.resize(np.where(ok, height, 0).astype(np.float32), (sg.width, sg.height), interpolation=cv2.INTER_AREA)
    vs = cv2.resize(ok.astype(np.float32), (sg.width, sg.height), interpolation=cv2.INTER_AREA)
    return np.where(vs > 0.3, hs / np.maximum(vs, 1e-6), np.nan)


def segment_frames(out_dir, model_dir, image_dir, labels=None, seg_res=0.1, max_frames=300, width=640,
                   confidence=0.4, log=print):
    try:
        from ugv_semantics.risk_image import compose_risk
        from ugv_semantics.sam3_segmenter import Sam3Segmenter
        from ugv_semantics.terrain_schema import Region
    except ImportError as e:
        log(f"  no SAM 3.1: the UGV's ugv_semantics is not mounted ({e}). Set UGV_DIR for map.sh. Geometry only.")
        return {"skipped": True, "why": str(e)}
    dev = torch.device("cuda")
    grid = Grid.load(os.path.join(out_dir, "grid.json"))
    height = np.load(os.path.join(out_dir, "work", "height.npy"))
    pairs = parse_labels(labels) if labels else AERIAL_LABELS
    regions = [Region(name, risk, risk <= 0.2) for name, risk in pairs]
    names = [r.label for r in regions]
    L = len(names)

    cells = grid.width * grid.height * (grid.res / seg_res) ** 2
    if cells > 25e6:  # a very large map: coarser cells keep the votes in memory
        seg_res = seg_res * float(np.sqrt(cells / 25e6))
    seg_res = max(seg_res, grid.res)
    sg = grid.resampled(seg_res)
    hz = _block_height(height, grid, sg)
    valid = np.isfinite(hz)
    rows, cols = np.nonzero(valid)
    x, y = sg.cell_centre(rows, cols)
    P = torch.tensor(np.stack([x, y, hz[rows, cols]], 1), dtype=torch.float32, device=dev)
    votes = torch.zeros(L, len(P), device=dev)
    wsum = torch.zeros(len(P), device=dev)

    m = Model.read(model_dir)
    ids = sorted(m.images, key=lambda i: m.images[i]["name"])
    if len(ids) > max_frames:
        ids = [ids[k] for k in np.unique(np.linspace(0, len(ids) - 1, max_frames).round().astype(int))]
    seg = Sam3Segmenter(confidence=confidence, log=lambda s: log("  " + s))
    ex_dir = os.path.join(out_dir, "work", "seg_examples")
    os.makedirs(ex_dir, exist_ok=True)
    examples = set(ids[k] for k in (0, len(ids) // 2, len(ids) - 1))
    colors = np.array([(0, 0, 0)] + [PALETTE[k % len(PALETTE)] for k in range(L)], np.uint8)
    t0 = time.monotonic()
    for n, iid in enumerate(ids):
        im = m.images[iid]
        cam = m.cameras[im["camera_id"]]
        bgr = cv2.imread(os.path.join(image_dir, im["name"]))
        s = min(1.0, width / bgr.shape[1])
        if s < 1:
            bgr = cv2.resize(bgr, (round(bgr.shape[1] * s), round(bgr.shape[0] * s)), interpolation=cv2.INTER_AREA)
        h, w = bgr.shape[:2]
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        res = seg.segment(rgb, names)
        masks = torch.stack([torch.from_numpy(res.masks.get(nm, np.zeros((h, w), bool))) for nm in names]).to(dev)
        fx, fy, cx, cy = (np.asarray(cam["params"][:4]) * s).tolist()
        R = torch.tensor(qvec_to_rot(im["q"]), dtype=torch.float32, device=dev)
        t = torch.tensor(im["t"], dtype=torch.float32, device=dev)
        Xc = P @ R.T + t
        z = Xc[:, 2]
        u = fx * Xc[:, 0] / z.clamp_min(1e-3) + cx
        v = fy * Xc[:, 1] / z.clamp_min(1e-3) + cy
        ok = (z > 0.5) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        idx = torch.nonzero(ok)[:, 0]
        if len(idx):
            # Straight-down views count most (cos^2 of the ray's angle to the vertical); the picture's edges less.
            C = -R.T @ t
            ray = P[idx] - C
            cosv = (-ray[:, 2] / ray.norm(dim=1)).clamp(0, 1)
            edge = torch.minimum(torch.minimum(u[idx], w - u[idx]), torch.minimum(v[idx], h - v[idx]))
            wt = cosv ** 2 * (edge / (0.1 * w)).clamp(max=1.0)
            vi, ui = v[idx].long().clamp(0, h - 1), u[idx].long().clamp(0, w - 1)
            votes[:, idx] += wt * masks[:, vi, ui].float()
            wsum[idx] += wt
        if iid in examples:
            _, _, owner = compose_risk((h, w), {nm: res.masks.get(nm, np.zeros((h, w), bool)) for nm in names},
                                       regions, prior=0.5)
            over = np.where(owner[..., None] >= 0, 0.5 * rgb + 0.5 * colors[owner + 1], rgb).astype(np.uint8)
            cv2.imwrite(os.path.join(ex_dir, f"{os.path.splitext(im['name'])[0]}.jpg"), over[:, :, ::-1],
                        [cv2.IMWRITE_JPEG_QUALITY, 88])
        if n % 50 == 0 or n == len(ids) - 1:
            el = time.monotonic() - t0
            log(f"  SAM {seg.version}: frame {n + 1}/{len(ids)}, {el / (n + 1):.2f} s each")
    secs = time.monotonic() - t0

    frac = (votes / wsum.clamp_min(1e-6)).cpu().numpy()
    seen = (wsum > 0.3).cpu().numpy()
    masks = {}
    for k, nm in enumerate(names):
        mk = np.zeros((sg.height, sg.width), bool)
        mk[rows, cols] = seen & (frac[k] > 0.5)
        masks[nm] = mk
    risk, preferred, owner = compose_risk((sg.height, sg.width), masks, regions, prior=0.5)
    nodata = np.ones((sg.height, sg.width), bool)
    nodata[rows[seen], cols[seen]] = False
    risk = risk.astype(np.float32)
    risk[nodata] = np.nan
    owner[nodata] = -1

    # Files.
    sg.save(os.path.join(out_dir, "work", "seg_grid.json"))
    np.save(os.path.join(out_dir, "work", "risk.npy"), risk)
    np.save(os.path.join(out_dir, "work", "owner.npy"), owner)
    write_geotiff(os.path.join(out_dir, "risk.tif"), risk, sg, nodata="nan")
    cls = (owner + 1).astype(np.uint8)  # 0 = no label, k + 1 = label k
    write_geotiff(os.path.join(out_dir, "classes.tif"), cls, sg)
    cimg = colors[cls]
    cv2.imwrite(os.path.join(out_dir, "classes.png"), cimg[:, :, ::-1])
    write_world_file(os.path.join(out_dir, "classes.png"), sg)
    rgba = cv2.imread(os.path.join(out_dir, "ortho.png"), cv2.IMREAD_UNCHANGED)
    base = cv2.resize(cv2.cvtColor(rgba, cv2.COLOR_BGRA2RGB), (sg.width, sg.height), interpolation=cv2.INTER_AREA)
    a = cv2.resize(rgba[..., 3], (sg.width, sg.height), interpolation=cv2.INTER_AREA)[..., None] / 255.0
    base = (base * (0.15 + 0.85 * a)).astype(np.uint8)  # what the drone did not see stays dark
    blend = np.where(cls[..., None] > 0, 0.45 * base + 0.55 * cimg, 0.6 * base).astype(np.uint8)
    cv2.imwrite(os.path.join(out_dir, "classes_preview.jpg"), preview(blend)[:, :, ::-1],
                [cv2.IMWRITE_JPEG_QUALITY, 90])
    nseen = max(1, int((~nodata).sum()))
    legend = [{"label": r.label, "risk": r.risk, "preferred": r.preferred, "color": [int(c) for c in colors[k + 1]],
               "share": float((owner == k).sum() / nseen)} for k, r in enumerate(regions)]
    unl = float(((owner < 0) & ~nodata).sum() / nseen)
    with open(os.path.join(out_dir, "classes.json"), "w") as fh:
        json.dump({"labels": legend, "unlabelled_share": unl, "res": seg_res, "frames": len(ids)}, fh, indent=1)
    found = ", ".join(f"{d['label']} {d['share'] * 100:.0f}%" for d in legend if d["share"] >= 0.005)
    log(f"  {len(ids)} frames voted onto {nseen:,} cells of {seg_res:.2f} m: {found}; unlabelled {unl * 100:.0f}%")
    return {"labels": legend, "unlabelled_share": unl, "frames": len(ids), "seconds": round(secs, 1),
            "sam": seg.version, "res": seg_res}
