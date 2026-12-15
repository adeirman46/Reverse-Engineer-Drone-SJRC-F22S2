"""The UGV's cost map: how much each cell of ground costs to drive over, 0 (ideal road) to 1 (never), on a grid of
--plan-res metres (0.2 m: the UGV is 1.59 m wide).

  ground     the bare ground under trees and cars: a grey opening of the height map (its lowest values over
             12 m, then its highest), smoothed. A drone sees the treetops, not the ground below them.
  objects    height above that ground. More than --max-step (0.5 m: above the splat's own height noise, though
             the UGV climbs only 0.2 m) is an obstacle, except where SAM says it is vegetation the UGV can push
             through (grass, bush: their risk then, at least 0.6) and lower than 2 m. Splatblox's point: a
             purely geometric map stops at tall grass, which a tracked vehicle drives through.
  slope      of the ground, from the smoothed ground surface: up to --max-slope (25 degrees) costs up to 0.8,
             beyond is an obstacle.
  roughness  height variation within a metre, after the slope: up to 0.6 at 0.3 m.
  classes    SAM's risk (segment stage; 0.5 where no label, "unknown, not free").
  cost = max of those; ground the drone never saw costs --unknown-cost (0.9); obstacles grow by --robot-radius
  (lethal) and fade over 2 m more, as Nav2's inflation layer does.

Files: costmap.png + costmap.yaml (Nav2 map_server, mode scale: white free, black lethal, transparent unknown;
origin in metres east / north of the datum), costmap.tif (float, GeoTIFF), layers/*.tif, costmap_preview.jpg.
"""
import json
import os
import warnings

import cv2
import numpy as np
from scipy import ndimage

from .georaster import Grid, preview, write_geotiff, write_world_file

SOFT = ("grass", "bush", "shrub", "lawn", "crop", "field", "vegetation", "reed", "weed", "hay", "meadow")
GROUND = ("road", "path", "trail", "track", "parking", "lot", "grass", "lawn", "field", "dirt", "gravel", "sand",
          "soil", "meadow", "pavement", "street")   # what lies on the ground itself


def _blocks(a, k, fn):
    """Reduce an H x W array by k x k blocks with fn (NaN-aware), padding with NaN."""
    H, W = a.shape
    h, w = -(-H // k), -(-W // k)
    p = np.full((h * k, w * k), np.nan, np.float32)
    p[:H, :W] = a
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN blocks: NaN is the answer
        return fn(p.reshape(h, k, w, k), axis=(1, 3))


def _sample(src, src_res, dst):
    """src on a grid of src_res metres with the same north-west corner as dst: the cell under each dst centre."""
    r = np.minimum(((np.arange(dst.height) + 0.5) * dst.res / src_res).astype(int), src.shape[0] - 1)
    c = np.minimum(((np.arange(dst.width) + 0.5) * dst.res / src_res).astype(int), src.shape[1] - 1)
    return src[np.ix_(r, c)]


def _fill(a):
    """NaN cells take their nearest value (for the filters; they stay unknown in the cost)."""
    bad = ~np.isfinite(a)
    if not bad.any():
        return a
    if bad.all():
        return np.zeros_like(a)
    idx = ndimage.distance_transform_edt(bad, return_distances=False, return_indices=True)
    return a[tuple(idx)]


def build(out_dir, enu, plan_res=0.2, max_slope=25.0, max_step=0.5, robot_radius=1.2, unknown_cost=0.9,
          log=print):
    grid = Grid.load(os.path.join(out_dir, "grid.json"))
    height = np.load(os.path.join(out_dir, "work", "height.npy"))
    k = max(1, int(round(plan_res / grid.res)))
    pg = Grid(grid.x_min, grid.y_max, grid.res * k, -(-grid.width // k), -(-grid.height // k), grid.datum)
    res = pg.res
    # The surface per cell: the median of its 5 cm heights (the splat's heights in grass jitter, with pits and
    # spikes of a metre here and there; a maximum would turn that into obstacles everywhere).
    dsm = _blocks(height, k, np.nanmedian)
    seen = np.isfinite(dsm)
    filled = _fill(dsm)

    # SAM's classes on this grid: the riskiest within each cell (a thin obstacle is not averaged away).
    sem = np.full((pg.height, pg.width), 0.5, np.float32)
    soft = np.zeros((pg.height, pg.width), bool)
    ground_px = None
    seg_path = os.path.join(out_dir, "work", "risk.npy")
    if os.path.exists(seg_path):
        sg = Grid.load(os.path.join(out_dir, "work", "seg_grid.json"))
        risk = np.nan_to_num(np.load(seg_path), nan=0.5)
        owner = np.load(os.path.join(out_dir, "work", "owner.npy"))
        labels = json.load(open(os.path.join(out_dir, "classes.json")))["labels"]
        size = max(1, int(np.ceil(res / sg.res)))
        sem = _sample(ndimage.maximum_filter(risk, size=size), sg.res, pg).astype(np.float32)
        soft_ids = [i for i, d in enumerate(labels) if any(w in d["label"].lower() for w in SOFT) and d["risk"] < 1]
        soft = np.isin(_sample(owner, sg.res, pg), soft_ids)
        ground_ids = [i for i, d in enumerate(labels) if any(w in d["label"].lower() for w in GROUND)]
        ground_px = np.isin(_sample(owner, sg.res, grid), ground_ids)
    else:
        log("  no classes (segment stage skipped): every seen cell starts at 0.5, unknown not free")


    # The bare ground, on 1 m cells: the median height of what SAM calls ground (road, path, grass, parking; all
    # seen cells without classes), a 3 x 3 median against the splat's pits and spikes, then a grey opening over
    # 12 m (a tree or a roof SAM called "grass" still goes), filled under trees and roofs, smoothed.
    m1 = max(1, int(round(1.0 / grid.res)))
    hg = height
    if ground_px is not None:
        hg = np.where(ground_px, height, np.nan)
    coarse = _blocks(hg, m1, np.nanmedian)
    if np.isfinite(coarse).sum() < 0.05 * coarse.size:  # too little ground: every seen cell
        coarse = _blocks(height, m1, np.nanmedian)
    pad = np.pad(coarse, 1, mode="edge")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        coarse = np.nanmedian(np.lib.stride_tricks.sliding_window_view(pad, (3, 3)), axis=(-2, -1))
    n = 13
    ground1 = ndimage.gaussian_filter(ndimage.grey_opening(_fill(coarse), size=(n, n)), sigma=2.0)
    r1 = (np.arange(pg.height) + 0.5) * res / (m1 * grid.res) - 0.5   # back onto the cost grid, centre to centre
    c1 = (np.arange(pg.width) + 0.5) * res / (m1 * grid.res) - 0.5
    rr, cc = np.meshgrid(r1, c1, indexing="ij")
    ground = ndimage.map_coordinates(ground1, [rr, cc], order=1, mode="nearest").astype(np.float32)
    objects = np.where(seen, filled - ground, np.nan)
    gy, gx = np.gradient(ground, res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    # Roughness: how much the surface varies within a metre around its own smooth shape (bumps, ruts, rubble).
    detail = filled - ndimage.gaussian_filter(filled, sigma=0.5 / res)
    win = max(3, int(round(1.0 / res)) | 1)
    rough = np.sqrt(np.maximum(ndimage.uniform_filter(detail ** 2, win) - ndimage.uniform_filter(detail, win) ** 2, 0))

    # The map's own noise, measured on what SAM calls ground (roads, paths, grass: flat within a metre in reality,
    # whatever a car on a road or in a parking lot does to a percentile): a bump or a step must stand out from it.
    noise_rough, noise_step = 0.1, 0.0
    flat = None if ground_px is None else np.isin(_sample(owner, sg.res, pg), ground_ids)
    if flat is not None and (flat & seen).sum() > 200:
        # median + 3 robust standard deviations (MAD): a few pixels SAM mislabelled (a roof called "road") do not
        # raise it, as they would a percentile
        def spread(v):
            v = v[np.isfinite(v)]
            med = np.median(v)
            return float(med + 3 * 1.4826 * np.median(np.abs(v - med)))
        noise_rough = spread(rough[flat & seen])
        noise_step = spread(np.abs(objects[flat & seen]))
    step_limit = max(max_step, min(noise_step, 1.0))
    if noise_step > 1.0:
        log(f"  WARNING: the map's heights are noisy ({noise_step:.1f} m on flat ground): obstacles lower than "
            f"{step_limit:.1f} m may be missed; fly lower and slower, the camera down")
    log(f"  the map's own noise (on what SAM calls ground): roughness {noise_rough:.2f} m, heights within "
        f"{noise_step:.2f} m; obstacles from {step_limit:.2f} m above the ground")

    slope_cost = np.clip(slope / max_slope, 0, 1) ** 2 * 0.8
    rough_cost = np.clip((rough - noise_rough) / 0.3, 0, 1) * 0.6  # beyond the map's own noise
    cost = np.maximum.reduce([sem, slope_cost, rough_cost]).astype(np.float32)
    obj = np.nan_to_num(objects, nan=0)
    obstacle = obj > step_limit
    pushable = obstacle & soft & (obj < 2.0)
    cost[pushable] = np.maximum(cost[pushable], 0.6)
    lethal = ((obstacle & ~pushable) | (slope > max_slope) | (sem >= 1.0)) & seen
    cost[~seen] = unknown_cost

    # Inflation: lethal within the UGV's radius, then a cost that fades over 2 m (as Nav2's inflation layer).
    d = ndimage.distance_transform_edt(~lethal) * res
    infl = np.where(d <= robot_radius, 1.0, 0.95 * np.exp(-2.0 * np.maximum(d - robot_radius, 0)))
    infl[d > robot_radius + 2.0] = 0
    cost = np.maximum(cost, infl.astype(np.float32))
    cost[lethal] = 1.0
    cost_out = cost.copy()
    cost_out[~seen & (d > robot_radius)] = np.nan  # unknown stays unknown in the files (planning uses unknown_cost)

    # Files.
    os.makedirs(os.path.join(out_dir, "layers"), exist_ok=True)
    np.save(os.path.join(out_dir, "work", "costmap.npy"), cost)
    pg.save(os.path.join(out_dir, "work", "plan_grid.json"))
    write_geotiff(os.path.join(out_dir, "costmap.tif"), cost_out, pg, nodata="nan")
    for name, arr in (("ground", np.where(seen, ground, np.nan)), ("objects", objects), ("slope", slope),
                      ("roughness", np.where(seen, rough, np.nan))):
        write_geotiff(os.path.join(out_dir, "layers", f"{name}.tif"), arr.astype(np.float32), pg, nodata="nan")
    gray = np.round(255 * (1 - np.nan_to_num(cost_out, nan=0))).astype(np.uint8)
    alpha = np.where(np.isfinite(cost_out), 255, 0).astype(np.uint8)
    cv2.imwrite(os.path.join(out_dir, "costmap.png"), np.dstack([gray, gray, gray, alpha]))
    write_world_file(os.path.join(out_dir, "costmap.png"), pg)
    with open(os.path.join(out_dir, "costmap.yaml"), "w") as fh:
        fh.write(
            "# Nav2 map_server (nav2_map_server), mode scale: white = free, black = lethal, transparent = unknown.\n"
            f"# The frame: metres east (x) and north (y) of the datum lat {enu.lat0:.8f}, lon {enu.lon0:.8f}\n"
            "# (equirectangular, as the UGV's ugv_mission/geo.py Enu). If the UGV's map frame is rotated or shifted\n"
            "# from that (navsat_transform), publish a static transform from it to this frame.\n"
            f"image: costmap.png\nmode: scale\nresolution: {res}\norigin: [{pg.x_min}, {pg.y_min}, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.95\nfree_thresh: 0.05\n")
    ortho = cv2.imread(os.path.join(out_dir, "ortho.png"), cv2.IMREAD_UNCHANGED)
    base = cv2.resize(cv2.cvtColor(ortho, cv2.COLOR_BGRA2RGB), (pg.width, pg.height), interpolation=cv2.INTER_AREA)
    a = cv2.resize(ortho[..., 3], (pg.width, pg.height), interpolation=cv2.INTER_AREA)[..., None] / 255.0
    base = (base * (0.15 + 0.85 * a)).astype(np.float32)  # what the drone did not see stays dark
    over = np.where(np.isfinite(cost_out)[..., None], 0.35 * base + 0.65 * cost_colors(cost_out),
                    0.5 * base).astype(np.uint8)
    cv2.imwrite(os.path.join(out_dir, "costmap_preview.jpg"), preview(over)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])

    nseen = max(1, int(seen.sum()))
    by_class = []
    if os.path.exists(seg_path):
        own = _sample(owner, sg.res, pg)
        for i, d in enumerate(labels):
            sel = (own == i) & seen
            if sel.sum() < 50:
                continue
            by_class.append({"label": d["label"], "cells": int(sel.sum()),
                             "objects_median_m": float(np.nanmedian(objects[sel])),
                             "roughness_median_m": float(np.median(rough[sel])),
                             "slope_median_deg": float(np.median(slope[sel])),
                             "lethal_share": float(lethal[sel].mean()), "cost_median": float(np.median(cost[sel]))})
            b = by_class[-1]
            log(f"    {d['label']:12s} objects {b['objects_median_m']:+5.2f} m  rough {b['roughness_median_m']:.2f} m  "
                f"slope {b['slope_median_deg']:4.1f} deg  obstacle {b['lethal_share'] * 100:3.0f}%  "
                f"cost {b['cost_median']:.2f}")
    stats = {"by_class": by_class, "noise_roughness_m": noise_rough, "noise_step_m": noise_step,
             "step_limit_m": step_limit, "res": res, "width": pg.width, "height": pg.height, "seen_share": float(seen.mean()),
             "lethal_share": float(lethal.sum() / nseen), "pushable_vegetation_share": float(pushable.sum() / nseen),
             "cheap_share": float(((cost <= 0.2) & seen).sum() / nseen),
             "objects_over_step_share": float((obstacle & seen).sum() / nseen),
             "slope_p95_deg": float(np.percentile(slope[seen], 95)) if seen.any() else None}
    log(f"  {pg.width} x {pg.height} cells of {res:.2f} m: {stats['cheap_share'] * 100:.0f}% cheap (<= 0.2), "
        f"{stats['lethal_share'] * 100:.0f}% obstacles before inflation, {stats['pushable_vegetation_share'] * 100:.1f}% "
        f"vegetation the UGV can push through; 95% of slopes under {stats['slope_p95_deg']:.0f} degrees")
    return stats


def cost_colors(cost):
    """0 green -> 0.5 yellow -> 1 red; lethal (1) black; unknown (NaN) gray."""
    c = np.clip(np.nan_to_num(cost, nan=0), 0, 1)
    rgb = np.stack([np.clip(2 * c, 0, 1), np.clip(2 * (1 - c), 0, 1), np.zeros_like(c)], -1) * 255
    rgb[c >= 1.0] = 0
    rgb[~np.isfinite(cost)] = 128
    return rgb.astype(np.uint8)
