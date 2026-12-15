"""The splat seen straight down: an orthophoto and a height map on one north-up grid (res metres per pixel).

gsplat renders through an orthographic camera (camera_model="ortho": pixel = x / res, no perspective) looking down
from above everything, in tiles. The colour of each Gaussian is taken for a view from straight above. The height is
the camera's height minus the expected depth ("ED"), where the splat is opaque (alpha > 0.5); elsewhere no data.

Floaters (Gaussians in the air that only fix one photo) would read as bumps from above, so only Gaussians between
the lowest and the highest of COLMAP's 3D points (with a margin, and below the drone) are rendered. COLMAP's points
are triangulated from several photos: they lie on real surfaces.
"""
import json
import os

import cv2
import numpy as np
import torch

from .colmap_io import Model
from .georaster import Grid, colorize, hillshade, preview, write_geotiff, write_world_file
from .splat import load, render as gs_render

TILE = 2048
MAX_SIDE = 20000


def render(ckpt, model_dir, out_dir, enu, res=0.05, dense_ply=None, log=print):
    from gsplat import spherical_harmonics
    dev = torch.device("cuda")
    params, deg = load(ckpt, dev)
    m = Model.read(model_dir)
    pts = m.points["xyz"]
    _, cams = m.centers()
    lo, hi = np.percentile(pts, 1, axis=0), np.percentile(pts, 99, axis=0)
    x0, y0, x1, y1 = lo[0] - 5, lo[1] - 5, hi[0] + 5, hi[1] + 5
    if max(x1 - x0, y1 - y0) / res > MAX_SIDE:
        new = max(x1 - x0, y1 - y0) / MAX_SIDE
        log(f"  {res} m per pixel would make more than {MAX_SIDE} pixels a side: {new:.3f} m instead")
        res = new
    W, H = int(np.ceil((x1 - x0) / res)), int(np.ceil((y1 - y0) / res))
    grid = Grid(x0, y1, res, W, H, {"lat": enu.lat0, "lon": enu.lon0})
    z_lo = np.percentile(pts[:, 2], 0.5) - 5.0
    z_hi = min(np.percentile(pts[:, 2], 99.5) + 5.0, np.median(cams[:, 2]) - 2.0)  # below the drone
    z_top = z_hi + 10.0
    with torch.no_grad():
        means = params["means"]
        opa = torch.sigmoid(params["opacities"])
        keep = (means[:, 2] > z_lo) & (means[:, 2] < z_hi) & (opa > 0.02)
        keep &= (means[:, 0] > x0 - 20) & (means[:, 0] < x1 + 20) & (means[:, 1] > y0 - 20) & (means[:, 1] < y1 + 20)
        sh = torch.cat([params["sh0"], params["shN"]], 1)[keep]
        down = torch.tensor([0.0, 0.0, -1.0], device=dev).expand(int(keep.sum()), 3)
        colors = (spherical_harmonics(deg, down, sh) + 0.5).clamp_min(0)
    log(f"  {W} x {H} pixels at {res:.3f} m ({(x1 - x0):.0f} x {(y1 - y0):.0f} m), {int(keep.sum()):,} of "
        f"{len(means):,} Gaussians between {z_lo:.1f} and {z_hi:.1f} m")

    R = torch.tensor([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]], device=dev)  # x east, y south, looking down
    K = torch.tensor([[1 / res, 0, 0], [0, 1 / res, 0], [0, 0, 1]], dtype=torch.float32, device=dev)

    def tiles(cols, mask, mode):
        """The whole grid through the orthographic camera, tile by tile -> (H x W x D colours, H x W alpha)."""
        D = cols.shape[1] + (1 if mode == "RGB+ED" else 0)
        img = np.zeros((H, W, D), np.float32)
        alp = np.zeros((H, W), np.float32)
        for ty in range(0, H, TILE):
            for tx in range(0, W, TILE):
                w, h = min(TILE, W - tx), min(TILE, H - ty)
                C = torch.tensor([x0 + tx * res, y1 - ty * res, z_top], dtype=torch.float32, device=dev)
                V = torch.eye(4, device=dev)
                V[:3, :3] = R
                V[:3, 3] = -R @ C
                with torch.no_grad():
                    out, a, _ = gs_render(params, V[None], K[None], w, h, camera_model="ortho", mode=mode,
                                          colors=cols, mask=mask)
                img[ty:ty + h, tx:tx + w] = out[0].cpu().numpy()
                alp[ty:ty + h, tx:tx + w] = a[0, ..., 0].cpu().numpy()
        return img, alp

    out, alpha = tiles(colors, keep, "RGB+ED")
    rgb = (np.clip(out[..., :3] / np.maximum(alpha, 1e-6)[..., None], 0, 1) * 255).astype(np.uint8)
    del out
    height = median_surface(tiles, params, keep, alpha, z_lo, z_hi, dev, log)
    splat_height = height
    from_stereo = 0.0
    if dense_ply and os.path.exists(dense_ply):
        # The heights from dense stereo where it found the surface; the splat's where it did not (moving leaves,
        # water): see dense.py for why.
        from .dense import read_ply_xyz, surface
        mvs = surface(read_ply_xyz(dense_ply), grid)
        use = np.isfinite(mvs) & (alpha >= 0.5)
        height = np.where(use, mvs, splat_height).astype(np.float32)
        from_stereo = float(use.sum() / max(1, (alpha >= 0.5).sum()))
        both = use & np.isfinite(splat_height)
        log(f"  heights from dense stereo on {from_stereo * 100:.0f} % of the seen ground, the splat's elsewhere "
            f"(the splat differs from stereo by {np.median(np.abs(splat_height[both] - mvs[both])):.2f} m, median)")

    # Ground seen by fewer than 3 photos is the splat's guess (the blurry blobs at the edges): no data there.
    views = view_count(m, grid, height, dev)
    seen = (alpha >= 0.5) & (views >= 3)
    height[~seen] = np.nan
    rgba = np.dstack([rgb, (seen * 255).astype(np.uint8)])

    # Files: the GIS ones (GeoTIFF, PNG + world file) and the previews for the report.
    cv2.imwrite(os.path.join(out_dir, "ortho.png"), cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
    write_world_file(os.path.join(out_dir, "ortho.png"), grid)
    write_geotiff(os.path.join(out_dir, "ortho.tif"), rgba, grid)
    write_geotiff(os.path.join(out_dir, "height.tif"), height, grid, nodata="nan")
    np.save(os.path.join(out_dir, "work", "height.npy"), height)
    grid.save(os.path.join(out_dir, "grid.json"))
    zs = height[seen]
    zl, zh = (np.percentile(zs, 1), np.percentile(zs, 99)) if zs.size else (0, 1)
    shade = hillshade(height, res)[..., None]
    hp = (colorize(height, zl, zh) * (0.45 + 0.55 * shade)).astype(np.uint8)
    cv2.imwrite(os.path.join(out_dir, "height_preview.jpg"), preview(hp)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])
    shown = np.where(seen[..., None], rgb, (rgb * 0.15).astype(np.uint8))  # unseen: dark (no data)
    cv2.imwrite(os.path.join(out_dir, "ortho_preview.jpg"), preview(shown)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90])

    # How well the heights agree with COLMAP's points (triangulated, so independent of the splat).
    r, c = grid.to_cell(pts[:, 0], pts[:, 1])
    inside = (r >= 0) & (r < H) & (c >= 0) & (c < W)
    dz = height[r[inside], c[inside]] - pts[inside, 2]
    dz = dz[np.isfinite(dz)]
    de = splat_height[r[inside], c[inside]] - pts[inside, 2]
    de = de[np.isfinite(de)]
    check = {"points": int(dz.size), "median_abs_m": float(np.median(np.abs(dz))) if dz.size else None,
             "p90_abs_m": float(np.percentile(np.abs(dz), 90)) if dz.size else None,
             "median_signed_m": float(np.median(dz)) if dz.size else None,
             "splat_median_signed_m": float(np.median(de)) if de.size else None}
    cover = float(seen.mean())
    if check["points"]:
        log(f"  orthophoto + height map: {cover * 100:.0f} % of the rectangle seen; heights {zl:.1f} to {zh:.1f} m; "
            f"against COLMAP's {check['points']:,} points: median {check['median_abs_m']:.2f} m, "
            f"90 % within {check['p90_abs_m']:.2f} m (signed {check['median_signed_m']:+.2f} m; the splat alone "
            f"{check['splat_median_signed_m']:+.2f} m)")
    else:
        log(f"  orthophoto + height map: {cover * 100:.0f} % of the rectangle seen; no COLMAP points to check against")
    stats = {"grid": grid.as_dict(), "coverage": cover, "height_range_m": [float(zl), float(zh)],
             "heights_from_stereo": from_stereo,
             "height_check": check, "z_band": [float(z_lo), float(z_hi)]}
    with open(os.path.join(out_dir, "work", "ortho.json"), "w") as fh:
        json.dump(stats, fh, indent=1)
    return stats


def median_surface(tiles, params, keep, alpha, z_lo, z_hi, dev, log):
    """The height where, looking down, the splat's opacity reaches one half: its first solid surface.

    The expected depth ("ED") averages every half-transparent Gaussian along the ray, so through a canopy, a bush
    or a fuzzy edge it lands too deep (on the test flight: 0.7-1.5 m below COLMAP's points, enough to make a bush
    look like low ground). Here the alpha of only the Gaussians ABOVE a level is rendered for levels from the top of
    the band down; a pixel's surface is where that alpha first passes 0.5, between two levels by interpolation."""
    import time
    t0 = time.monotonic()
    step = max(0.25, (z_hi - z_lo) / 100)
    zc = params["means"][:, 2]
    blank = torch.zeros((int(keep.sum()), 1), device=dev)
    target = alpha >= 0.5
    height = np.full(alpha.shape, np.nan, np.float32)
    prev = np.zeros(alpha.shape, np.float32)
    levels = np.arange(z_hi, z_lo - step, -step)
    for n, z in enumerate(levels):
        sub = keep & (zc > float(z))
        _, a = tiles(blank[(zc[keep] > float(z))], sub, "RGB")
        cross = target & np.isnan(height) & (a >= 0.5)
        f = (0.5 - prev[cross]) / np.maximum(a[cross] - prev[cross], 1e-6)
        height[cross] = z + step - np.clip(f, 0, 1) * step
        prev = a
        if not (target & np.isnan(height)).any():
            break
    left = target & np.isnan(height)
    height[left] = z_lo  # opaque only below the band: rare
    log(f"  surface heights: {n + 1} levels of {step:.2f} m in {time.monotonic() - t0:.0f} s")
    return height


def view_count(m, grid, height, dev, step_m=1.0):
    """How many photos saw each pixel's ground from above (within 60 degrees of straight down): its point (at the
    map's height there) projected into every camera, counted where it lands inside the picture and in front. On a
    1 m lattice, then spread to the pixels."""
    from .colmap_io import qvec_to_rot
    s = max(1, int(round(step_m / grid.res)))
    hs = height[::s, ::s]
    rows, cols = np.mgrid[0:hs.shape[0], 0:hs.shape[1]]
    x, y = grid.cell_centre(rows * s, cols * s)
    z = np.where(np.isfinite(hs), hs, np.nanmedian(height) if np.isfinite(height).any() else 0.0)
    P = torch.tensor(np.stack([x, y, z], -1).reshape(-1, 3), dtype=torch.float32, device=dev)
    count = torch.zeros(len(P), dtype=torch.int32, device=dev)
    for im in m.images.values():
        cam = m.cameras[im["camera_id"]]
        fx, fy, cx, cy = cam["params"][:4]
        R = torch.tensor(qvec_to_rot(im["q"]), dtype=torch.float32, device=dev)
        t = torch.tensor(im["t"], dtype=torch.float32, device=dev)
        Xc = P @ R.T + t
        u = fx * Xc[:, 0] / Xc[:, 2] + cx
        v = fy * Xc[:, 1] / Xc[:, 2] + cy
        # Only a look within 60 degrees of straight down counts: ground seen near the horizon (a tilted camera's far
        # half) is smeared in the splat and not reliable in stereo.
        ray = P - (-R.T @ t)
        steep = (-ray[:, 2] / ray.norm(dim=1)) >= 0.5
        count += ((Xc[:, 2] > 0.1) & (u >= 0) & (u < cam["width"]) & (v >= 0) & (v < cam["height"]) & steep).int()
    c = count.reshape(hs.shape).cpu().numpy()
    return np.repeat(np.repeat(c, s, axis=0), s, axis=1)[:grid.height, :grid.width]  # each sample covers s x s pixels
