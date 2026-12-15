"""The ground's shape from COLMAP's dense stereo (PatchMatch on the GPU, then fusion): the height map's source.

Why not the splat's own depth: a Gaussian splat looks right from the photos and can still put the surface in the
wrong place where the ground has little texture. On the Aukerman test flight the splat's surface in a mown field
spread 2.8 m within 10 m (and sat 1.3 m too low), where dense stereo spread 0.3 m and agreed with COLMAP's
triangulated points to 0.1 m (the 2026 ISPRS evaluation of 3DGS against photogrammetry found the same). So the
geometry comes from stereo and the splat gives the orthophoto's colours, the 3D model, and the height where stereo
found nothing (leaves that move, water).

Speed (GB10): about 3 s per frame at 800 px with 3 iterations and one (photometric) pass, so at most --dense-frames
(120) evenly spaced frames take part; every one of them still uses its 20 best partners among all the frames.
"""
import os
import time

import numpy as np

from .colmap_io import Model
from .sfm import run


def stereo(sfm_dir, max_frames=120, max_size=800, log=print):
    ws = os.path.join(sfm_dir, "undistorted")
    names = sorted(im["name"] for im in Model.read(os.path.join(sfm_dir, "undistorted_txt")).images.values())
    if len(names) > max_frames:
        names = [names[k] for k in np.unique(np.linspace(0, len(names) - 1, max_frames).round().astype(int))]
    st = os.path.join(ws, "stereo")
    with open(os.path.join(st, "patch-match.cfg"), "w") as fh:
        fh.write("".join(f"{n}\n__auto__, 20\n" for n in names))
    with open(os.path.join(st, "fusion.cfg"), "w") as fh:
        fh.write("".join(f"{n}\n" for n in names))
    for sub in ("depth_maps", "normal_maps", "consistency_graphs"):
        d = os.path.join(st, sub)
        if os.path.isdir(d):
            for f in os.listdir(d):
                os.remove(os.path.join(d, f))
    log(f"  dense stereo on {len(names)} frames at {max_size} px")
    t0 = time.monotonic()
    run(["colmap", "patch_match_stereo", "--workspace_path", ws, "--workspace_format", "COLMAP",
         "--PatchMatchStereo.geom_consistency", "false", "--PatchMatchStereo.max_image_size", str(max_size),
         "--PatchMatchStereo.num_iterations", "3", "--PatchMatchStereo.filter", "true"], log, cwd=sfm_dir)
    ply = os.path.join(sfm_dir, "dense.ply")
    run(["colmap", "stereo_fusion", "--workspace_path", ws, "--workspace_format", "COLMAP",
         "--input_type", "photometric", "--output_path", ply, "--StereoFusion.min_num_pixels", "3",
         "--StereoFusion.max_image_size", str(max_size)], log, cwd=sfm_dir)
    xyz = read_ply_xyz(ply)
    log(f"  {len(xyz):,} points from dense stereo in {time.monotonic() - t0:.0f} s")
    return {"ply": ply, "points": int(len(xyz)), "frames": len(names)}


def read_ply_xyz(path):
    """x, y, z of a binary little-endian PLY (COLMAP's fused.ply)."""
    kinds = {"float": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1", "int": "<i4", "uint": "<u4"}
    with open(path, "rb") as fh:
        props, n = [], 0
        while True:
            line = fh.readline().decode().strip()
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            elif line.startswith("property"):
                _, t, name = line.split()[:3]
                props.append((name, kinds[t]))
            elif line == "end_header":
                break
        v = np.frombuffer(fh.read(), dtype=np.dtype(props), count=n)
    return np.stack([v["x"], v["y"], v["z"]], 1).astype(np.float64)


def surface(xyz, grid, cell=0.4, fill_m=1.0):
    """The points as a height map on `grid`: the median height per cell of `cell` metres, a 3 x 3 median against
    stray points, holes up to fill_m metres filled from around them, then onto the grid's pixels (bilinear).
    NaN where stereo saw nothing."""
    import warnings
    from scipy import ndimage
    cg = grid.resampled(cell)
    r, c = cg.to_cell(xyz[:, 0], xyz[:, 1])
    ok = (r >= 0) & (r < cg.height) & (c >= 0) & (c < cg.width)
    idx, z = r[ok] * cg.width + c[ok], xyz[ok, 2]
    o = np.lexsort((z, idx))
    idx, z = idx[o], z[o]
    starts = np.r_[0, np.flatnonzero(np.diff(idx)) + 1] if len(idx) else np.zeros(0, int)
    counts = np.diff(np.r_[starts, len(idx)])
    dsm = np.full(cg.height * cg.width, np.nan)
    dsm[idx[starts]] = z[starts + counts // 2]
    dsm = dsm.reshape(cg.height, cg.width)
    pad = np.pad(dsm, 1, constant_values=np.nan)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        med = np.nanmedian(np.lib.stride_tricks.sliding_window_view(pad, (3, 3)), axis=(-2, -1))
    dsm = np.where(np.isfinite(dsm), med, np.nan)
    hole = ~np.isfinite(dsm)
    d, (ir, ic) = ndimage.distance_transform_edt(hole, return_indices=True)
    filled = dsm[ir, ic]
    known = d * cell <= fill_m
    # onto the grid, centre to centre
    rr = (np.arange(grid.height) + 0.5) * grid.res / cell - 0.5
    cc = (np.arange(grid.width) + 0.5) * grid.res / cell - 0.5
    R, C = np.meshgrid(rr, cc, indexing="ij")
    h = ndimage.map_coordinates(filled, [R, C], order=1, mode="nearest").astype(np.float32)
    k = ndimage.map_coordinates(known.astype(np.float32), [R, C], order=0, mode="nearest") > 0.5
    h[~k] = np.nan
    return h
