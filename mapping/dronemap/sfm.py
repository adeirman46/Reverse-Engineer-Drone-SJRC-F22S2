"""Where every image was taken from, and the scene's sparse 3D points: COLMAP 4 (built with CUDA in drone-map:dgx).

  1. SIFT features on the GPU, one shared camera (OPENCV model: focal, centre, two radial and two tangential terms),
     its focal length started from --hfov.
  2. Pairs to match: neighbours in time (the video's order) and neighbours on the ground (GPS: the passes of a
     back-and-forth survey overlap side by side, minutes apart). `colmap matches_importer` matches only those.
  3. GLOMAP, COLMAP's global mapper (`colmap global_mapper`, after `view_graph_calibrator` corrects the focal
     length): fast. Its cameras are then checked against the GPS; when they disagree (median over 3 m, or under 80 %
     inliers: the scale drifted along a corridor over a uniform field, or the scene broke into pieces), COLMAP's
     incremental mapper runs held to the GPS (`colmap pose_prior_mapper`: the GPS as position priors in the
     database, 3 m sideways, 1 m in height, robust loss). The model that agrees with the GPS and places the most
     images wins. --mapper global | prior | incremental forces one. Without GPS: global, then incremental.
  4. The model onto the GPS (align.georegister), then `colmap image_undistorter`: straight-line (PINHOLE) images and
     cameras for the splat.
"""
import math
import os
import shutil
import subprocess
import time

import numpy as np

from .align import georegister
from .colmap_io import Model


def run(cmd, log, cwd=None):
    """A colmap command; its output goes to <work>/colmap.log, and a failure shows its last lines."""
    t0 = time.monotonic()
    logfile = os.path.join(cwd or ".", "colmap.log")
    with open(logfile, "a") as fh:
        fh.write("\n$ " + " ".join(cmd) + "\n")
        fh.flush()
        r = subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, cwd=cwd)
    if r.returncode != 0:
        tail = open(logfile).read().splitlines()[-25:]
        raise RuntimeError(f"{' '.join(cmd[:2])} failed ({r.returncode}):\n  " + "\n  ".join(tail))
    log(f"  {cmd[1]}: {time.monotonic() - t0:.0f} s")


def pairs(rows, seq=8, radius_factor=1.5, min_radius=15.0, max_spatial=20, exhaustive_below=150):
    """Image pairs worth matching: the next `seq` images in time, and the images within radius_factor x the
    drone's height (its view on the ground) of each other, at most max_spatial per image."""
    names = [r["name"] for r in rows]
    n = len(names)
    if n <= exhaustive_below and not np.isfinite([r["lat"] for r in rows]).all():
        return [(names[i], names[j]) for i in range(n) for j in range(i + 1, n)], "exhaustive"
    out = set()
    for i in range(n):
        for j in range(i + 1, min(n, i + 1 + seq)):
            out.add((i, j))
    how = f"sequential ({seq})"
    xy = np.array([[r["x"], r["y"]] for r in rows])
    if np.isfinite(xy).all() and np.ptp(xy, axis=0).max() > 1.0:
        from scipy.spatial import cKDTree
        tree = cKDTree(xy)
        alt = np.array([max(r["alt"], 5.0) for r in rows])
        for i in range(n):
            r = max(min_radius, radius_factor * alt[i])
            near = tree.query_ball_point(xy[i], r)
            near = sorted((j for j in near if abs(j - i) > seq), key=lambda j: np.hypot(*(xy[j] - xy[i])))
            for j in near[:max_spatial]:
                out.add((min(i, j), max(i, j)))
        how += " + GPS neighbours"
    return [(names[i], names[j]) for i, j in sorted(out)], how


def registered_count(path):
    with open(os.path.join(path, "images.txt")) as fh:
        return sum(1 for line in fh if line.strip() and not line.startswith("#")) // 2


def reconstruct(work, image_dir, rows, enu, hfov=80.0, mapper="auto", positions=None, latency=0.2, log=print):
    """-> (undistorted model folder (text), undistorted images folder, stats)."""
    sfm = os.path.join(work, "sfm")
    os.makedirs(sfm, exist_ok=True)
    db = os.path.join(sfm, "database.db")
    for p in (db, db + "-shm", db + "-wal"):
        if os.path.exists(p):
            os.remove(p)
    import cv2
    h, w = cv2.imread(os.path.join(image_dir, rows[0]["name"])).shape[:2]
    f = (w / 2) / math.tan(math.radians(hfov) / 2)
    names_file = os.path.join(sfm, "images.txt")
    with open(names_file, "w") as fh:
        fh.write("\n".join(r["name"] for r in rows) + "\n")
    log(f"  {len(rows)} images {w}x{h}; focal length to start from {f:.0f} px (--hfov {hfov:g})")
    run(["colmap", "feature_extractor", "--database_path", db, "--image_path", image_dir,
         "--image_list_path", names_file,
         "--ImageReader.single_camera", "1", "--ImageReader.camera_model", "OPENCV",
         "--ImageReader.camera_params", f"{f},{f},{w / 2},{h / 2},0,0,0,0",
         "--FeatureExtraction.use_gpu", "1", "--SiftExtraction.max_num_features", "8192"], log, cwd=sfm)
    plist, how = pairs(rows)
    pairs_file = os.path.join(sfm, "pairs.txt")
    with open(pairs_file, "w") as fh:
        fh.write("\n".join(f"{a} {b}" for a, b in plist) + "\n")
    log(f"  {len(plist)} image pairs to match: {how}")
    run(["colmap", "matches_importer", "--database_path", db, "--match_list_path", pairs_file,
         "--match_type", "pairs", "--FeatureMatching.use_gpu", "1"], log, cwd=sfm)

    by_name = {r["name"]: r for r in rows}
    has_gps = sum(np.isfinite(r["x"]) for r in rows) >= 10

    def fit(nreg, txt, which):
        """A mapper's model onto the GPS: the video delay that fits best (if asked), then the similarity."""
        m = Model.read(txt)
        ids, C = m.centers()
        names = [m.images[i]["name"] for i in ids]
        P = np.array([[by_name[n][k] for k in ("x", "y", "z")] for n in names])
        st = {"images": len(rows), "registered": nreg, "mapper": which, "points": int(len(m.points["id"]))}
        if positions is not None and len(ids) >= 10:
            # The video's delay behind the telemetry (radio, encoder, and the GPS's own lag): the delay that puts the
            # cameras closest to their GPS positions. Only cheap fits: COLMAP's cameras do not depend on it.
            quiet = lambda msg: None  # noqa: E731
            fits = []
            for lat in np.round(np.arange(-0.2, 0.801, 0.05), 2):
                pos = positions(lat)
                Q = np.array([pos[n] for n in names])
                ok = np.isfinite(Q).all(axis=1)  # frames from before the GPS fix have none
                if ok.sum() < 10:
                    continue
                try:
                    fits.append((georegister(C[ok], Q[ok], m.points["xyz"], log=quiet)[3]["median_error_h_m"], lat, Q))
                except ValueError:
                    continue
            if fits:
                err, best_lat, Q = min(fits, key=lambda f: f[0])
                ref = min(fits, key=lambda f: abs(f[1] - latency))
                if err < 0.95 * ref[0]:
                    P, st["video_latency_s"] = Q, float(best_lat)
                    st["latency_note"] = (f"{best_lat:.2f} s fits the GPS best (median {err:.2f} m, against "
                                          f"{ref[0]:.2f} m at {ref[1]:.2f} s)")
                else:
                    P, st["video_latency_s"] = ref[2], float(latency)
                    st["latency_note"] = f"{latency:.2f} s (no other value fits the GPS clearly better)"
        ok = np.isfinite(P).all(axis=1)
        if ok.sum() >= 3:
            s_, R, t, g = georegister(C[ok], P[ok], m.points["xyz"], log=lambda msg: None)
            m.transform(s_, R, t)
            st["georegistration"] = g
        else:
            st["georegistration"] = None
        return m, st

    def good(st):
        """Most images placed, and the cameras agree with the GPS: the model did not drift or break (judged
        against the GPS's own noise; a handful of images agrees with anything)."""
        g = st["georegistration"]
        return (st["registered"] >= 0.8 * len(rows) and g is not None and g["median_error_h_m"] < 3.0
                and g["inliers"] >= 0.8 * g["cameras"])

    candidates = []  # (model, stats)
    if mapper in ("auto", "global"):
        try:
            gdb = os.path.join(sfm, "database_global.db")
            shutil.copy(db, gdb)
            run(["colmap", "view_graph_calibrator", "--database_path", gdb], log, cwd=sfm)
            out = os.path.join(sfm, "global")
            shutil.rmtree(out, ignore_errors=True)
            os.makedirs(out)
            run(["colmap", "global_mapper", "--database_path", gdb, "--image_path", image_dir,
                 "--output_path", out], log, cwd=sfm)
            for mdl in _models(out, "global (GLOMAP)", log, sfm):
                candidates.append(fit(*mdl))
        except RuntimeError as e:
            log(f"  global mapper failed: {e}")
    for m_, st in candidates:
        _report(st, len(rows), log)
    done = any(good(st) or (not has_gps and st["registered"] >= 0.8 * len(rows)) for _, st in candidates)
    if mapper == "prior" or (mapper == "auto" and has_gps and not done):
        if mapper == "auto":
            log("  the global model does not agree with the GPS (drift, or a scene in pieces): COLMAP's mapper with "
                "the GPS as position priors")
        prior_rows = rows
        fitted = [st for _, st in candidates if st.get("georegistration") and "video_latency_s" in st
                  and st["georegistration"]["median_error_h_m"] < 10.0]
        if positions is not None and fitted:
            lat = fitted[0]["video_latency_s"]
            pos = positions(lat)
            prior_rows = [dict(r, x=pos[r["name"]][0], y=pos[r["name"]][1], z=pos[r["name"]][2]) for r in rows]
            log(f"  priors at the video latency the global model found: {lat:.2f} s")
        write_position_priors(db, prior_rows, log)
        # Its start is a pair of images it picks; over a uniform field a poor pair stalls it after a few images.
        # So: several models allowed (the largest wins) and up to three tries with other seeds.
        for seed in (1, 2, 3):
            out = os.path.join(sfm, f"prior{seed}")
            shutil.rmtree(out, ignore_errors=True)
            os.makedirs(out)
            run(["colmap", "pose_prior_mapper", "--database_path", db, "--image_path", image_dir,
                 "--output_path", out, "--overwrite_priors_covariance", "1", "--prior_position_std_x", "3",
                 "--prior_position_std_y", "3", "--prior_position_std_z", "1",
                 "--use_robust_loss_on_prior_position", "1", "--Mapper.multiple_models", "1",
                 "--Mapper.random_seed", str(seed), "--Mapper.ba_refine_principal_point", "0"], log, cwd=sfm)
            found = [fit(*mdl) for mdl in _models(out, "incremental with GPS priors", log, sfm)]
            if found:
                best_try = max(found, key=lambda c: c[1]["registered"])
                candidates.append(best_try)
                _report(best_try[1], len(rows), log)
                if good(best_try[1]):
                    break
    if mapper == "incremental" or (mapper == "auto" and not has_gps and not done):
        out = os.path.join(sfm, "incremental")
        shutil.rmtree(out, ignore_errors=True)
        os.makedirs(out)
        run(["colmap", "mapper", "--database_path", db, "--image_path", image_dir, "--output_path", out,
             "--Mapper.multiple_models", "0", "--Mapper.ba_refine_principal_point", "0"], log, cwd=sfm)
        for mdl in _models(out, "incremental", log, sfm):
            candidates.append(fit(*mdl))
            _report(candidates[-1][1], len(rows), log)
    if not candidates:
        raise SystemExit("COLMAP could not reconstruct the scene: see colmap.log. Fly slower and lower, with the "
                         "camera tilted down, over ground with texture.")

    def score(c):  # most images placed, then the closest to the GPS
        st = c[1]
        g = st["georegistration"]
        return (good(st), st["registered"], -(g["median_error_h_m"] if g else 0))
    m, stats = max(candidates, key=score)
    if stats["registered"] < max(10, 0.3 * len(rows)):
        raise SystemExit(f"COLMAP placed only {stats['registered']} of {len(rows)} images: too little overlap or "
                         "texture to map (see work/sfm/colmap.log). Fly slower and lower, the camera down, more passes.")
    g = stats["georegistration"]
    log(f"  using the {stats['mapper']} model: {stats['registered']} of {len(rows)} images"
        + (f", cameras within {g['median_error_h_m']:.2f} m of the GPS (median)" if g else ", no GPS: not in metres"))
    if stats.get("latency_note"):
        log("  video latency: " + stats["latency_note"])
    cam = next(iter(m.cameras.values()))
    fx = cam["params"][0]
    stats["hfov_deg"] = float(2 * math.degrees(math.atan(cam["width"] / 2 / fx)))
    stats["camera"] = {"model": cam["model"], "width": cam["width"], "height": cam["height"],
                       "params": [float(v) for v in cam["params"]]}
    log(f"  camera: focal {fx:.0f} px = {stats['hfov_deg']:.1f} degrees horizontal field of view "
        f"(pass --hfov {stats['hfov_deg']:.0f} next time)")
    aligned = os.path.join(sfm, "aligned")
    shutil.rmtree(aligned, ignore_errors=True)
    m.write(aligned)

    dense = os.path.join(sfm, "undistorted")
    shutil.rmtree(dense, ignore_errors=True)
    run(["colmap", "image_undistorter", "--image_path", image_dir, "--input_path", aligned,
         "--output_path", dense, "--output_type", "COLMAP"], log, cwd=sfm)
    und_txt = os.path.join(sfm, "undistorted_txt")
    os.makedirs(und_txt, exist_ok=True)
    run(["colmap", "model_converter", "--input_path", os.path.join(dense, "sparse"), "--output_path", und_txt,
         "--output_type", "TXT"], log, cwd=sfm)
    return und_txt, os.path.join(dense, "images"), stats


def _report(st, n, log):
    g = st["georegistration"]
    if g:
        log(f"  {st['mapper']}: {st['registered']} of {n} images; on the GPS: median {g['median_error_h_m']:.2f} m "
            f"(90% < {g['p90_error_h_m']:.2f} m), height {g['median_error_v_m']:.2f} m, {g['inliers']} inliers, "
            f"scale {g['scale']:.4f}" + (", straight flight: the ground set the roll" if g["straight_flight"] else ""))
    else:
        log(f"  {st['mapper']}: {st['registered']} of {n} images (no GPS)")


def write_position_priors(db, rows, log):
    """The frames' GPS positions (metres east / north / up of the datum) into COLMAP's database as position priors
    (table pose_priors: CARTESIAN, sensor = the image's camera), for `colmap pose_prior_mapper`."""
    import sqlite3
    con = sqlite3.connect(db)
    ids = dict(con.execute("SELECT name, image_id FROM images"))
    cams = dict(con.execute("SELECT image_id, camera_id FROM images"))
    con.execute("DELETE FROM pose_priors")
    nan3 = np.full(3, np.nan).tobytes()
    cov = np.diag([9.0, 9.0, 1.0]).astype(np.float64).tobytes()
    n = 0
    for r in rows:
        iid = ids.get(r["name"])
        if iid is None or not np.isfinite([r["x"], r["y"], r["z"]]).all():
            continue
        con.execute("INSERT INTO pose_priors VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
                    (iid, iid, cams[iid], 0, np.array([r["x"], r["y"], r["z"]], np.float64).tobytes(), cov, nan3, 1))
        n += 1
    con.commit()
    con.close()
    log(f"  {n} GPS position priors written (3 m sideways, 1 m in height)")


def _models(out, which, log, cwd):
    """Every model a mapper wrote (out/0, out/1, ...) as text: [(registered images, folder, which)]."""
    found = []
    for sub in sorted(os.listdir(out)):
        p = os.path.join(out, sub)
        if not os.path.isdir(p) or not any(f.startswith("images.") for f in os.listdir(p)):
            continue
        txt = p + "_txt"
        os.makedirs(txt, exist_ok=True)
        run(["colmap", "model_converter", "--input_path", p, "--output_path", txt, "--output_type", "TXT"], log, cwd)
        found.append((registered_count(txt), txt, which))
    return found
