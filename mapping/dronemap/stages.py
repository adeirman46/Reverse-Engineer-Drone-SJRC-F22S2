"""The pipeline's stages: each takes the Run (args, folders, log, state of the earlier stages) and returns what the
later ones and the report need. Files go into the map's folder; work files into its work/ folder."""
import os

from .geo import Enu


def _pkg(r):
    from .flightpkg import FlightPackage
    return FlightPackage(r.args.flight, r.work)


def _enu(r):
    d = r.state["frames"]["datum"]
    return Enu(d["lat"], d["lon"])


def frames(r):
    from .frames import datum_for, extract
    pkg = _pkg(r)
    enu, why = datum_for(pkg)
    s = pkg.summary()
    r.log(f"  flight log {s['name']}: {s['frames']} frames ({s['codec']}, {s['video_s']} s), "
          f"{s['telemetry_rows']} telemetry rows, GPS {'yes' if s['gps'] else 'NO'}, "
          f"highest {s['max_alt_m'] if s['max_alt_m'] is not None else '?'} m")
    r.log(f"  datum (0, 0 of the map): {enu.lat0:.7f}, {enu.lon0:.7f}, {why}")
    lat = pkg.meta.get("video_latency_s") if str(r.args.video_latency) == "auto" else None
    rows = extract(pkg, os.path.join(r.work, "images"), enu, fps=r.args.fps, max_frames=r.args.max_frames,
                   min_alt=r.args.min_alt, latency=float(lat) if lat is not None else _latency(r), log=r.log)
    track = [(row["lat"], row["lon"], row["alt"]) for row in rows]
    return {"datum": {**enu.as_dict(), "source": why}, "images": len(rows), "flight": s,
            "first": track[0], "last": track[-1], "meta": pkg.meta}


def _latency(r, default=0.2):
    v = str(r.args.video_latency)
    return default if v == "auto" else float(v)


def _fixed_latency(r):
    """The flight log's own latency (meta.json video_latency_s: footage whose telemetry is per frame), or None."""
    if str(r.args.video_latency) != "auto":
        return float(r.args.video_latency)
    meta = r.state.get("frames", {}).get("meta") or {}
    v = meta.get("video_latency_s")
    return float(v) if v is not None else None


def sfm(r):
    import numpy as np
    from .frames import read_images_csv
    from .sfm import reconstruct
    rows = read_images_csv(os.path.join(r.work, "images.csv"))
    pkg, enu = _pkg(r), _enu(r)
    positions = None
    fixed = _fixed_latency(r)
    if pkg.has_gps and fixed is None:
        t_cap, _ = pkg.frame_capture_times(0.0)
        index = {row["name"]: int(row["index"]) for row in rows}

        def positions(latency):
            """Where the telemetry puts each image's camera if the video is `latency` s behind it."""
            st = pkg.state_at(t_cap - latency)
            x, y = enu.to_xy(st["lat"], st["lon"])
            z = st["alt"] if pkg.has_alt else np.zeros_like(x)
            return {name: (float(x[i]), float(y[i]), float(z[i])) for name, i in index.items()}
    model, images, stats = reconstruct(r.work, os.path.join(r.work, "images"), rows, enu, hfov=r.args.hfov,
                                       mapper=r.args.mapper, positions=positions,
                                       latency=fixed if fixed is not None else _latency(r), log=r.log)
    return {"model": model, "images_dir": images, **stats}


def dense(r):
    from .dense import stereo
    if r.args.no_dense:
        r.log("  --no-dense: heights from the splat alone")
        return {"skipped": True}
    try:
        return stereo(os.path.dirname(r.state["sfm"]["model"]), max_frames=r.args.dense_frames, log=r.log)
    except RuntimeError as e:  # the splat's heights still make a map
        r.log(f"  dense stereo failed, heights from the splat: {e}")
        return {"skipped": True, "why": str(e)}


def splat(r):
    from .splat import train
    s = r.state["sfm"]
    return train(s["model"], s["images_dir"], os.path.join(r.out, "splat"), iters=r.args.iters,
                 max_gaussians=r.args.max_gaussians, log=r.log)


def ortho(r):
    from .ortho import render
    d = r.state.get("dense") or {}
    return render(r.state["splat"]["checkpoint"], r.state["sfm"]["model"], r.out, _enu(r), res=r.args.res,
                  dense_ply=d.get("ply"), log=r.log)


def segment(r):
    from .segment import segment_frames
    if r.args.no_segment:
        r.log("  --no-segment: geometry only")
        return {"skipped": True}
    s = r.state["sfm"]
    return segment_frames(r.out, s["model"], s["images_dir"], labels=r.args.labels, max_frames=r.args.seg_frames,
                          log=r.log)


def costmap(r):
    from .costmap import build
    a = r.args
    return build(r.out, _enu(r), plan_res=a.plan_res, max_slope=a.max_slope, max_step=a.max_step,
                 robot_radius=a.robot_radius, unknown_cost=a.unknown_cost, log=r.log)


def plan(r):
    from .plan import plan_route
    f = r.state["frames"]
    try:
        return plan_route(r.out, _enu(r), start=r.args.start, goal=r.args.goal, default_start=f["first"],
                          default_goal=f["last"], preference=r.args.road_preference,
                          unknown_cost=r.args.unknown_cost, log=r.log)
    except SystemExit as e:  # no way through, or a point off the map: the rest of the map is still good
        r.log(f"  no route: {e}")
        return {"failed": str(e)}


def viewer(r):
    from .viewer import build
    return build(r, max_splats=getattr(r.args, "web_splats", 2_000_000))


def report(r):
    from .report import write_report
    return write_report(r)
