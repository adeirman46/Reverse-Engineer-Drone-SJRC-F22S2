"""python3 -m dronemap FLIGHT.zip --out MAPDIR [options]      (mapping/map.sh runs this in the drone-map:dgx image)

Every stage keeps its results in MAPDIR; run it again and the finished stages are skipped (--force STAGE redoes one
and everything after it). --only STAGE runs one stage on what the earlier ones left.
"""
import argparse
import json
import os
import sys
import time

from . import __version__

STAGES = ("frames", "sfm", "dense", "splat", "ortho", "segment", "costmap", "plan", "viewer", "report")


def parse_args(argv):
    ap = argparse.ArgumentParser(prog="dronemap", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("flight", help="FLIGHT_*.zip from the ground station (or its folder)")
    ap.add_argument("--out", required=True, help="the map's folder")
    ap.add_argument("--force", choices=STAGES, help="redo this stage and every one after it")
    ap.add_argument("--only", choices=STAGES, help="run this stage only")
    ap.add_argument("--stop-after", choices=STAGES, help="stop after this stage")
    g = ap.add_argument_group("frames")
    g.add_argument("--fps", type=float, default=2.0, help="images per second of flight (the sharpest of each slot)")
    g.add_argument("--max-frames", type=int, default=600)
    g.add_argument("--min-alt", type=float, default=5.0, help="metres above take-off: lower frames are not used")
    g.add_argument("--video-latency", default="auto",
                   help="seconds the video arrives after the telemetry of the same moment, or auto: the one that "
                        "puts the cameras closest to their GPS positions (found after COLMAP, -0.2 to 0.8 s)")
    g = ap.add_argument_group("sfm (COLMAP / GLOMAP)")
    g.add_argument("--mapper", choices=("auto", "global", "prior", "incremental"), default="auto",
                   help="global = GLOMAP; prior = COLMAP's incremental mapper held to the GPS (pose_prior_mapper); "
                        "auto = GLOMAP, then the GPS-held mapper when GLOMAP's cameras disagree with the GPS")
    g.add_argument("--hfov", type=float, default=80.0, help="the camera's horizontal field of view, degrees (a start)")
    g = ap.add_argument_group("dense (COLMAP stereo: the height map)")
    g.add_argument("--dense-frames", type=int, default=120, help="at most this many frames in dense stereo")
    g.add_argument("--no-dense", action="store_true", help="heights from the splat alone (faster, less accurate)")
    g = ap.add_argument_group("splat (gsplat)")
    g.add_argument("--iters", type=int, default=15000, help="training steps (30000 for the best quality)")
    g.add_argument("--max-gaussians", type=int, default=1_500_000)
    g = ap.add_argument_group("ortho")
    g.add_argument("--res", type=float, default=0.05, help="metres per pixel of the orthophoto and height map")
    g = ap.add_argument_group("segment (SAM 3.1)")
    g.add_argument("--labels", nargs="*", default=None,
                   help='SAM prompts with their risk, e.g. "dirt road=0.05" "tree=1" (the UGV\'s 0-1 scale)')
    g.add_argument("--seg-frames", type=int, default=300, help="at most this many frames go through SAM")
    g.add_argument("--no-segment", action="store_true", help="geometry only: no classes")
    g = ap.add_argument_group("costmap (for the UGV)")
    g.add_argument("--plan-res", type=float, default=0.2, help="metres per cell of the cost map")
    g.add_argument("--max-slope", type=float, default=25.0, help="degrees the UGV can climb")
    g.add_argument("--max-step", type=float, default=0.5,
                   help="metres above the ground that count as an obstacle (above the map's own height noise)")
    g.add_argument("--robot-radius", type=float, default=1.2, help="metres: half the UGV's width plus a margin")
    g.add_argument("--unknown-cost", type=float, default=0.9, help="0-1: ground the drone did not see")
    g = ap.add_argument_group("plan")
    g.add_argument("--start", help="LAT,LON (default: where the drone's video began, over the ground)")
    g.add_argument("--goal", help="LAT,LON (default: where it ended)")
    g.add_argument("--road-preference", type=float, default=20.0,
                   help="how much a cost of 1 lengthens a metre: higher keeps the route on the roads")
    g = ap.add_argument_group("viewer (the map in 3D: ./map.sh --view)")
    g.add_argument("--web-splats", type=int, default=2_000_000,
                   help="at most this many Gaussians in the browser's copy of the splat (32 bytes each)")
    return ap.parse_args(argv)


class Run:
    def __init__(self, args):
        self.args = args
        self.out = os.path.abspath(args.out)
        self.work = os.path.join(self.out, "work")
        os.makedirs(self.work, exist_ok=True)
        self.logfh = open(os.path.join(self.out, "dronemap.log"), "a")
        self.state_path = os.path.join(self.work, "state.json")
        self.state = json.load(open(self.state_path)) if os.path.exists(self.state_path) else {}

    def log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line, flush=True)
        self.logfh.write(line + "\n")
        self.logfh.flush()

    def save(self):
        tmp = self.state_path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(self.state, fh, indent=1, default=float)
        os.replace(tmp, self.state_path)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    r = Run(args)
    r.log(f"dronemap {__version__}: {args.flight} -> {r.out}")
    from . import stages
    order = list(STAGES)
    todo = [args.only] if args.only else order
    if args.stop_after:
        todo = todo[:todo.index(args.stop_after) + 1]
    if args.force:
        for s in order[order.index(args.force):]:
            r.state.pop(s, None)
    t_all = time.monotonic()
    for name in todo:
        if name in r.state and r.state[name].get("done") and not args.only:
            r.log(f"[{name}] done before ({r.state[name].get('seconds', 0):.0f} s): kept")
            continue
        r.log(f"[{name}]")
        t0 = time.monotonic()
        result = getattr(stages, name)(r) or {}
        result.update(done=True, seconds=round(time.monotonic() - t0, 1))
        r.state[name] = result
        r.save()
        r.log(f"[{name}] finished in {result['seconds']:.0f} s")
    r.log(f"all done in {time.monotonic() - t_all:.0f} s: {os.path.join(r.out, 'report.html')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
