#!/usr/bin/env bash
# Make a map from a flight log (the zip the ground station writes when a recording stops).
#
#   ./map.sh "~/Pindad UGV-UAV/Flights/FLIGHT_20261215_101500.zip"      that flight
#   ./map.sh --latest                                                   the newest flight log on this computer
#   ./map.sh --latest --start -6.93501,107.65012 --goal -6.93622,107.65230   ... with the UGV's route between two points
#   ./map.sh --list                                                     the flight logs, newest first
#   ./map.sh FLIGHT.zip --force splat --iters 30000                     redo the splat (and what follows) for quality
#   ./map.sh --test                                                     the pipeline's own tests (no flight needed)
#   ./map.sh --view                                                     the newest map in 3D, in the web browser
#   ./map.sh --view MAP_FOLDER [--lan] [--port 8765]                    that map; --lan: also from other computers
#
# The map goes next to the Flights folder: ~/Pindad UGV-UAV/Maps/FLIGHT_20261215_101500/ (report.html first).
# Every option after the flight goes to the pipeline: ./map.sh FLIGHT.zip --help lists them.
#
# Runs in the drone-map:dgx image (./build.sh), as you, with the GPU. Mounted: the flight log (read-only), its map
# folder, this folder's code (no rebuild after a change), the UGV checkout for SAM 3.1 (UGV_DIR, default ~/UGV) and
# the Hugging Face cache with the SAM 3.1 weights (HF_CACHE, default ~/.cache/huggingface). No internet needed.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
image="${IMAGE:-drone-map:dgx}"
media="${MEDIA_DIR:-$HOME/Pindad UGV-UAV}"
ugv="${UGV_DIR:-$HOME/UGV}"
hf="${HF_CACHE:-$HOME/.cache/huggingface}"

flights() {  # every flight log under the media folder (drones 1 and 2 have their own), newest first
    find "$media" -path "*/Flights/FLIGHT_*.zip" -type f -printf '%T@ %p\n' 2>/dev/null | sort -rn | cut -d' ' -f2-
}

docker_run() {
    local extra=()
    [ -t 1 ] && extra+=(-t)
    [ -d "$ugv/ugv/src/high_level/perception/ugv_semantics" ] && extra+=(-v "$ugv:/ugv:ro")
    [ -d "$hf" ] && extra+=(-v "$hf:/home/ugv/.cache/huggingface")
    docker run --rm --gpus all --ipc=host --user "$(id -u):$(id -g)" \
        -e HOME=/home/ugv -e HF_HOME=/home/ugv/.cache/huggingface -e HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}" \
        -e PYTHONPATH=/opt/dronemap:/ugv/ugv/src/high_level/perception/ugv_semantics \
        -e PYTHONDONTWRITEBYTECODE=1 \
        -v "$here:/opt/dronemap:ro" "${extra[@]}" "$@"
}

if ! docker image inspect "$image" >/dev/null 2>&1; then
    echo "The image $image is not built yet: run ./build.sh first (once, 20-40 minutes)." >&2
    exit 1
fi

case "${1:-}" in
    ""|-h|--help)
        sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'
        exit 0 ;;
    --list)
        flights | while read -r f; do echo "$(date -r "$f" '+%Y-%m-%d %H:%M')  $(du -h "$f" | cut -f1)  $f"; done
        exit 0 ;;
    --view)
        shift
        map="" port=8765 bind=127.0.0.1
        while [ $# -gt 0 ]; do
            case "$1" in
                --lan) bind=0.0.0.0 ;;
                --port) port="$2"; shift ;;
                *) map="$1" ;;
            esac
            shift
        done
        if [ -z "$map" ]; then  # the newest map with a 3D view, else the newest map
            map="$(find "$media" -maxdepth 3 -path "*/Maps/*/report.html" -printf '%T@ %h\n' 2>/dev/null | sort -rn | head -n 1 | cut -d' ' -f2-)"
            [ -n "$map" ] || { echo "No map under $media/Maps yet: make one with ./map.sh --latest" >&2; exit 1; }
        fi
        map="$(realpath -- "${map/#\~/$HOME}")"
        [ -f "$map" ] && map="$(dirname -- "$map")"            # report.html, or a file in the map
        if [ ! -f "$map/3d/scene.json" ]; then                 # a map from before the 3D view: make it now
            [ -f "$map/work/state.json" ] || { echo "Not a map folder (no 3d/ and no work/state.json): $map" >&2; exit 1; }
            echo "Making the 3D view of $map (a minute)..."
            docker_run -e DRONEMAP_HOST_OUT="$map" -v "$map:/data/out" "$image" \
                python3 -m dronemap - --out /data/out --only viewer
        fi
        exec python3 -u - "$map" "$port" "$bind" <<'PY'
import functools, http.server, os, socket, subprocess, sys
root, port, bind = sys.argv[1], int(sys.argv[2]), sys.argv[3]


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript",
                      ".splat": "application/octet-stream", ".json": "application/json"}

    def log_message(self, *a):
        pass


for p in range(port, port + 20):
    try:
        srv = http.server.ThreadingHTTPServer((bind, p), functools.partial(Handler, directory=root))
        break
    except OSError:
        continue
else:
    sys.exit(f"No free port from {port} to {port + 19}")
urls = [f"http://localhost:{p}/3d/"]
if bind == "0.0.0.0":
    ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
    urls += [f"http://{ip}:{p}/3d/" for ip in ips if ":" not in ip]
print(f"The map in 3D: {root}")
for u in urls:
    print("  " + u)
print("Ctrl+C to stop." + ("" if bind == "0.0.0.0" else "  (--lan: also from other computers and phones)"))
if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
    subprocess.Popen(["xdg-open", urls[0]], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
try:
    srv.serve_forever()
except KeyboardInterrupt:
    pass
PY
        ;;
    --test)
        shift
        docker_run "$image" python3 /opt/dronemap/tests/test_dronemap.py "$@"
        exit $? ;;
    --latest)
        shift
        flight="$(flights | head -n 1)"
        [ -n "$flight" ] || { echo "No flight log under $media (Flights/FLIGHT_*.zip). Record a video first." >&2; exit 1; } ;;
    *)
        flight="$1"
        shift ;;
esac
flight="$(realpath -- "${flight/#\~/$HOME}")"
[ -e "$flight" ] || { echo "No such flight log: $flight" >&2; exit 1; }

name="$(basename -- "$flight")"
name="${name%.zip}"
if [ -z "${MAP_DIR:-}" ] && [ "$(basename -- "$(dirname -- "$flight")")" = "Flights" ]; then
    out="$(dirname -- "$(dirname -- "$flight")")/Maps/$name"    # ~/Pindad UGV-UAV/Maps/FLIGHT_...
else
    out="${MAP_DIR:-$(dirname -- "$flight")/${name}_map}"
fi
mkdir -p "$out"
[ -d "$ugv/ugv/src/high_level/perception/ugv_semantics" ] || \
    echo "Note: no UGV checkout at $ugv (UGV_DIR): the map gets no SAM 3.1 classes, geometry only." >&2

echo "Flight: $flight"
echo "Map:    $out"
docker_run -e DRONEMAP_HOST_OUT="$out" -v "$(dirname -- "$flight"):/data/in:ro" -v "$out:/data/out" "$image" \
    python3 -m dronemap "/data/in/$(basename -- "$flight")" --out /data/out "$@"
echo
echo "Open the report:  xdg-open \"$out/report.html\""
echo "The map in 3D:    ./map.sh --view \"$out\""
