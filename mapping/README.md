# Drone flight → map for the UGV

The ground station records a **flight log** while you record a video. On the DGX Spark, one command turns it into a
map for the UGV: an orthophoto, a height map, what the ground is (SAM 3.1), a **cost map** for Nav2, and a **route**
as GPS waypoints. A 3D **Gaussian splat** of the area comes with it, with a **3D view in the web browser** where the
UGV shows up live (its GPS, odometry and LiDAR points over rosbridge) once it drives there.

```
 ground station (Record)          mapping/map.sh, in the drone-map:dgx image on the DGX Spark
 ───────────────────────          ───────────────────────────────────────────────────────────────────────────────────
 video.h265 + telemetry.csv ──► frames ─► COLMAP/GLOMAP ─► dense stereo ─► gsplat ─► ortho ─► SAM 3.1 ─► cost map ─► route
 FLIGHT_….zip                   sharp    poses on GPS     heights         splat     + height  classes    Nav2 YAML   GPS
```

| Stage | What it does | Tool |
| --- | --- | --- |
| frames | the sharpest frame of every ½ s while flying, each with the drone's GPS position, height and attitude at the moment it was captured | PyAV |
| sfm | where each frame was taken from, then onto the GPS (metres east / north of take-off); finds the camera's field of view and the video's delay | COLMAP 4.2 with CUDA: **GLOMAP** (`colmap global_mapper`) first; if its cameras disagree with the GPS (drift), COLMAP's mapper held to the GPS (`pose_prior_mapper`) |
| dense | the ground's shape | COLMAP dense stereo (PatchMatch, GPU) |
| splat | a 3D Gaussian splat of the area, in those metres | gsplat 1.5 (MCMC) |
| ortho | straight down: orthophoto (from the splat) + height map (from stereo), 5 cm per pixel | gsplat, orthographic camera |
| segment | what the ground is: road, path, grass, bush, tree, water, building, car | **SAM 3.1** from `~/UGV` (the UGV's own segmenter and risk scale), on the drone's frames, voted onto the map |
| costmap | 0 (ideal road) … 1 (never) per 20 cm: classes + slope + roughness + obstacles, grown by the UGV's radius | numpy / scipy |
| plan | the cheapest way between two GPS points, keeping to the roads | Dijkstra |
| viewer | the 3D view: the splat for the browser, the drone's path, the route, the ground's height | three.js + Spark (MIT) |
| report | `report.html` with all of it | |

## 1. Once: build the image (20–40 min)

The image is built on top of the UGV's image (`ugv:dgx`, from `~/UGV/docker`), which already has PyTorch for the
GB10 and SAM 3.1. SAM 3.1's weights come from `~/.cache/huggingface` (already there for the UGV), so no internet is
needed when making maps.

```bash
cd ~/Reverse-Engineer-Drone-SJRC-F22S2/mapping
./build.sh            # drone-map:dgx: COLMAP 4.2.1 with CUDA (with GLOMAP), gsplat 1.5.3, PyAV
./map.sh --test       # the pipeline's own tests, about 20 s: "all passed"
```

## 2. Fly and record

1. Start the ground station as usual (`./run-gui.sh`, or the desktop icon) and connect the drone.
2. Wait for a **GPS fix** (GPS mode, satellites shown). Without a fix the map has no scale and no position.
3. Take off. Point the **gimbal down** (the gimbal-down button, all the way: position 90). Climb to **30–50 m**.
4. Press **Record** (the round button). Next to the time it shows **· LOG**: the flight log is recording
   (position, height, attitude and the video, on one clock). The drone also records full quality on its SD card.
5. Fly over the area **slowly (3–5 m/s)**:
   - a road: 2 or 3 passes along it, 15–20 m apart;
   - an area: back-and-forth lines (the **Plan** tab, up to 16 waypoints) with the lines about as far apart as
     half your height (40 m high → lines 20 m apart);
   - turns and a second pass over the same ground help COLMAP and the GPS fit; a hover adds nothing.
6. Press **Record** again to stop. After a few seconds the window says **Flight log saved for the map**, and the
   log names the file:

```
~/Pindad UGV-UAV/Flights/FLIGHT_20261215_101500.zip          (with two drones: ~/Pindad UGV-UAV/Drone 1/Flights/…)
```

A 5-minute flight is about 130 MB. The video MP4 is still saved in `Videos/` as before.

**With the phone app (1.6)** it is the same: Record shows **· LOG**, and after Stop the zip is in the phone's
Download/Pindad UGV-UAV/Flights. Tap **Send** on the "Flight log saved for the map" chip (or share it from the Files
app) to get it to the DGX Spark: Quick Share, Google Drive, a chat with yourself, or a USB cable. Put it anywhere and
give `map.sh` its path. **Settings › Flight log with each video** turns the log off (video only) in both apps.

**What makes a good map:** texture on the ground (grass, gravel, a road's edges), daylight without long shadows,
little wind, the gimbal down, no fast turns. Water, snow, fresh asphalt and a uniform field are hard for COLMAP.

## 3. Make the map

```bash
cd ~/Reverse-Engineer-Drone-SJRC-F22S2/mapping
./map.sh --latest                    # the newest flight log
./map.sh --list                      # all of them, newest first
./map.sh "/home/usr/Pindad UGV-UAV/Flights/FLIGHT_20261215_101500.zip"
```

The map goes to `~/Pindad UGV-UAV/Maps/FLIGHT_20261215_101500/`. Measured on the DGX Spark (the UGV's VLM running
beside it):

| Stage | Aukerman test, 77 frames | DJI video, 66 frames |
| --- | --- | --- |
| frames + COLMAP / GLOMAP | 35 s | 75 s (GLOMAP, then the GPS-held mapper) |
| dense stereo | 4 min | 2 min |
| splat (15 000 steps) | 9 min | 7 min |
| orthophoto, SAM 3.1, cost map, route | 1.5 min | 1 min |

A 5-minute flight gives about 600 frames: expect 20–30 minutes (dense stereo uses at most 120 frames).

Run it again and the finished stages are kept; `--force STAGE` redoes one stage and everything after it.

## 4. Look at the report

```bash
xdg-open "$HOME/Pindad UGV-UAV/Maps/FLIGHT_20261215_101500/report.html"
```

Check these numbers first:

| Line | Good | If not |
| --- | --- | --- |
| Images used: placed by COLMAP | nearly all | fly slower, lower, gimbal down; more overlap between lines |
| On the GPS: median sideways | under 2–3 m | the drone's GPS was poor: wait longer for a fix |
| On the GPS: median in height | under 1 m | |
| Heights: against COLMAP's points | median under 0.2 m | `--force splat --iters 30000` |
| Map: % seen | most of the rectangle | the edges of a flight are always thin |

The **classes** picture shows what SAM 3.1 found. If it misses something, name it differently with your own
labels and risks (the UGV's scale: 0 ideal road, 0.2 fine, 0.4 better avoided, 0.6 avoid if there is another way,
0.8 dangerous, 1 never):

```bash
./map.sh --latest --force segment --labels "dirt road=0.05" "gravel road=0.05" "rice field=0.8" \
    "grass=0.3" "bush=0.7" "tree=1" "river=1" "building=1"
```

## 4b. The map in 3D, and the UGV in it

```bash
./map.sh --view                          # the newest map: opens http://localhost:8765/3d/ in the browser
./map.sh --view "<map folder>" --lan     # that map, also from other computers and phones on the network
```

The Gaussian splat in the browser (three.js with Spark), with the drone's path in orange and the UGV's route in green.
Mouse: left turns, right moves, the wheel zooms to the cursor; **double-click** the ground for its latitude and
longitude (copied, ready for `--start` / `--goal`). F: the whole map, T: straight down, U: follow the UGV.

**The UGV live** (the panel on the right): type the UGV's address in *rosbridge* (`192.168.x.y`, or
`ws://192.168.x.y:9090`; the UGV's `autonomy.launch.py` starts rosbridge on 9090) and **Connect**. It reads the
UGV's own topics:

| Topic | What the view does with it |
| --- | --- |
| `/ugv/gnss/fix` (NavSatFix) | where the UGV is on the map: the same equirectangular metres as the map's datum |
| `/Odometry` (FAST-LIO2) | the UGV's position and heading in its odometry frame (`camera_init`), 20 Hz |
| `/cloud_registered` (PointCloud2) | its LiDAR points (every 0.4 s, at most 30 000 a scan), coloured by height above the map's ground: blue ground, green bushes, red trees and roofs |

FAST-LIO2's frame starts wherever the LiDAR started, turned however the UGV stood. **auto from GPS** finds the
offset (x, y, z, yaw) that puts it on the map: as the UGV drives, pairs of (odometry, GPS) positions; once it has
moved 5 m, the turn and shift that join them best (before that only the shift). Without GPS (or to correct it),
type the offset yourself: X, Y, Z in metres, Yaw in degrees; typing switches *auto* off. *LiDAR above the ground* sets
the height (1 m by default). Everything is remembered per map in the browser. *Clear point cloud* starts the cloud
and the trail again; *Point cloud: points kept* is how much history stays (the oldest go first).

The browser gets a cleaned copy of the splat (`3d/splat.splat`, 32 bytes a Gaussian): the nearly transparent ones,
the oversized and needle-thin ones, the ones fewer than 3 frames saw from a sensible distance and the ones far above
or below the ground are left out (the full splat stays in `splat/splat.ply`). A map made before the 3D view gets
it the first time `--view` opens it. A page from disk (`file://`) cannot read the splat next to it: always through
`--view`.

**Try it without a UGV:** `tools/fake_ugv.py` drives a map's route and publishes the three topics like the UGV,
with its own rosbridge on port 9191 and on ROS domain 77, so that a UGV stack running on the same computer never
takes its made-up GPS and odometry as its own (it refuses domain 0). Its odometry frame is turned 37°: the view must
find that by itself. The command is at the top of the file; then *rosbridge* `ws://localhost:9191`.

## 5. Plan the UGV's route

By default the route runs from where the video began to where it ended. Give your own start and goal as
`LAT,LON` (copy them from the map in the ground station):

```bash
./map.sh --latest --force plan --start -6.935012,107.650120 --goal -6.936220,107.652300
./map.sh --latest --force plan --road-preference 50       # stay on the roads even when it is much longer
```

The route: `route.csv` (waypoints every 5 m: `lat, lon, east_m, north_m`) and `route.geojson`.

## 6. Use it on the UGV

| File | For |
| --- | --- |
| `route.csv`, `route.geojson` | GPS waypoints for the UGV's missions |
| `costmap.yaml` + `costmap.png` | Nav2's `map_server` as a static map (mode `scale`; white free, black lethal, transparent unknown). Its frame is metres east / north of the datum written at its top: the same equirectangular metres as the UGV's `ugv_mission/geo.py`. If the UGV's `map` frame is rotated or shifted from it (navsat_transform), publish a static transform between the two. |
| `costmap.tif`, `ortho.tif`, `height.tif`, `classes.tif`, `risk.tif`, `layers/*.tif` | GeoTIFFs (EPSG:4326): open them in QGIS on top of a satellite map |
| `3d/` | the 3D view (`./map.sh --view`): the cleaned splat, the drone's path, the route, the ground's height, and the UGV live |
| `splat/splat.ply` | the full 3D splat: open it in a 3DGS viewer such as SuperSplat (it runs in the browser; it can also run offline from its source) |
| `map.json`, `grid.json` | the datum, the grid and the numbers, for programs |

**The map is a snapshot.** Things move (people, vehicles, branches), and the drone sees nothing under trees (that
ground costs 0.9 or is an obstacle). The UGV still needs its own obstacle detection; the map is for choosing the
way, not for driving blind.

**Position accuracy.** The map sits where the drone's GPS put it: usually within 1–3 m, sometimes worse. A dirt road
is about 3 m wide, so before trusting a route on a narrow road, check one or two points: drive the UGV to a corner
you can see on the orthophoto and compare its GPS with the map's. An RTK GPS on the UGV removes the UGV's half of the
error.

## Options

`./map.sh FLIGHT.zip --help` lists them all. The ones worth knowing:

| Option | Default | |
| --- | --- | --- |
| `--fps` | 2 | images per second of flight (more for fast flights) |
| `--min-alt` | 5 | frames lower than this many metres above take-off are not used |
| `--video-latency` | auto | seconds the video lags the telemetry; `auto` finds it from the GPS fit after COLMAP |
| `--hfov` | 80 | the camera's horizontal field of view to start from; the report gives the measured one (use it next time) |
| `--mapper` | auto | `global` (GLOMAP), `prior` (COLMAP's mapper held to the GPS), `incremental`, or `auto`: GLOMAP first, then the GPS-held mapper when GLOMAP's cameras disagree with the GPS |
| `--dense-frames` | 120 | at most this many frames in dense stereo (about 3 s each) |
| `--no-dense` | | heights from the splat alone: faster, but on uniform ground off by a metre or more |
| `--iters` | 15000 | splat training steps (30000: sharper, twice as long) |
| `--res` | 0.05 | metres per pixel of the orthophoto and height map |
| `--labels` | aerial set | SAM prompts with their risk, `"label=risk"` |
| `--plan-res` | 0.2 | metres per cell of the cost map |
| `--max-slope` | 25 | degrees the UGV can climb |
| `--max-step` | 0.5 | metres above the ground that count as an obstacle (the UGV climbs 0.2 m, but the map's own height noise is ~0.2 m) |
| `--robot-radius` | 1.2 | metres: obstacles grow by this |
| `--unknown-cost` | 0.9 | cost of ground the drone never saw |
| `--start`, `--goal` | the flight's ends | `LAT,LON` |
| `--road-preference` | 20 | how strongly the route keeps to cheap ground |
| `--no-segment` | | no SAM: geometry only |

Environment for `map.sh`: `UGV_DIR` (default `~/UGV`), `HF_CACHE` (default `~/.cache/huggingface`), `MEDIA_DIR`
(default `~/Pindad UGV-UAV`), `MAP_DIR` (where the map goes), `IMAGE` (default `drone-map:dgx`).

## Try it without flying

OpenDroneMap's public sample flight over Aukerman Park, Ohio (77 geotagged photos, CC0) turned into a flight log
exactly like the ground station's (H.265, telemetry at the drone's rates):

```bash
git clone --depth 1 https://github.com/OpenDroneMap/odm_data_aukerman ~/odm_data_aukerman     # 540 MB
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/opt/dronemap:ro" -v "$HOME:/data" drone-map:dgx \
    python3 /opt/dronemap/tools/photos_to_flight.py /data/odm_data_aukerman/images /data/FLIGHT_aukerman.zip
MAP_DIR=~/aukerman_map ./map.sh ~/FLIGHT_aukerman.zip
```

`tools/photos_to_flight.py` also turns geotagged photos from an SD card into a flight log.

**Footage from another drone** (a DJI video with its `.SRT` beside it, which has the GPS of every frame) becomes a
flight log the same way, re-encoded like the SJRC's live stream (H.265, 30 fps, 3.5 Mbit/s):

```bash
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/opt/dronemap:ro" -v "$HOME:/data" drone-map:dgx \
    python3 /opt/dronemap/tools/video_to_flight.py /data/DJI_0317.MP4 /data/FLIGHT_dji0317.zip
MAP_DIR=~/dji0317_map ./map.sh ~/FLIGHT_dji0317.zip
```

## When something goes wrong

| Message | What to do |
| --- | --- |
| `NO GPS FIX in this log` | record outdoors after the ground station shows a GPS fix |
| `no frame with the drone at 5 m or higher` | `--min-alt 2`, or check that the drone reported its height |
| `COLMAP could not reconstruct the scene` | `work/sfm/colmap.log` says why. Usually too little overlap or texture: fly slower, lower, more lines |
| few images placed / a map in pieces | `--mapper incremental`; more overlap next time |
| the map is shifted from a satellite image | the drone's GPS: compare with the UGV's GPS at a visible point |
| SAM labels wrong | `--force segment --labels …` with other words (see above) |
| `no drivable way from the start to the goal` | look at `costmap_preview.jpg`: unseen ground or an obstacle closes it; raise `--max-step`, lower `--robot-radius`, or pick other points |
| out of GPU memory | `--max-gaussians 800000`; the UGV's VLM shares the GPU |

A flight log left by a crash (no zip, a `Flights/FLIGHT_…` folder) can be mapped too: `./map.sh "…/Flights/FLIGHT_…"`.

## What is tested

- **The 3D view:** the Aukerman and DJI maps' splats exported and drawn in headless Chrome (Spark, WebGL 2); the
  fake UGV (`tools/fake_ugv.py`, its odometry frame turned 37°) over rosbridge: 10 Hz odometry, 2 Hz clouds and 5 Hz
  GPS arrive, *auto from GPS* found 37.02° and the start within 3 cm, and the LiDAR points lie on the splat's ground.
  `tests/test_dronemap.py` checks the export (file layout, filters, frame counts, the preview's camera). Not yet tried
  with the real UGV, nor on a phone.

- **The ground station's flight log:** unit test (`dgx-spark/tests/test_offline.py`, `test_flight_log_zip`); a
  recorded drone capture played through the real window: Record shows **· LOG**, Stop gives **Flight log saved for
  the map**, closing the window while recording still finishes the MP4 and the zip; 1 205 H.265 frames decoded back
  frame for frame.
- **The phone app's flight log** (`FlightLog.java`): the app's own Java code (`FlightLog` and its `Telemetry`
  decoder) run on a desktop JVM with a recorded capture (600 H.265 frames, 410 attitude messages): the same files and
  columns as the ground station's, frame offsets matching the video, frame times on the camera clock (rate 0.9999);
  a recording killed half-way is repaired and zipped at the next start. `dronemap` opens both zips and decodes their
  frames. Saving into Download and the Send chip need the phone: not yet tried.
- **Aukerman Park** (OpenDroneMap's public flight, 77 straight-down photos, turned into a flight log with
  `tools/photos_to_flight.py`): all 77 frames placed by GLOMAP, cameras within 0.9 m of their GPS (median); field
  of view measured 68.2° (the camera's is 69.4°); heights within 0.12 m of COLMAP's points (median, 90 % within
  0.32 m); paths, parking lot and grass 0.0–0.06 m above the estimated ground, bushes 0.9 m, trees 10 m; SAM 3.1
  found the paths, the parking lot, grass, trees, the pond, the building and the cars; the route (294 m) keeps to
  the mown track, 96 % of it on cheap ground.
- **A real DJI video** (`DJI_0317.MP4` + `.SRT` from github.com/pierotofy/drone_dataset_dji_video, 47 s, camera
  tilted about 45°, 30 m high), re-encoded like the SJRC's stream with `tools/video_to_flight.py`: GLOMAP drifted
  (12–14 m off the GPS) and the GPS-held mapper took over: 66 of 66 frames, 0.2 m from the GPS; heights within
  0.12 m of COLMAP's points. Only 21 % of the area it filmed is mapped: the rest was seen near the horizon, which
  cannot be mapped from above (the map marks it as unseen instead of guessing). **Point the gimbal down.**
- `tests/test_dronemap.py`: the GPS ↔ metres conversion (the UGV's), telemetry interpolation and the camera
  clock, georegistration (back-and-forth and straight flights, bad fixes), model transforms, cost map and route.

What the tests taught the pipeline (now built in):

- A Gaussian splat looks right but its surface can be a metre or more off on uniform ground (on Aukerman: 2.8 m of
  spread in a mown field, 1.3 m too low); dense stereo agreed with COLMAP's points to 0.1 m. So heights come from
  stereo, the splat gives the colours and the 3D model.
- SAM 3.1 recognises the drone's real frames, not the splat's rendering: classes are voted from the frames.
- Global mapping (GLOMAP) can drift along a corridor over a uniform field; the GPS-held mapper does not.

**Not yet tested with a real flight of this drone (SJRC F22 S2).** Things to check on the first one:

- whether COLMAP copes with the live stream's 720p, 3.5 Mbit/s H.265 (the DJI test was re-encoded to that rate and
  worked);
- the video's real delay behind the telemetry (the report and `dronemap.log` show the one found);
- the gimbal position's meaning (0 = level, 90 = down is assumed).

Not done yet: mapping from the SD card's full-quality video (the flight log's `events.csv` has the record start time
for it), and loading the map into the UGV's mission planner.

## Files

| | |
| --- | --- |
| `Dockerfile`, `build.sh` | the image |
| `map.sh` | runs the pipeline in the image |
| `dronemap/` | the pipeline: `frames.py`, `sfm.py` + `align.py` (COLMAP, GPS), `dense.py` (stereo), `splat.py`, `ortho.py`, `segment.py`, `costmap.py`, `plan.py`, `viewer.py` (the 3D view's files), `report.py`; `flightpkg.py` reads the flight log |
| `viewer/` | the 3D view (copied into each map's `3d/`): `index.html`, `viewer.js`; `vendor/`: three.js 0.187 and Spark 2.4 (MIT, unchanged, `vendor/VERSIONS.txt`) |
| `tools/fake_ugv.py` | a pretend UGV for the 3D view (GPS, FAST-LIO2 odometry and cloud over its own rosbridge) |
| `tools/photos_to_flight.py` | geotagged photos → a flight log |
| `tools/video_to_flight.py` | a drone video (+ DJI .SRT) → a flight log |
| `tests/test_dronemap.py` | the tests |
| `../dgx-spark/pindad_gcs/flightlog.py` | the ground station's flight log |
