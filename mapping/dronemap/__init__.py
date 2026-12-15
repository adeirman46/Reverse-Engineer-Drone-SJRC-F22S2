"""dronemap: a drone flight log (video + telemetry, from the ground station's record button) into a map for the UGV.

    python3 -m dronemap FLIGHT_20261215_101500.zip --out MAPDIR       (inside drone-map:dgx; mapping/map.sh runs it)

Stages, each resumable (its outputs are kept, --force redoes them):
  frames   the video's frames, the sharpest of every 1/fps s while the drone flies, each with its GPS position,
           height and attitude at the moment it was captured
  sfm      COLMAP: SIFT on the GPU, pairs from time and GPS; GLOMAP's global mapper (`colmap global_mapper`), and
           when its cameras disagree with the GPS (drift on a corridor, a scene in pieces) COLMAP's incremental mapper
           held to the GPS (`colmap pose_prior_mapper`); the model onto the GPS: metres east / north / up about a
           datum, as the UGV's ugv_mission
  dense    COLMAP's dense stereo (PatchMatch on the GPU): the ground's shape, for the height map
  splat    a 3D Gaussian splat of the scene (gsplat), in those metres: the orthophoto's colours and the 3D model
  ortho    straight down: an orthophoto (splat) and a height map (stereo; the splat where stereo saw nothing)
  segment  SAM 3.1 on the drone's frames, voted onto the map, with the UGV's labels and risk scale (~/UGV)
  costmap  classes + slope + roughness + obstacles -> a cost grid (Nav2 map_server YAML + PNG, GeoTIFF)
  plan     the cheapest path between two GPS points on it (roads first), as GPS waypoints for the UGV
  report   report.html: what came out, with pictures and numbers
"""
__version__ = "1.0.0"
