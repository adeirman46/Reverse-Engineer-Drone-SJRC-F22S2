"""The UGV's route on the cost map: the cheapest way from a start to a goal (GPS), as GPS waypoints.

Each step between neighbouring cells (8 directions) costs its length times (1 + --road-preference x the cells'
mean cost): with the default 20, a metre of road (0.05) costs 2, of grass (0.3) 7, of unseen ground (0.9) 19, so
the route keeps to the roads unless leaving them saves a lot. Lethal cells (1) are not crossed. Dijkstra over
the grid (scipy, in C); maps over 4 million cells are planned on a coarser copy (the riskiest cell of each block).

Start and goal default to where the drone's frames began and ended (over the ground the map covers); either moves
to the nearest drivable cell within 25 m, and says so.

Files: route.geojson (LineString, lon/lat), route.csv (waypoints every 5 m: lat, lon, metres east / north of the
datum), route_preview.jpg.
"""
import csv
import json
import os

import cv2
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .georaster import Grid, preview

MAX_CELLS = 4_000_000


def _parse(p):
    if p is None:
        return None
    if isinstance(p, (list, tuple)):
        return float(p[0]), float(p[1])
    a, b = p.split(",")
    return float(a), float(b)


def _snap(cost, rc, max_cells, what, log):
    r, c = rc
    H, W = cost.shape
    if not (0 <= r < H and 0 <= c < W):
        raise SystemExit(f"the {what} is outside the map")
    if cost[r, c] < 1.0:
        return r, c
    ok = cost < 1.0
    d, (ir, ic) = ndimage.distance_transform_edt(~ok, return_indices=True)
    if d[r, c] > max_cells:
        raise SystemExit(f"no drivable ground within {max_cells} cells of the {what}")
    log(f"  the {what} is on an obstacle: moved {d[r, c]:.0f} cells to the nearest drivable one")
    return int(ir[r, c]), int(ic[r, c])


def _simplify(pts, tol):
    """Douglas-Peucker on a polyline (N x 2), without recursion (a long winding route is thousands of cells)."""
    keep = np.zeros(len(pts), bool)
    keep[[0, -1]] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i0, i1 = stack.pop()
        if i1 - i0 < 2:
            continue
        a, ab = pts[i0], pts[i1] - pts[i0]
        seg = pts[i0 + 1:i1] - a
        n = np.hypot(*ab)
        d = np.abs(ab[0] * seg[:, 1] - ab[1] * seg[:, 0]) / n if n > 0 else np.hypot(*seg.T)
        j = int(np.argmax(d))
        if d[j] > tol:
            keep[i0 + 1 + j] = True
            stack += [(i0, i0 + 1 + j), (i0 + 1 + j, i1)]
    return pts[keep]


def _resample(pts, step):
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] == 0:
        return pts[:1]
    t = np.append(np.arange(0, s[-1], step), s[-1])
    return np.stack([np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])], 1)


def plan_route(out_dir, enu, start=None, goal=None, default_start=None, default_goal=None, preference=20.0,
               unknown_cost=0.9, log=print):
    pg = Grid.load(os.path.join(out_dir, "work", "plan_grid.json"))
    cost = np.load(os.path.join(out_dir, "work", "costmap.npy")).astype(np.float32)
    cost = np.where(np.isfinite(cost), cost, unknown_cost)
    k = 1
    while cost.size / (k * k) > MAX_CELLS:
        k += 1
    if k > 1:
        H, W = cost.shape
        p = np.full((-(-H // k) * k, -(-W // k) * k), 1.0, np.float32)
        p[:H, :W] = cost
        cost = p.reshape(p.shape[0] // k, k, p.shape[1] // k, k).max(axis=(1, 3))
        pg = Grid(pg.x_min, pg.y_max, pg.res * k, cost.shape[1], cost.shape[0], pg.datum)
        log(f"  planning on {pg.res:.2f} m cells (the map has more than {MAX_CELLS:,})")
    H, W = cost.shape
    s_ll = _parse(start) or tuple(default_start[:2])
    g_ll = _parse(goal) or tuple(default_goal[:2])
    pts = {}
    for what, ll, given in (("start", s_ll, start), ("goal", g_ll, goal)):
        x, y = enu.to_xy(ll[0], ll[1])
        r0, c0 = (int(v) for v in pg.to_cell(x, y))
        if not given:  # the flight's own ends may lie just outside what the map covers
            r0, c0 = min(max(r0, 0), H - 1), min(max(c0, 0), W - 1)
        pts[what] = _snap(cost, (r0, c0), int(25 / pg.res), what, log)

    # The grid as a graph: 8 neighbours, undirected, lethal cells left out.
    free = cost < 1.0
    idx = np.arange(H * W).reshape(H, W)
    rows, cols, wts = [], [], []
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        sl_a = (slice(0, H - dr), slice(max(0, -dc), W - max(0, dc)))
        sl_b = (slice(dr, H), slice(max(0, dc), W - max(0, -dc)))
        a = free[sl_a] & free[sl_b]
        step = pg.res * np.hypot(dr, dc)
        w = step * (1 + preference * 0.5 * (cost[sl_a] + cost[sl_b]))
        rows.append(idx[sl_a][a])
        cols.append(idx[sl_b][a])
        wts.append(w[a])
    G = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(H * W, H * W)).tocsr()
    s_i, g_i = idx[pts["start"]], idx[pts["goal"]]
    dist, pred = dijkstra(G, directed=False, indices=s_i, return_predecessors=True)
    if not np.isfinite(dist[g_i]):
        raise SystemExit("no drivable way from the start to the goal on this map (obstacles or unseen ground "
                         "close it off): look at costmap_preview.jpg, or pick another start / goal")
    path = [g_i]
    while path[-1] != s_i:
        path.append(pred[path[-1]])
    path = np.array(path[::-1])
    r, c = np.divmod(path, W)
    x, y = pg.cell_centre(r, c)
    xy = np.stack([x, y], 1)
    length = float(np.hypot(*np.diff(xy, axis=0).T).sum())
    on_path = cost[r, c]
    way = _resample(_simplify(xy, pg.res * 1.5), 5.0)
    lat, lon = enu.to_ll(way[:, 0], way[:, 1])

    with open(os.path.join(out_dir, "route.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["seq", "lat", "lon", "east_m", "north_m"])
        for i in range(len(way)):
            w.writerow([i, f"{lat[i]:.8f}", f"{lon[i]:.8f}", f"{way[i, 0]:.2f}", f"{way[i, 1]:.2f}"])
    stats = {"length_m": round(length, 1), "waypoints": int(len(way)), "mean_cost": float(on_path.mean()),
             "max_cost": float(on_path.max()), "cheap_share": float((on_path <= 0.2).mean()),
             "start": [float(v) for v in enu.to_ll(*pg.cell_centre(*pts["start"]))],
             "goal": [float(v) for v in enu.to_ll(*pg.cell_centre(*pts["goal"]))],
             "datum": {"lat": enu.lat0, "lon": enu.lon0}, "road_preference": preference}
    geo = {"type": "FeatureCollection", "features": [
        {"type": "Feature", "properties": {"name": "UGV route", **stats},
         "geometry": {"type": "LineString", "coordinates": [[float(lon[i]), float(lat[i])] for i in range(len(way))]}},
        {"type": "Feature", "properties": {"name": "start"},
         "geometry": {"type": "Point", "coordinates": stats["start"][::-1]}},
        {"type": "Feature", "properties": {"name": "goal"},
         "geometry": {"type": "Point", "coordinates": stats["goal"][::-1]}}]}
    with open(os.path.join(out_dir, "route.geojson"), "w") as fh:
        json.dump(geo, fh, indent=1)

    # The route on the cost map and on the orthophoto, side by side.
    base = cv2.imread(os.path.join(out_dir, "costmap_preview.jpg"))
    ortho = cv2.imread(os.path.join(out_dir, "ortho_preview.jpg"))
    out = []
    for img in (ortho, base):
        img = cv2.resize(img, (base.shape[1], base.shape[0]), interpolation=cv2.INTER_AREA)
        s = base.shape[1] / W
        poly = np.stack([c * s, r * s], 1).round().astype(np.int32)
        cv2.polylines(img, [poly], False, (255, 255, 255), max(3, int(6 * s)), cv2.LINE_AA)
        cv2.polylines(img, [poly], False, (255, 60, 0), max(2, int(3 * s)), cv2.LINE_AA)
        for (pr, pc), col in ((pts["start"], (0, 200, 0)), (pts["goal"], (0, 0, 230))):
            cv2.circle(img, (int(pc * s), int(pr * s)), max(6, int(12 * s)), col, -1, cv2.LINE_AA)
        out.append(img)
    cv2.imwrite(os.path.join(out_dir, "route_preview.jpg"), preview(np.hstack(out), 2400),
                [cv2.IMWRITE_JPEG_QUALITY, 90])
    log(f"  route {length:.0f} m, {len(way)} waypoints every 5 m; mean cost {stats['mean_cost']:.2f}, "
        f"{stats['cheap_share'] * 100:.0f}% of it on cheap ground (<= 0.2) -> route.geojson, route.csv")
    return stats
