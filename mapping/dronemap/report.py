"""report.html: the map at a glance, with the numbers that say whether to trust it, and what each file is for."""
import html
import json
import os
import shutil
import time

FILES = [
    ("report.html", "this page"),
    ("ortho.tif, ortho.png (+ .pgw/.prj)", "the orthophoto: the splat seen straight down, north up, GeoTIFF in EPSG:4326 (QGIS)"),
    ("height.tif", "height of the surface (treetops, roofs), metres above the drone's take-off point"),
    ("classes.tif, classes.png, classes.json", "SAM 3.1's classes (value k = label k-1 in classes.json, 0 = none)"),
    ("risk.tif", "SAM's risk per cell, the UGV's scale: 0 ideal road ... 1 never; 0.5 unlabelled"),
    ("costmap.png + costmap.yaml", "the cost map for Nav2's map_server (mode scale; origin in metres from the datum)"),
    ("costmap.tif", "the same cost, 0-1, as a GeoTIFF (NaN = never seen)"),
    ("layers/ground.tif, objects.tif, slope.tif, roughness.tif", "the cost map's geometry layers"),
    ("route.geojson, route.csv", "the UGV's route: GPS waypoints every 5 m (and metres east / north of the datum)"),
    ("3d/", "the map in 3D in a web browser (./map.sh --view): the splat, the drone's path, the route, the UGV live"),
    ("splat/splat.ply", "the 3D Gaussian splat (standard 3DGS .ply): open it in SuperSplat or another 3DGS viewer"),
    ("grid.json", "the grid: datum, corner, resolution, and its latitude / longitude"),
    ("work/", "intermediate files (frames, COLMAP database and models); delete it to save space"),
]


def _img(path, out, alt, width="100%"):
    if not os.path.exists(os.path.join(out, path)):
        return f"<p class=miss>{html.escape(alt)}: not made</p>"
    return f'<a href="{path}"><img src="{path}" alt="{html.escape(alt)}" style="width:{width}"></a>'


def _f(v, fmt="{:.2f}", none="-"):
    return none if v is None else fmt.format(v)


def write_report(r):
    out, st = r.out, r.state
    files_dir = os.path.join(out, "report_files")
    os.makedirs(files_dir, exist_ok=True)
    ex_dir = os.path.join(out, "work", "seg_examples")
    examples = []
    if os.path.isdir(ex_dir):
        for name in sorted(os.listdir(ex_dir))[:3]:
            shutil.copy(os.path.join(ex_dir, name), os.path.join(files_dir, name))
            examples.append(f"report_files/{name}")
    fr, sfm, sp = st.get("frames", {}), st.get("sfm", {}), st.get("splat", {})
    orth, seg, cm, pl = st.get("ortho", {}), st.get("segment", {}), st.get("costmap", {}), st.get("plan", {})
    geo = sfm.get("georegistration") or {}
    g = orth.get("grid", {})
    d = fr.get("datum", {})
    flight = fr.get("flight", {})
    hc = orth.get("height_check") or {}
    rows = [
        ("Flight", f"{html.escape(str(flight.get('name', '')))}: {flight.get('frames', '?')} video frames, "
                   f"{flight.get('video_s', '?')} s, highest {_f(flight.get('max_alt_m'), '{:.0f}')} m"),
        ("Datum (0, 0)", f"{d.get('lat', 0):.7f}, {d.get('lon', 0):.7f} ({html.escape(d.get('source', ''))})"),
        ("Images used", f"{fr.get('images', '?')}; {sfm.get('registered', '?')} placed by COLMAP "
                        f"({html.escape(str(sfm.get('mapper', '')))})"),
        ("On the GPS", f"median {_f(geo.get('median_error_h_m'))} m sideways, {_f(geo.get('median_error_v_m'))} m in "
                       f"height (90 % within {_f(geo.get('p90_error_h_m'))} m)" if geo else "no GPS: not in metres"),
        ("Camera", f"{_f(sfm.get('hfov_deg'), '{:.1f}')} degrees horizontal field of view (found by COLMAP)"),
        ("Splat", f"{sp.get('gaussians', 0):,} Gaussians, {_f(sp.get('psnr'), '{:.1f}')} dB PSNR, trained in "
                  f"{_f((sp.get('train_seconds') or 0) / 60, '{:.1f}')} min"),
        ("Map", f"{_f(g.get('x_max', 0) - g.get('x_min', 0), '{:.0f}')} x {_f(g.get('y_max', 0) - g.get('y_min', 0), '{:.0f}')} m at "
                f"{_f(g.get('res'), '{:.2f}')} m per pixel; {_f((orth.get('coverage') or 0) * 100, '{:.0f}')} % seen"),
        ("Heights", f"from dense stereo on {_f((orth.get('heights_from_stereo') or 0) * 100, '{:.0f}')} % of the "
                    f"ground (the splat's elsewhere); against COLMAP's points: median {_f(hc.get('median_abs_m'))} m, "
                    f"90 % within {_f(hc.get('p90_abs_m'))} m"),
        ("Cost map", f"{_f((cm.get('cheap_share') or 0) * 100, '{:.0f}')} % cheap, "
                     f"{_f((cm.get('lethal_share') or 0) * 100, '{:.0f}')} % obstacles, cells of {_f(cm.get('res'))} m"
                     if cm else "-"),
        ("Route", ("not planned: " + html.escape(pl["failed"])) if pl.get("failed") else
                  f"{_f(pl.get('length_m'), '{:.0f}')} m, {pl.get('waypoints', '?')} waypoints, "
                  f"{_f((pl.get('cheap_share') or 0) * 100, '{:.0f}')} % on cheap ground" if pl else "-"),
    ]
    timing = " · ".join(f"{k} {st[k].get('seconds', 0):.0f} s" for k in
                        ("frames", "sfm", "dense", "splat", "ortho", "segment", "costmap", "plan", "viewer") if k in st)
    vw = st.get("viewer", {})
    view_cmd = f'./map.sh --view "{os.environ.get("DRONEMAP_HOST_OUT", out)}"' 
    legend = ""
    for lab in (seg.get("labels") or []):
        c = lab["color"]
        legend += (f'<span class=chip><i style="background:rgb({c[0]},{c[1]},{c[2]})"></i>{html.escape(lab["label"])} '
                   f'<small>risk {lab["risk"]:.2f} · {lab["share"] * 100:.0f}%</small></span>')
    files = "".join(f"<tr><td><code>{html.escape(a)}</code></td><td>{html.escape(b)}</td></tr>" for a, b in FILES)
    table = "".join(f"<tr><th>{a}</th><td>{b}</td></tr>" for a, b in rows)
    ex_html = "".join(f'<a href="{p}"><img src="{p}" style="width:32%"></a> ' for p in examples)
    page = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>Map: {html.escape(str(flight.get('name', '')))}</title>
<style>
body{{font:15px/1.5 system-ui,sans-serif;margin:0;background:#111;color:#ddd}} main{{max-width:1200px;margin:auto;padding:24px}}
h1{{font-size:22px}} h2{{font-size:17px;margin-top:32px;border-bottom:1px solid #333;padding-bottom:4px}}
table{{border-collapse:collapse;width:100%}} th,td{{text-align:left;padding:5px 10px;border-bottom:1px solid #2a2a2a;vertical-align:top}}
th{{color:#999;font-weight:500;width:160px}} img{{border-radius:6px;background:#222}} .two{{display:grid;grid-template-columns:1fr 1fr;gap:12px}}
.chip{{display:inline-block;margin:3px 10px 3px 0}} .chip i{{display:inline-block;width:12px;height:12px;border-radius:3px;margin-right:6px;vertical-align:-1px}}
small{{color:#888}} code{{color:#9cf}} .miss{{color:#a66}}
</style></head><body><main>
<h1>Map from {html.escape(str(flight.get('name', '')))}</h1>
<p><small>{time.strftime('%Y-%m-%d %H:%M')} · {timing}</small></p>
<table>{table}</table>
<h2>In 3D</h2>
<p>The Gaussian splat ({vw.get('splats', 0):,} Gaussians) with the drone's path (orange) and the UGV's route (green), and the UGV
itself live over rosbridge: its GPS, odometry and LiDAR points. A browser cannot open it from disk; in a terminal:<br>
<code>cd mapping &amp;&amp; {html.escape(view_cmd)}</code> &nbsp;<small>(then open the address it prints; <code>--lan</code> for other
computers and phones)</small></p>
{_img('3d_preview.jpg', out, '3D view')}
<h2>Orthophoto and height</h2><div class=two>{_img('ortho_preview.jpg', out, 'orthophoto')}{_img('height_preview.jpg', out, 'height map')}</div>
<h2>What the ground is (SAM 3.1, voted from the drone's frames)</h2><p>{legend or '<small>no classes</small>'}</p>
{_img('classes_preview.jpg', out, 'classes')}
<p><small>SAM on three of the frames, before the vote:</small></p>{ex_html}
<h2>Cost map for the UGV</h2><p><small>green cheap → yellow → red costly; black = obstacle (grown by the UGV's radius); gray = never seen</small></p>
{_img('costmap_preview.jpg', out, 'cost map')}
<h2>Route</h2><p><small>green dot = start, red dot = goal; on the orthophoto and on the cost map</small></p>{_img('route_preview.jpg', out, 'route')}
<h2>Files</h2><table>{files}</table>
<h2>Using it on the UGV</h2>
<p><code>route.csv</code> / <code>route.geojson</code> are GPS waypoints: the UGV's missions take GPS points. <code>costmap.yaml</code> loads in
Nav2's <code>map_server</code> as a static map, in metres east / north of the datum above (the same equirectangular metres as the UGV's
<code>ugv_mission/geo.py</code>); when the UGV's <code>map</code> frame is rotated or shifted from that (navsat_transform), a static transform
joins them. The map is a snapshot: the UGV still needs its own obstacle detection, and it knows nothing under the trees.</p>
</main></body></html>"""
    with open(os.path.join(out, "report.html"), "w") as fh:
        fh.write(page)
    summary = {"datum": d, "grid": g, "georegistration": geo, "route": pl, "costmap": cm,
               "classes": seg.get("labels"), "files": {a: b for a, b in FILES}}
    with open(os.path.join(out, "map.json"), "w") as fh:
        json.dump(summary, fh, indent=1, default=float)
    r.log(f"  report.html, map.json")
    return {}
