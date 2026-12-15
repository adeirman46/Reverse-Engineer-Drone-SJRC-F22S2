// The drone's map in 3D (dronemap's 3d/ folder, served by ./map.sh --view): the Gaussian splat (Spark on three.js),
// the drone's path, the UGV's route, and the UGV live over rosbridge: its GPS fix, FAST-LIO2 odometry and LiDAR
// points, joined to the map by an offset (x, y, z, yaw) that the GPS sets by itself or the operator adjusts.
//
// Frames. scene.json and the map are in metres east (x), north (y) and up (z) of the datum (z = metres above the
// drone's take-off point), the same equirectangular metres as the UGV's missions. Here everything is drawn relative
// to scene.origin (the splat file is stored that way). The UGV's odometry and point cloud are in its own frame
// (FAST-LIO2's camera_init: where the LiDAR started); offset maps that frame onto the map's.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { SparkRenderer, SplatMesh } from "@sparkjsdev/spark";

const $ = (s) => document.querySelector(s);
const R_EARTH = 6371008.8;
const store = {
  get(k, d) { try { const v = localStorage.getItem("dronemap3d." + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } },
  set(k, v) { try { localStorage.setItem("dronemap3d." + k, JSON.stringify(v)); } catch (e) { /* private mode */ } },
};

function fail(msg) {
  $("#l-title").textContent = "The 3D view cannot open";
  $("#l-text").textContent = msg;
  $("#l-bar").style.width = "0";
}

if (location.protocol === "file:") {
  fail("A browser does not let a page from disk read the splat next to it. In a terminal: cd mapping && ./map.sh --view, then open the address it prints.");
  throw new Error("file://");
}

const S = await fetch("scene.json").then((r) => r.json()).catch((e) => { fail("scene.json: " + e); throw e; });
const O = new THREE.Vector3(...S.origin);
const UP = new THREE.Vector3(...S.up).normalize();
const KEY = "map:" + S.name;
const cfg = Object.assign({
  url: S.ugv.rosbridge, gps: S.ugv.gps, odom: S.ugv.odom, cloud: S.ugv.cloud, auto: true, lidarH: 1.0,
  psize: 2, pmax: 300000, layers: { splat: true, path: true, route: true, ugv: true },
}, store.get(KEY, {}));
const off = Object.assign({ x: 0, y: 0, z: 0, yaw: 0 }, store.get(KEY + ".offset", {}));
const save = () => { store.set(KEY, cfg); store.set(KEY + ".offset", off); };

$("#t-name").textContent = S.name;
$("#t-frame").textContent = S.datum
  ? `Datum ${S.datum.lat.toFixed(7)}, ${S.datum.lon.toFixed(7)} · x east, y north, z up (m above take-off) · ${S.splat.count.toLocaleString()} splats`
  : `No GPS in this flight: shape only, not in metres · ${S.splat.count.toLocaleString()} splats`;

// ---------------- three.js + Spark ----------------
const renderer = new THREE.WebGLRenderer({ antialias: false });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.setClearColor(0x111216);
$("#view").appendChild(renderer.domElement);
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(50, innerWidth / innerHeight, 0.1, 50000);
camera.up.copy(UP);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.12;
controls.zoomToCursor = true;
controls.screenSpacePanning = false;  // right-drag moves over the ground
controls.maxPolarAngle = Math.PI * 0.495;
const spark = new SparkRenderer({ renderer });
scene.add(spark);

const box = new THREE.Box3(new THREE.Vector3(...S.box.min).sub(O), new THREE.Vector3(...S.box.max).sub(O));
const W = (p) => new THREE.Vector3(p[0] - O.x, p[1] - O.y, p[2] - O.z);  // map metres -> drawn here

function fit(top) {
  const size = box.getSize(new THREE.Vector3()), c = box.getCenter(new THREE.Vector3());
  const k = Math.abs(UP.z) > 0.9 ? 2 : (Math.abs(UP.y) > 0.9 ? 1 : 0);
  c.setComponent(k, 0);  // the ground (origin's height)
  const span = Math.max(...[0, 1, 2].filter((i) => i !== k).map((i) => size.getComponent(i)));
  const dist = 0.62 * span / Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / Math.min(1, camera.aspect);
  let dir;
  if (top) dir = UP.clone().add(new THREE.Vector3(0, -0.001, 0)).normalize();
  else {
    const a = THREE.MathUtils.degToRad(200), e = THREE.MathUtils.degToRad(38);
    dir = k === 2 ? new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.cos(a) * Math.cos(e), Math.sin(e)) : UP.clone();
  }
  controls.target.copy(c);
  camera.position.copy(c).addScaledVector(dir, dist);
  camera.near = Math.max(0.05, dist / 2000);
  camera.updateProjectionMatrix();
}
fit(false);

const splat = new SplatMesh({
  url: S.splat.file,
  onProgress: (ev) => {
    const total = ev.total || S.splat.bytes;
    $("#l-bar").style.width = Math.min(100, (100 * ev.loaded) / total).toFixed(0) + "%";
    $("#l-text").textContent = `${(ev.loaded / 1e6).toFixed(0)} of ${(total / 1e6).toFixed(0)} MB`;
  },
  onLoad: () => { $("#loading").classList.add("hide"); },
});
scene.add(splat);
splat.initialized?.then?.(() => $("#loading").classList.add("hide")).catch((e) => fail("The splat: " + e));

function line(points, color, width) {
  const g = new THREE.BufferGeometry().setFromPoints(points);
  const l = new THREE.Line(g, new THREE.LineBasicMaterial({ color, linewidth: width || 1, depthTest: false, transparent: true, opacity: 0.95 }));
  l.renderOrder = 8;  // over the UGV's point cloud (5)
  return l;
}
function ball(p, color, r) {
  const m = new THREE.Mesh(new THREE.SphereGeometry(r, 16, 12), new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true }));
  m.position.copy(p);
  m.renderOrder = 10;
  return m;
}
const layers = { splat, path: new THREE.Group(), route: new THREE.Group(), ugv: new THREE.Group() };
if (S.drone_path.length > 1) {
  layers.path.add(line(S.drone_path.map(W), 0xffb020));
  const sz = Math.max(0.5, box.getSize(new THREE.Vector3()).length() / 400);
  layers.path.add(ball(W(S.drone_path[0]), 0xffb020, sz));
}
if (S.route.length > 1) {
  const pts = S.route.map((p) => W([p[0], p[1], p[2] + 0.4]));
  layers.route.add(line(pts, 0x2ee6a6));
  const sz = Math.max(0.6, box.getSize(new THREE.Vector3()).length() / 300);
  layers.route.add(ball(pts[0], 0x2ee6a6, sz));
  layers.route.add(ball(pts[pts.length - 1], 0xff5a5a, sz));
}
for (const k of ["path", "route", "ugv"]) scene.add(layers[k]);
document.querySelectorAll("[data-layer]").forEach((el) => {
  const k = el.dataset.layer;
  el.checked = cfg.layers[k] !== false;
  layers[k].visible = el.checked;
  el.onchange = () => { layers[k].visible = el.checked; cfg.layers[k] = el.checked; save(); };
});

// ---------------- the ground: heights every metre (ortho stage), for picking and the UGV's height ----------------
const G = S.ground && (() => {
  const b = Uint8Array.from(atob(S.ground.z_dm_int16_b64), (c) => c.charCodeAt(0));
  return Object.assign({}, S.ground, { z: new Int16Array(b.buffer) });
})();
function groundZ(x, y) {  // map metres -> metres, or NaN where the drone did not see the ground
  if (!G) return NaN;
  const c = Math.floor((x - G.x_min) / G.res), r = Math.floor((G.y_max - y) / G.res);
  if (c < 0 || r < 0 || c >= G.w || r >= G.h) return NaN;
  const v = G.z[r * G.w + c];
  return v === -32768 ? NaN : v / 10;
}
function enuToLl(x, y) {
  const k = R_EARTH * Math.cos((S.datum.lat * Math.PI) / 180);
  return [S.datum.lat + (y / R_EARTH) * 180 / Math.PI, S.datum.lon + (x / k) * 180 / Math.PI];
}
function llToEnu(lat, lon) {
  const k = R_EARTH * Math.cos((S.datum.lat * Math.PI) / 180);
  return [((lon - S.datum.lon) * Math.PI / 180) * k, ((lat - S.datum.lat) * Math.PI / 180) * R_EARTH];
}

// Double-click: the ground under the cursor (the height map, else the take-off height) becomes the centre.
const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
renderer.domElement.addEventListener("dblclick", (ev) => {
  ndc.set((ev.clientX / innerWidth) * 2 - 1, -(ev.clientY / innerHeight) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const o = ray.ray.origin, d = ray.ray.direction;
  let hit = null;
  const step = G ? Math.max(0.25, G.res / 2) : 1, far = camera.position.distanceTo(controls.target) * 6 + 500;
  for (let t = 0; t < far && G && Math.abs(UP.z) > 0.9; t += step) {
    const p = o.clone().addScaledVector(d, t), z = groundZ(p.x + O.x, p.y + O.y);
    if (Number.isFinite(z) && p.z + O.z <= z) { hit = p; break; }
  }
  if (!hit) {
    const plane = new THREE.Plane(UP, 0), q = new THREE.Vector3();
    if (ray.ray.intersectPlane(plane, q)) hit = q;
  }
  if (!hit) return;
  controls.target.copy(hit);
  const m = [hit.x + O.x, hit.y + O.y, hit.z + O.z];
  let txt = `x ${m[0].toFixed(1)}  y ${m[1].toFixed(1)}  z ${m[2].toFixed(1)} m`;
  if (S.datum) {
    const ll = enuToLl(m[0], m[1]), s = `${ll[0].toFixed(7)},${ll[1].toFixed(7)}`;
    txt = `${s}   (${txt})`;
    navigator.clipboard?.writeText(s).then(() => { $("#p-text").textContent = txt + " · copied"; }).catch(() => {});
  }
  $("#p-text").textContent = txt;
});

// ---------------- the UGV over rosbridge ----------------
class Rosbridge {
  constructor() { this.subs = new Map(); this.ws = null; this.url = ""; this.want = false; this.onstate = () => {}; }
  connect(url) {
    this.url = url; this.want = true; this._open();
  }
  close() { this.want = false; if (this.ws) this.ws.close(); this.ws = null; this.onstate("off"); }
  _open() {
    if (!this.want) return;
    let ws;
    try { ws = new WebSocket(this.url); } catch (e) { this.onstate("bad", String(e)); return; }
    this.ws = ws;
    this.onstate("warn", "connecting…");
    ws.onopen = () => { this.onstate("ok", "connected"); for (const [t, s] of this.subs) this._sub(t, s); };
    ws.onclose = () => { if (this.ws === ws) { this.ws = null; if (this.want) { this.onstate("bad", "no connection: retrying"); setTimeout(() => this._open(), 3000); } } };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      let m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      if (m.op === "publish") { const s = this.subs.get(m.topic); if (s) s.cb(m.msg); }
    };
  }
  subscribe(topic, type, cb, throttle) {
    const s = { type, cb, throttle: throttle || 0 };
    this.unsubscribe(topic);
    this.subs.set(topic, s);
    this._sub(topic, s);
  }
  unsubscribe(topic) {
    if (this.subs.delete(topic) && this.ws && this.ws.readyState === 1) this.ws.send(JSON.stringify({ op: "unsubscribe", id: "3d:" + topic, topic }));
  }
  _sub(topic, s) {
    if (this.ws && this.ws.readyState === 1) {
      this.ws.send(JSON.stringify({ op: "subscribe", id: "3d:" + topic, topic, type: s.type, throttle_rate: s.throttle, queue_length: 1 }));
    }
  }
}

const U = { odomN: 0, cloudN: 0, gpsN: 0, pose: null, poseAt: 0, gps: null, gpsAt: 0, childFrame: "", odomFrame: "", pairs: [], follow: false };
const robot = new THREE.Group();
{
  // transparent: three.js draws transparent things (the splat, the cloud) after opaque ones, whatever renderOrder says
  const body = new THREE.Mesh(new THREE.ConeGeometry(0.9, 2.6, 4), new THREE.MeshBasicMaterial({ color: 0x33c4ff, depthTest: false, transparent: true }));
  body.rotation.z = -Math.PI / 2;  // the cone points +x: the UGV's forward
  body.scale.set(1, 1, 0.35);
  body.renderOrder = 12;
  const ring = new THREE.Mesh(new THREE.RingGeometry(2.2, 2.6, 40), new THREE.MeshBasicMaterial({ color: 0x33c4ff, side: THREE.DoubleSide, depthTest: false, transparent: true, opacity: 0.7 }));
  ring.renderOrder = 11;
  robot.add(body, ring);
  robot.visible = false;
}
const trailMax = 20000, trailPos = new Float32Array(trailMax * 3);
const trailGeom = new THREE.BufferGeometry();
trailGeom.setAttribute("position", new THREE.BufferAttribute(trailPos, 3));
trailGeom.setDrawRange(0, 0);
const trail = new THREE.Line(trailGeom, new THREE.LineBasicMaterial({ color: 0x33c4ff, depthTest: false, transparent: true }));
trail.renderOrder = 11;  // over the point cloud
let trailN = 0;
let cloudMax = cfg.pmax, cloudPos = new Float32Array(cloudMax * 3), cloudCol = new Float32Array(cloudMax * 3), cloudN = 0, cloudHead = 0;
const cloudGeom = new THREE.BufferGeometry();
function cloudBuffers() {
  cloudGeom.setAttribute("position", new THREE.BufferAttribute(cloudPos, 3).setUsage(THREE.DynamicDrawUsage));
  cloudGeom.setAttribute("color", new THREE.BufferAttribute(cloudCol, 3).setUsage(THREE.DynamicDrawUsage));
  cloudGeom.setDrawRange(0, cloudN);
}
cloudBuffers();
const cloudMat = new THREE.PointsMaterial({ size: cfg.psize, sizeAttenuation: false, vertexColors: true, transparent: true, opacity: 0.85 });
const cloud = new THREE.Points(cloudGeom, cloudMat);
cloud.frustumCulled = false;
cloud.renderOrder = 5;
layers.ugv.add(trail, cloud, robot);

const rb = new Rosbridge();
rb.onstate = (cls, text) => {
  $("#u-dot").className = "dot " + (cls === "off" ? "" : cls);
  $("#u-state").textContent = cls === "off" ? "not connected" : text;
  $("#u-connect").textContent = rb.want ? "Disconnect" : "Connect";
};

// odometry frame -> map metres (the offset), then -> drawn here
function toMap(x, y, z) {
  const c = Math.cos(THREE.MathUtils.degToRad(off.yaw)), s = Math.sin(THREE.MathUtils.degToRad(off.yaw));
  return [c * x - s * y + off.x, s * x + c * y + off.y, z + off.z];
}
function yawOf(q) { return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); }

// Auto offset: pairs of (odometry position, GPS position on the map) as the UGV drives; once it has moved 5 m,
// the rotation and shift that best join them (2D Kabsch); before that only the shift.
function autoOffset() {
  const P = U.pairs;
  if (!cfg.auto || !P.length) return;
  const last = P[P.length - 1];
  const span = Math.max(...P.map((p) => Math.hypot(p.o[0] - P[0].o[0], p.o[1] - P[0].o[1])));
  if (P.length >= 3 && span >= 5) {
    let mo = [0, 0], mg = [0, 0];
    for (const p of P) { mo[0] += p.o[0]; mo[1] += p.o[1]; mg[0] += p.g[0]; mg[1] += p.g[1]; }
    mo = mo.map((v) => v / P.length); mg = mg.map((v) => v / P.length);
    let sxx = 0, sxy = 0;
    for (const p of P) {
      const ax = p.o[0] - mo[0], ay = p.o[1] - mo[1], bx = p.g[0] - mg[0], by = p.g[1] - mg[1];
      sxx += ax * bx + ay * by; sxy += ax * by - ay * bx;
    }
    const th = Math.atan2(sxy, sxx);
    off.yaw = THREE.MathUtils.radToDeg(th);
    off.x = mg[0] - (Math.cos(th) * mo[0] - Math.sin(th) * mo[1]);
    off.y = mg[1] - (Math.sin(th) * mo[0] + Math.cos(th) * mo[1]);
  } else {
    const c = Math.cos(THREE.MathUtils.degToRad(off.yaw)), s = Math.sin(THREE.MathUtils.degToRad(off.yaw));
    off.x = last.g[0] - (c * last.o[0] - s * last.o[1]);
    off.y = last.g[1] - (s * last.o[0] + c * last.o[1]);
  }
  const gz = groundZ(last.g[0], last.g[1]);
  off.z = (Number.isFinite(gz) ? gz : S.ground_z) + cfg.lidarH - last.o[2];
  showOffset();
}

function onOdom(m) {
  U.odomN++;
  const p = m.pose.pose.position, q = m.pose.pose.orientation;
  U.pose = { x: p.x, y: p.y, z: p.z, q, yaw: yawOf(q) };
  U.poseAt = performance.now();
  U.odomFrame = m.header.frame_id; U.childFrame = m.child_frame_id;
}
function onGps(m) {
  if (!S.datum || !m || m.status?.status < 0 || !Number.isFinite(m.latitude)) return;
  U.gpsN++;
  const [x, y] = llToEnu(m.latitude, m.longitude);
  U.gps = [x, y]; U.gpsAt = performance.now();
  if (U.pose && performance.now() - U.poseAt < 500) {
    const o = [U.pose.x, U.pose.y, U.pose.z], last = U.pairs[U.pairs.length - 1];
    if (!last || Math.hypot(o[0] - last.o[0], o[1] - last.o[1]) >= 0.5) {
      U.pairs.push({ o, g: [x, y] });
      if (U.pairs.length > 300) U.pairs.shift();
    }
    autoOffset();
  }
}
function decodeBytes(d) {
  if (typeof d === "string") return Uint8Array.from(atob(d), (c) => c.charCodeAt(0));
  return Uint8Array.from(d || []);
}
const turbo = (t) => {  // height above the map's ground -> colour: blue ground, green bushes, red trees and roofs
  t = Math.min(1, Math.max(0, t));
  return [Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 3))), Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 2))), Math.min(1, Math.max(0, 1.5 - Math.abs(4 * t - 1)))];
};
function onCloud(m) {
  U.cloudN++;
  const f = {};
  for (const fd of m.fields) f[fd.name] = fd;
  if (!f.x || !f.y || !f.z || f.x.datatype !== 7) return;  // float32 x, y, z
  const data = decodeBytes(m.data), dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
  const step = m.point_step, n = Math.floor(data.byteLength / step), le = !m.is_bigendian;
  const body = U.pose && (m.header.frame_id === U.childFrame || /body|base_link|livox|lidar/i.test(m.header.frame_id)) && m.header.frame_id !== U.odomFrame;
  const keep = Math.max(1, Math.ceil(n / 30000));  // at most 30 000 points from one message
  const ps = U.pose, q = ps && new THREE.Quaternion(ps.q.x, ps.q.y, ps.q.z, ps.q.w), v = new THREE.Vector3();
  const head0 = cloudHead;
  for (let i = 0; i < n; i += keep) {
    const b = i * step;
    let x = dv.getFloat32(b + f.x.offset, le), y = dv.getFloat32(b + f.y.offset, le), z = dv.getFloat32(b + f.z.offset, le);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    if (body) { v.set(x, y, z).applyQuaternion(q); x = v.x + ps.x; y = v.y + ps.y; z = v.z + ps.z; }
    const mp = toMap(x, y, z), j = cloudHead * 3;
    cloudPos[j] = mp[0] - O.x; cloudPos[j + 1] = mp[1] - O.y; cloudPos[j + 2] = mp[2] - O.z;
    const gz = groundZ(mp[0], mp[1]);
    const c = turbo((mp[2] - (Number.isFinite(gz) ? gz : S.ground_z) + 0.5) / 8);
    cloudCol[j] = c[0]; cloudCol[j + 1] = c[1]; cloudCol[j + 2] = c[2];
    cloudHead = (cloudHead + 1) % cloudMax;
    cloudN = Math.min(cloudMax, cloudN + 1);
  }
  // only the new points go to the GPU (the ring buffer may have wrapped: two ranges)
  const ranges = cloudHead >= head0 ? [[head0, cloudHead - head0]] : [[head0, cloudMax - head0], [0, cloudHead]];
  for (const name of ["position", "color"]) {
    const at = cloudGeom.attributes[name];
    at.clearUpdateRanges();
    for (const [a, n] of ranges) if (n > 0) at.addUpdateRange(a * 3, n * 3);
    at.needsUpdate = true;
  }
  cloudGeom.setDrawRange(0, cloudN);
}

function subscribeAll() {
  for (const t of [...rb.subs.keys()]) rb.unsubscribe(t);
  if (cfg.odom) rb.subscribe(cfg.odom, "nav_msgs/msg/Odometry", onOdom, 50);
  if (cfg.gps) rb.subscribe(cfg.gps, "sensor_msgs/msg/NavSatFix", onGps, 200);
  if (cfg.cloud) rb.subscribe(cfg.cloud, "sensor_msgs/msg/PointCloud2", onCloud, 400);
}

function updateRobot() {
  const now = performance.now();
  const fresh = U.pose && now - U.poseAt < 3000;
  if (!fresh) { robot.visible = false; return; }
  const mp = toMap(U.pose.x, U.pose.y, U.pose.z);
  robot.position.set(mp[0] - O.x, mp[1] - O.y, mp[2] - O.z - cfg.lidarH + 0.3);
  robot.rotation.set(0, 0, U.pose.yaw + THREE.MathUtils.degToRad(off.yaw));
  robot.scale.setScalar(Math.max(1, camera.position.distanceTo(robot.position) / 90));  // never smaller than a few pixels
  robot.visible = true;
  const j = trailN * 3, p = robot.position;
  if (!trailN || Math.hypot(p.x - trailPos[j - 3], p.y - trailPos[j - 2]) > 0.3) {
    if (trailN >= trailMax) { trailPos.copyWithin(0, 3); trailN--; }
    trailPos.set([p.x, p.y, p.z], trailN * 3);
    trailN++;
    trailGeom.attributes.position.needsUpdate = true;
    trailGeom.setDrawRange(0, trailN);
  }
  if (U.follow) {
    const d = p.clone().sub(controls.target);
    controls.target.add(d); camera.position.add(d);
  }
}

// ---------------- the UGV panel ----------------
const fields = { url: "#u-url", gps: "#u-gps", odom: "#u-odom", cloud: "#u-cloud" };
for (const [k, sel] of Object.entries(fields)) {
  $(sel).value = cfg[k] || "";
  $(sel).onchange = () => { cfg[k] = $(sel).value.trim(); save(); if (rb.want && k !== "url") subscribeAll(); };
}
$("#u-auto").checked = cfg.auto;
$("#u-auto").onchange = () => { cfg.auto = $("#u-auto").checked; save(); autoOffset(); };
$("#u-lidar-h").value = cfg.lidarH;
$("#u-lidar-h").onchange = () => { cfg.lidarH = +$("#u-lidar-h").value || 0; save(); autoOffset(); };
function showOffset() {
  $("#o-x").value = off.x.toFixed(2); $("#o-y").value = off.y.toFixed(2);
  $("#o-z").value = off.z.toFixed(2); $("#o-yaw").value = off.yaw.toFixed(1);
  save();
}
for (const k of ["x", "y", "z", "yaw"]) {
  $("#o-" + k).onchange = () => {  // typing an offset: the operator's, the GPS stops changing it
    off[k] = +$("#o-" + k).value || 0;
    cfg.auto = false; $("#u-auto").checked = false; save();
  };
}
showOffset();
$("#u-psize").value = cfg.psize;
$("#u-psize").oninput = () => { cfg.psize = +$("#u-psize").value; cloudMat.size = cfg.psize; save(); };
$("#u-pmax").value = cfg.pmax;
$("#u-pmax").onchange = () => {
  cfg.pmax = +$("#u-pmax").value; save();
  cloudMax = cfg.pmax; cloudPos = new Float32Array(cloudMax * 3); cloudCol = new Float32Array(cloudMax * 3);
  cloudN = cloudHead = 0; cloudBuffers();
};
$("#u-clear").onclick = () => { cloudN = cloudHead = 0; cloudGeom.setDrawRange(0, 0); trailN = 0; trailGeom.setDrawRange(0, 0); };
$("#u-hidecloud").onclick = () => { cloud.visible = !cloud.visible; $("#u-hidecloud").textContent = cloud.visible ? "Hide cloud" : "Show cloud"; };
$("#u-connect").onclick = () => {
  if (rb.want) { rb.close(); return; }
  const url = cfg.url.includes("://") ? cfg.url : `ws://${cfg.url}:9090`;
  if (/\/\/UGV:/.test(url)) { $("#u-state").textContent = "type the UGV's address first"; $("#u-url").focus(); return; }
  subscribeAll();
  rb.connect(url);
};
$("#u-toggle").onclick = () => { const b = $("#u-body"); b.hidden = !b.hidden; $("#u-toggle").textContent = b.hidden ? "▸" : "▾"; };
setInterval(() => {
  const gpsAge = U.gpsAt ? ((performance.now() - U.gpsAt) / 1000).toFixed(0) + " s ago" : "none";
  $("#u-stats").textContent = `Odometry msgs: ${U.odomN} · PointCloud msgs: ${U.cloudN} · pts: ${cloudN.toLocaleString()} · GPS fixes: ${U.gpsN} (${gpsAge})` +
    (U.pose ? ` · odometry frame ${U.odomFrame || "?"}` : "");
}, 500);

// ---------------- buttons, keys, loop ----------------
$("#b-fit").onclick = () => fit(false);
$("#b-top").onclick = () => fit(true);
$("#b-follow").onclick = () => { U.follow = !U.follow; $("#b-follow").classList.toggle("on", U.follow); };
addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT") return;
  if (e.key === "f" || e.key === "F") fit(false);
  else if (e.key === "t" || e.key === "T") fit(true);
  else if (e.key === "u" || e.key === "U") $("#b-follow").click();
});
addEventListener("resize", () => {
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
});
renderer.setAnimationLoop(() => {
  controls.update();
  updateRobot();
  renderer.render(scene, camera);
});
window.dronemap3d = { scene, camera, controls, splat, U, off, cfg, fit };  // for the console and the tests
