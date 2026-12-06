// Apex 3D replay: draws one run exported by tools/export_viewer.py.
// World (x, y) in meters maps to three.js (x, 0, -y) with y up, so a yaw about +z in the
// simulator is a rotation about +y here.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const CONE_COLORS = { blue: 0x2a78d6, yellow: 0xeda100, orange: 0xeb6834, big_orange: 0xeb6834,
                      unknown: 0x8e8d88 };
const $ = (id) => document.getElementById(id);
const v3 = (x, y, h = 0) => new THREE.Vector3(x, h, -y);

// ---------------------------------------------------------------- scene
const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
$("view").appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xdfe5ea);
scene.fog = new THREE.Fog(0xdfe5ea, 120, 320);
const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 1000);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;
orbit.maxPolarAngle = Math.PI * 0.49;

scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f80, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(40, 80, 30);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
scene.add(sun, sun.target);

function resize() {
  renderer.setSize(window.innerWidth, window.innerHeight);
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
}
window.addEventListener("resize", resize);
resize();

// ---------------------------------------------------------------- helpers
function flatPoints(flat) {
  const pts = [];
  for (let i = 0; i + 1 < flat.length; i += 2) pts.push([flat[i], flat[i + 1]]);
  return pts;
}

// Last index i with times[i] <= t, or -1.
function lastAtOrBefore(times, t) {
  let lo = 0, hi = times.length - 1, best = -1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) { best = mid; lo = mid + 1; } else hi = mid - 1;
  }
  return best;
}

// A flat ribbon along a polyline, `width` meters wide, `h` above the ground.
function ribbon(points, width, h, closed) {
  const pts = closed ? [...points, points[0]] : points;
  const pos = [], idx = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(i - 1, 0)], b = pts[Math.min(i + 1, pts.length - 1)];
    let dx = b[0] - a[0], dy = b[1] - a[1];
    const n = Math.hypot(dx, dy) || 1;
    dx /= n; dy /= n;
    const [x, y] = pts[i], w = width / 2;
    pos.push(x - dy * w, h, -(y + dx * w), x + dy * w, h, -(y - dx * w));
    if (i > 0) { const k = 2 * i; idx.push(k - 2, k - 1, k, k - 1, k + 1, k); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

function lineGeometry(points, h) {
  return new THREE.BufferGeometry().setFromPoints(points.map(([x, y]) => v3(x, y, h)));
}

// ---------------------------------------------------------------- car
function makeCar() {
  const car = new THREE.Group();
  const paint = new THREE.MeshStandardMaterial({ color: 0xc8102e, roughness: 0.5, flatShading: true });
  const dark = new THREE.MeshStandardMaterial({ color: 0x1d1d1f, roughness: 0.8, flatShading: true });
  const add = (geo, mat, x, y, z) => {
    const m = new THREE.Mesh(geo, mat);
    m.position.set(x, y, z);
    m.castShadow = true;
    car.add(m);
    return m;
  };
  // Lengths along +x (forward); the pose is taken at the car's center.
  add(new THREE.BoxGeometry(1.9, 0.32, 0.62), paint, 0.0, 0.3, 0);         // monocoque
  const nose = add(new THREE.ConeGeometry(0.3, 0.9, 4), paint, 1.35, 0.27, 0);
  nose.rotation.z = -Math.PI / 2;
  nose.rotation.x = Math.PI / 4;
  add(new THREE.BoxGeometry(0.7, 0.28, 1.05), paint, -0.1, 0.28, 0);       // sidepods
  add(new THREE.BoxGeometry(0.35, 0.35, 0.45), dark, -0.25, 0.6, 0);        // cockpit / roll hoop
  add(new THREE.BoxGeometry(0.28, 0.05, 1.25), dark, 1.75, 0.12, 0);        // front wing
  add(new THREE.BoxGeometry(0.3, 0.05, 1.0), dark, -1.15, 0.95, 0);         // rear wing
  add(new THREE.BoxGeometry(0.05, 0.6, 0.05), dark, -1.1, 0.65, 0.3);
  add(new THREE.BoxGeometry(0.05, 0.6, 0.05), dark, -1.1, 0.65, -0.3);
  add(new THREE.CylinderGeometry(0.09, 0.09, 0.12, 8), dark, -0.35, 0.8, 0); // LiDAR / camera
  const wheel = new THREE.CylinderGeometry(0.23, 0.23, 0.2, 10);
  for (const [x, z] of [[0.8, 0.62], [0.8, -0.62], [-0.75, 0.62], [-0.75, -0.62]]) {
    const w = add(wheel, dark, x, 0.23, z);
    w.rotation.x = Math.PI / 2;
  }
  return car;
}

// ---------------------------------------------------------------- run
let run = null, layers = {}, state = { t: 0, playing: false, chase: true };
const car = makeCar();
scene.add(car);
const ghost = new THREE.Mesh(new THREE.TorusGeometry(0.5, 0.05, 6, 24),
                             new THREE.MeshBasicMaterial({ color: 0x6a1b9a }));
ghost.rotation.x = Math.PI / 2;
const ghostArrow = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.04, 0.06), ghost.material);
ghostArrow.position.x = 0.4;
const ghostGroup = new THREE.Group();
ghostGroup.add(ghost, ghostArrow);
ghostGroup.visible = false;
scene.add(ghostGroup);

function coneMesh(cones, colors, big) {
  // One instanced mesh per run: cones are drawn in their physical colors.
  const count = cones.length / 3;
  const geo = new THREE.ConeGeometry(1, 1, 10);
  geo.translate(0, 0.5, 0);
  const mesh = new THREE.InstancedMesh(geo, new THREE.MeshStandardMaterial({ roughness: 0.6, flatShading: true }), count);
  const m = new THREE.Matrix4(), c = new THREE.Color();
  for (let i = 0; i < count; i++) {
    const name = colors[cones[3 * i + 2]];
    const isBig = name === "big_orange";
    const r = isBig ? 0.142 : 0.114, h = isBig ? 0.505 : 0.325;
    m.makeScale(r * 1.6, h, r * 1.6).setPosition(cones[3 * i], 0, -cones[3 * i + 1]);
    mesh.setMatrixAt(i, m);
    mesh.setColorAt(i, c.setHex(CONE_COLORS[name] ?? CONE_COLORS.unknown));
  }
  mesh.castShadow = true;
  return mesh;
}

function build(data) {
  run = data;
  for (const obj of Object.values(layers)) scene.remove(obj);
  layers = {};
  const F = data.frames;
  const cones = data.track.cones;

  // Ground sized to the track.
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (let i = 0; i < cones.length; i += 3) {
    minX = Math.min(minX, cones[i]); maxX = Math.max(maxX, cones[i]);
    minY = Math.min(minY, cones[i + 1]); maxY = Math.max(maxY, cones[i + 1]);
  }
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const span = Math.max(maxX - minX, maxY - minY);
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(span * 3, span * 3),
                                new THREE.MeshStandardMaterial({ color: 0x9a9c98, roughness: 1 }));
  ground.rotation.x = -Math.PI / 2;
  ground.position.set(cx, 0, -cy);
  ground.receiveShadow = true;
  const grid = new THREE.GridHelper(span * 3, Math.round(span * 3 / 5), 0x8a8c88, 0x8f918d);
  grid.position.set(cx, 0.002, -cy);
  const world = new THREE.Group();
  world.add(ground, grid);
  layers.world = world;
  sun.position.set(cx + 40, 80, -cy + 30);
  sun.target.position.set(cx, 0, -cy);
  const s = sun.shadow.camera;
  s.left = s.bottom = -span * 0.7; s.right = s.top = span * 0.7; s.far = 300;
  s.updateProjectionMatrix();

  // Track: true cones, centerline (faint), timing line.
  const trueCones = new THREE.Group();
  trueCones.add(coneMesh(cones, data.colors));
  const tl = data.track.timing_line;
  const timing = new THREE.Mesh(ribbon(tl, 0.3, 0.01, false),
                                new THREE.MeshBasicMaterial({ color: 0xffffff }));
  trueCones.add(timing);
  layers.trueCones = trueCones;

  // The car's map: flat discs in cone colors, rebuilt when the snapshot changes.
  const maxMap = Math.max(1, ...data.maps.map((m) => m.cones.length / 3));
  const disc = new THREE.CylinderGeometry(0.32, 0.32, 0.03, 16);
  const mapMesh = new THREE.InstancedMesh(disc, new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.85 }), maxMap);
  mapMesh.count = 0;
  layers.mapCones = mapMesh;
  run.mapTimes = data.maps.map((m) => m.t);
  run.shownMap = -2;

  // Raceline: the closed reference the car races (the last closed one recorded).
  const closed = data.references.filter((r) => r.closed);
  const racing = closed.length ? closed[closed.length - 1] : null;
  const raceline = new THREE.Group();
  if (racing) {
    raceline.add(new THREE.Mesh(ribbon(flatPoints(racing.points), 0.35, 0.015, true),
                                new THREE.MeshBasicMaterial({ color: 0x1baf7a, side: THREE.DoubleSide })));
    run.racelineTime = closed[0].t;
  } else run.racelineTime = Infinity;
  layers.raceline = raceline;

  // The reference being tracked right now (exploration path on lap 1).
  const reference = new THREE.Line(new THREE.BufferGeometry(),
                                   new THREE.LineBasicMaterial({ color: 0x0b6e4f }));
  layers.reference = reference;
  run.refTimes = data.references.map((r) => r.t);
  run.shownRef = -2;

  // Trail of the true path, revealed up to now.
  const trailPts = F.t.map((_, i) => [F.x[i], F.y[i]]);
  const trail = new THREE.Line(lineGeometry(trailPts, 0.03),
                               new THREE.LineBasicMaterial({ color: 0x2a78d6, transparent: true, opacity: 0.7 }));
  layers.trail = trail;

  // LiDAR scans: an index in the JSON, the points in a sidecar fetched when the layer is on.
  const lidar = new THREE.Points(new THREE.BufferGeometry(),
                                 new THREE.PointsMaterial({ size: 0.12, vertexColors: true }));
  layers.lidar = lidar;
  run.lidarState = data.lidar?.file && run.baseUrl ? "unloaded" : "none";
  $("lidarlabel").style.display = run.lidarState === "none" ? "none" : "";
  $("lidarcolor").style.display = $("lidarlabel").style.display;
  if (run.lidarState !== "none") {
    const kB = data.lidar.count.reduce((a, b) => a + b, 0) * 6 / 1e3;
    $("lidarlabel").title = `${data.lidar.t.length} scans, ${kB.toFixed(0)} kB, loaded when turned on`;
  }

  for (const [name, obj] of Object.entries(layers)) {
    scene.add(obj);
    const box = document.querySelector(`[data-layer=${name}]`);
    if (box) obj.visible = box.checked;
  }

  // Timeline and lap buttons.
  run.t0 = F.t[0];
  run.t1 = F.t[F.t.length - 1];
  $("scrub").max = Math.round((run.t1 - run.t0) * 20);
  $("runname").textContent = `${data.name} · ${data.track.name}`;
  const laps = $("laps");
  laps.innerHTML = "";
  data.lap_starts.slice(0, Math.max(data.laps.length, 1)).forEach((t, i) => {
    const b = document.createElement("button");
    b.textContent = `L${i + 1}`;
    b.title = data.laps[i] ? `lap ${i + 1}: ${data.laps[i].toFixed(2)} s` : `lap ${i + 1}`;
    b.onclick = () => seek(t - 0.5);
    laps.appendChild(b);
  });

  run.center = new THREE.Vector3(cx, 0, -cy);
  run.span = span;
  orbit.target.set(cx, 0, -cy);
  camera.position.set(cx, span * 0.8, -cy + span * 0.6);
  $("drop").classList.remove("show");
  buildStrategy(data);
  seek(run.t0);
}

// ---------------------------------------------------------------- race strategy panel
// docs/strategy.md, section 6.3. Shown only when the export has a `strategy` block and the
// per-frame powertrain columns; every widget reads the frame index the car pose uses.
const RULE_KW = 80;  // FS Rules 2026 EV 2.2.1: accumulator outlet power limit
const fmt = (v, d = 1) => (v == null || !Number.isFinite(v) ? "–" : v.toFixed(d));

// The plan in force for each lap: the first solve, overwritten by later replans from their lap.
function planByLap(S) {
  const rows = new Map();
  for (const r of S.plan ?? []) rows.set(r.lap, { ...r, replanned: false });
  for (const rp of S.replans ?? [])
    for (const r of rp.plan ?? []) if (r.lap >= rp.from_lap) rows.set(r.lap, { ...r, replanned: true });
  return rows;
}

function buildStrategy(data) {
  const F = data.frames, S = data.strategy;
  const on = !!S && Array.isArray(F.soc) && Array.isArray(F.t_front);
  $("strategy").classList.toggle("show", on);
  run.strat = null;
  if (!on) return;
  const win = S.t_window ?? [40, 90];
  const nums = (a) => a.filter((v) => v != null);
  const tMax = Math.max(win[1] + 10, ...nums(F.t_front), ...nums(F.t_rear));
  const tMin = Math.min(20, ...nums(F.t_front), ...nums(F.t_rear));
  run.strat = { win, tMin, tMax, floor: S.soc_floor ?? 0, plan: planByLap(S), shownLap: -2 };
  $("stratmode").textContent = `· ${S.mode}${S.scenario ? ` · ${S.scenario}` : ""}` +
    (S.budget_wh != null ? ` · budget ${fmt(S.budget_wh, 0)} Wh` : "");

  // Static gauge marks.
  const pct = (v, lo, hi) => `${(100 * Math.min(1, Math.max(0, (v - lo) / (hi - lo)))).toFixed(1)}%`;
  run.strat.pct = pct;
  $("g-soc").querySelector(".tick").style.left = pct(run.strat.floor, 0, 1);
  run.strat.pMax = RULE_KW * 1.1;
  $("g-pow").querySelector(".tick:not(.cap)").style.left = pct(RULE_KW, 0, run.strat.pMax);
  for (const id of ["g-tf", "g-tr"]) {
    const w = $(id).querySelector(".win");
    w.style.left = pct(win[0], tMin, tMax);
    w.style.width = `calc(${pct(win[1], tMin, tMax)} - ${pct(win[0], tMin, tMax)})`;
  }

  // Plan vs actual table: lap 1 is exploration (no plan), then one row per planned lap.
  const actual = new Map((S.actual ?? []).map((a) => [a.lap, a]));
  const laps = [...new Set([...actual.keys(), ...run.strat.plan.keys()])].sort((a, b) => a - b);
  const head = "<tr><th>lap</th><th title='grip factor'>grip</th><th title='power cap, kW'>cap</th>" +
    "<th>regen</th><th title='lap time predicted / actual, s'>time p/a</th>" +
    "<th title='meter energy predicted / actual, Wh'>Wh p/a</th>" +
    "<th title='hotter tyre at the line, predicted / actual, °C'>T p/a</th></tr>";
  const noStrategy = S.mode === "off" || run.strat.plan.size === 0;
  const rows = laps.map((lap) => {
    const p = run.strat.plan.get(lap), a = actual.get(lap);
    const pT = p?.pred_t_tyre_end ? Math.max(...p.pred_t_tyre_end) : null;
    const aT = a?.t_tyre_end ? Math.max(...a.t_tyre_end) : null;
    const hot = aT != null && (aT > win[1]);
    return `<tr data-lap="${lap}"><td>${lap}${p?.replanned ? "*" : ""}</td>` +
      `<td>${p ? fmt(p.grip_factor, 2) : noStrategy ? "–" : "expl."}</td><td>${p ? fmt(p.power_cap_kw, 0) : ""}</td>` +
      `<td>${p ? fmt(p.regen, 2) : ""}</td>` +
      `<td>${fmt(p?.pred_time, 2)} / ${fmt(a?.time, 2)}</td>` +
      `<td>${fmt(p?.pred_energy_wh, 1)} / ${fmt(a?.energy_wh, 1)}</td>` +
      `<td${hot ? " class='bad'" : ""}>${fmt(pT, 1)} / ${fmt(aT, 1)}</td></tr>`;
  });
  const sum = (xs, k) => xs.reduce((acc, x) => acc + (x?.[k] ?? 0), 0);
  const act = [...actual.values()];
  const foot = `<tr><td colspan="4" style="text-align:left">total` +
    `${S.replans?.length ? ` · ${S.replans.length} replans (*)` : ""}</td>` +
    `<td>${fmt(S.pred_total_time, 1)} / ${fmt(sum(act, "time"), 1)}</td>` +
    `<td>${fmt(S.pred_energy_wh, 0)} / ${fmt(sum(act, "energy_wh"), 0)}</td><td></td></tr>`;
  $("plantable").innerHTML = head + rows.join("") + foot;
  for (const tr of $("plantable").querySelectorAll("tr[data-lap]")) {
    const lap = Number(tr.dataset.lap);
    tr.style.cursor = "pointer";
    tr.onclick = () => { if (data.lap_starts[lap - 1] != null) seek(data.lap_starts[lap - 1]); };
  }
  drawStrip();
}

// The strip chart over the whole run, drawn once to an offscreen canvas; the cursor on top.
function drawStrip() {
  const c = $("strip"), dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = c.clientWidth || 356, h = c.clientHeight || 96;
  c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
  const off = document.createElement("canvas");
  off.width = c.width; off.height = c.height;
  const g = off.getContext("2d"), F = run.frames, st = run.strat;
  g.scale(dpr, dpr);
  g.fillStyle = "#fff"; g.fillRect(0, 0, w, h);
  const X = (t) => ((t - run.t0) / (run.t1 - run.t0 || 1)) * w;
  const YT = (T) => h - 4 - ((T - st.tMin) / (st.tMax - st.tMin)) * (h - 20);
  const YS = (s) => h - 4 - s * (h - 20);
  // Tyre window band and lap boundaries.
  g.fillStyle = "rgba(27,175,122,0.12)";
  g.fillRect(0, YT(st.win[1]), w, YT(st.win[0]) - YT(st.win[1]));
  g.strokeStyle = "#d4d3cf"; g.lineWidth = 1;
  for (const t of run.lap_starts) { g.beginPath(); g.moveTo(X(t), 0); g.lineTo(X(t), h); g.stroke(); }
  const series = (vals, Y, color, dash = []) => {
    g.strokeStyle = color; g.lineWidth = 1.5; g.setLineDash(dash); g.beginPath();
    let pen = false;
    const step = Math.max(1, Math.floor(F.t.length / (2 * w)));
    for (let i = 0; i < F.t.length; i += step) {
      if (vals[i] == null) { pen = false; continue; }
      if (pen) g.lineTo(X(F.t[i]), Y(vals[i])); else g.moveTo(X(F.t[i]), Y(vals[i]));
      pen = true;
    }
    g.stroke(); g.setLineDash([]);
  };
  series(F.soc, YS, "#1baf7a");
  series(F.t_front, YT, "#eb6834");
  series(F.t_rear, YT, "#c8102e");
  if (F.est_t_front) series(F.est_t_front, YT, "#eb6834", [3, 3]);
  g.fillStyle = "rgba(255,255,255,0.8)"; g.fillRect(0, 0, w, 14);
  g.fillStyle = "#52514e"; g.font = "10px system-ui";
  g.fillText(`SoC 0–100 %  ·  tyres ${st.tMin.toFixed(0)}–${st.tMax.toFixed(0)} °C (dashed: car's estimate)`, 4, 11);
  st.stripBg = off; st.stripW = w; st.dpr = dpr;
}

function updateStrategy(i, t) {
  const st = run.strat;
  if (!st || $("strategy").classList.contains("min")) return;
  const F = run.frames, pct = st.pct;
  const set = (id, frac, text, color) => {
    const fill = $(id).querySelector(".fill");
    fill.style.width = frac;
    if (color) fill.style.background = color;
    $(id).querySelector(".v").textContent = text;
  };
  const soc = F.soc[i], pkw = F.p_kw?.[i], cap = F.cap_kw?.[i];
  set("g-soc", pct(soc ?? 0, 0, 1), `${fmt(soc == null ? null : 100 * soc, 1)} % · ${fmt(F.e_wh?.[i], 0)} Wh`,
      soc != null && soc < st.floor ? "#c8102e" : null);
  set("g-pow", pct(Math.max(0, pkw ?? 0), 0, st.pMax),
      `${fmt(pkw, 1)} kW${cap != null ? ` / cap ${fmt(cap, 0)}` : ""}`,
      pkw < 0 ? "#2a78d6" : null);
  const capTick = $("g-pow").querySelector(".tick.cap");
  capTick.style.display = cap != null ? "" : "none";
  if (cap != null) capTick.style.left = pct(cap, 0, st.pMax);
  const tyreColor = (T) => (T < st.win[0] ? "#2a78d6" : T > st.win[1] ? "#c8102e" : "#1baf7a");
  for (const [id, T, grip] of [["g-tf", F.t_front[i], F.grip_front?.[i]],
                               ["g-tr", F.t_rear[i], F.grip_rear?.[i]]])
    set(id, pct(T ?? st.tMin, st.tMin, st.tMax), `${fmt(T, 1)} °C · ×${fmt(grip, 3)}`,
        T != null ? tyreColor(T) : null);
  const lap = F.lap_plan?.[i];
  const pv = F.plan_v?.[i];
  $("stratline").textContent = (st.plan.size === 0 ? "no strategy"
      : !lap ? "no plan (exploration)"
      : st.plan.has(lap) ? `following lap ${lap} plan` : `lap ${lap}: past the plan`) +
    (F.regen?.[i] != null ? ` · regen ${fmt(F.regen[i], 2)}` : "") +
    (pv != null ? ` · planned ${fmt(pv, 1)} m/s, actual ${fmt(F.speed[i], 1)} m/s` : "");

  // Current lap row (officials' lap from the timing line).
  const k = lastAtOrBefore(run.lap_starts, t) + 1;
  if (k !== st.shownLap) {
    st.shownLap = k;
    for (const tr of $("plantable").querySelectorAll("tr[data-lap]"))
      tr.classList.toggle("now", Number(tr.dataset.lap) === k);
  }
  const c = $("strip"), g = c.getContext("2d");
  if (!st.stripBg) return;
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.drawImage(st.stripBg, 0, 0);
  const x = ((t - run.t0) / (run.t1 - run.t0 || 1)) * c.width;
  g.fillStyle = "#0b0b0b"; g.fillRect(Math.round(x) - st.dpr, 0, 2 * st.dpr, c.height);
}

$("strip").onclick = (e) => {
  if (!run?.strat) return;
  const r = e.currentTarget.getBoundingClientRect();
  seek(run.t0 + ((e.clientX - r.left) / r.width) * (run.t1 - run.t0));
};
$("stratmin").onclick = () => {
  const min = $("strategy").classList.toggle("min");
  $("stratmin").textContent = min ? "+" : "–";
  if (run) update(0);
};
window.addEventListener("resize", () => { if (run?.strat) { drawStrip(); update(0); } });

// ---------------------------------------------------------------- per-frame update
function pose(t) {
  const F = run.frames;
  const i = Math.max(0, lastAtOrBefore(F.t, t));
  const j = Math.min(i + 1, F.t.length - 1);
  const u = j > i ? Math.min(1, Math.max(0, (t - F.t[i]) / (F.t[j] - F.t[i]))) : 0;
  let dyaw = F.yaw[j] - F.yaw[i];
  dyaw = Math.atan2(Math.sin(dyaw), Math.cos(dyaw));
  return {
    i,
    x: F.x[i] + u * (F.x[j] - F.x[i]),
    y: F.y[i] + u * (F.y[j] - F.y[i]),
    yaw: F.yaw[i] + u * dyaw,
    speed: F.speed[i] + u * (F.speed[j] - F.speed[i]),
    state: run.states[F.state[i]],
    est: [F.est[3 * i], F.est[3 * i + 1], F.est[3 * i + 2]],
  };
}

function showMap(t) {
  const k = lastAtOrBefore(run.mapTimes, t);
  if (k === run.shownMap) return;
  run.shownMap = k;
  const mesh = layers.mapCones;
  if (k < 0) { mesh.count = 0; $("mapsize").textContent = "map: empty"; return; }
  const cones = run.maps[k].cones, m = new THREE.Matrix4(), c = new THREE.Color();
  mesh.count = cones.length / 3;
  for (let i = 0; i < mesh.count; i++) {
    m.makeTranslation(cones[3 * i], 0.02, -cones[3 * i + 1]);
    mesh.setMatrixAt(i, m);
    mesh.setColorAt(i, c.setHex(CONE_COLORS[run.colors[cones[3 * i + 2]]] ?? CONE_COLORS.unknown));
  }
  mesh.instanceMatrix.needsUpdate = true;
  if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
  const frozen = k === run.maps.length - 1 && t >= run.racelineTime;
  $("mapsize").textContent = `map: ${mesh.count} cones${frozen ? " (frozen)" : ""}`;
}

function showReference(t) {
  const k = lastAtOrBefore(run.refTimes, t);
  if (k === run.shownRef) return;
  run.shownRef = k;
  const line = layers.reference;
  line.geometry.dispose();
  line.geometry = k < 0 ? new THREE.BufferGeometry()
    : lineGeometry(flatPoints(run.references[k].points), 0.05);
}

// Point colors: by distance from the LiDAR (near red to far blue), or by what the ray hit.
const LIDAR_NEAR = new THREE.Color(0xd81b60), LIDAR_FAR = new THREE.Color(0x3949ab);
const LIDAR_GROUND = new THREE.Color(0x6b6b66), LIDAR_MAX_RANGE = 30, WHITE = new THREE.Color(0xffffff);

// Decodes the sidecar (tools/export_viewer.py, LIDAR_FORMAT): 6 bytes a point,
// int16 x, int16 y (cm from the origin), uint8 z (cm), uint8 class (255 = ground).
export function decodeLidar(buffer, index) {
  const view = new DataView(buffer), n = buffer.byteLength / 6;
  const total = index.count.reduce((a, b) => a + b, 0);
  if (n !== total) throw new Error(`LiDAR file has ${n} points, the index ${total}`);
  const [ox, oy] = index.origin;
  const xyz = new Float32Array(3 * n), cls = new Uint8Array(n);
  for (let i = 0; i < n; i++) {
    xyz[3 * i] = ox + view.getInt16(6 * i, true) / 100;
    xyz[3 * i + 1] = oy + view.getInt16(6 * i + 2, true) / 100;
    xyz[3 * i + 2] = view.getUint8(6 * i + 4) / 100;
    cls[i] = view.getUint8(6 * i + 5);
  }
  return { xyz, cls };
}

async function loadLidar() {
  const index = run.lidar, r = run;
  r.lidarState = "loading";
  $("lidarlabel").title = "loading LiDAR scans…";
  try {
    const res = await fetch(new URL(index.file, r.baseUrl));
    if (!res.ok) throw new Error(res.status);
    const { xyz, cls } = decodeLidar(await res.arrayBuffer(), index);
    if (run !== r) return;  // another run was loaded meanwhile
    const n = cls.length, pos = new Float32Array(3 * n);
    const byDist = new Float32Array(3 * n), byClass = new Float32Array(3 * n);
    const c = new THREE.Color();
    r.lidarStart = [];
    let i = 0;
    index.t.forEach((t, k) => {
      r.lidarStart.push(i);
      // The LiDAR at the scan: the true pose plus the default rig's mount, 1.2 m ahead.
      const p = pose(t), sx = p.x + 1.2 * Math.cos(p.yaw), sy = p.y + 1.2 * Math.sin(p.yaw);
      for (const end = i + index.count[k]; i < end; i++) {
        const x = xyz[3 * i], y = xyz[3 * i + 1], z = xyz[3 * i + 2];
        pos.set([x, z, -y], 3 * i);
        c.lerpColors(LIDAR_NEAR, LIDAR_FAR, Math.min(1, Math.hypot(x - sx, y - sy) / LIDAR_MAX_RANGE));
        c.toArray(byDist, 3 * i);
        (cls[i] === 255 ? LIDAR_GROUND
          // Lighter than the cone meshes, so the returns show on them.
          : c.setHex(CONE_COLORS[run.colors[cls[i]]] ?? CONE_COLORS.unknown).lerp(WHITE, 0.45))
          .toArray(byClass, 3 * i);
      }
    });
    r.lidarStart.push(i);
    r.lidarColors = { distance: byDist, class: byClass };
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    g.setAttribute("color", new THREE.BufferAttribute(byDist, 3));
    g.setDrawRange(0, 0);
    layers.lidar.geometry.dispose();
    layers.lidar.geometry = g;
    r.lidarState = "loaded";
    r.shownLidar = -2;
    setLidarColor($("lidarcolor").value);
    $("lidarlabel").title = `${index.t.length} scans, ${n} points (${(6 * n / 1e3).toFixed(0)} kB)`;
    update(0);
  } catch (err) {
    r.lidarState = "failed";
    $("lidarlabel").title = `could not load ${index.file} (${err.message})`;
    $("lidarlabel").style.opacity = 0.5;
  }
}

function setLidarColor(mode) {
  if (run?.lidarState !== "loaded") return;
  const attr = layers.lidar.geometry.getAttribute("color");
  attr.array.set(run.lidarColors[mode] ?? run.lidarColors.distance);
  attr.needsUpdate = true;
}

// The scan taken at or just before t; none if the last one is older than half a second
// (before the first scan, or a gap in the log).
function showLidar(t) {
  if (!layers.lidar.visible || run.lidarState === "none") return;
  if (run.lidarState === "unloaded") { loadLidar(); return; }
  if (run.lidarState !== "loaded") return;
  let k = lastAtOrBefore(run.lidar.t, t);
  if (k >= 0 && t - run.lidar.t[k] > 0.5) k = -1;
  if (k === run.shownLidar) return;
  run.shownLidar = k;
  const g = layers.lidar.geometry;
  if (k < 0) g.setDrawRange(0, 0);
  else g.setDrawRange(run.lidarStart[k], run.lidarStart[k + 1] - run.lidarStart[k]);
}

function lapInfo(t) {
  const starts = run.lap_starts, nLaps = run.laps.length || starts.length;
  const k = lastAtOrBefore(starts, t);
  if (k < 0) return { text: "Staged", sub: "" };
  if (k >= nLaps) return { text: "Finished", sub: `${(t - starts[k]).toFixed(1)} s after the line` };
  const done = run.laps[k] != null ? ` / ${run.laps[k].toFixed(2)} s` : "";
  return { text: `Lap ${k + 1} of ${nLaps}`, sub: `lap time ${(t - starts[k]).toFixed(2)} s${done}` };
}

const chaseOffset = new THREE.Vector3();
function update(dt) {
  const t = state.t, p = pose(t);
  car.position.copy(v3(p.x, p.y));
  car.rotation.y = p.yaw;
  ghostGroup.position.copy(v3(p.est[0], p.est[1], 0.05));
  ghostGroup.rotation.y = p.est[2];
  ghostGroup.visible = document.querySelector("[data-layer=estimate]").checked;
  showMap(t);
  showReference(t);
  showLidar(t);
  layers.raceline.visible = document.querySelector("[data-layer=raceline]").checked && t >= run.racelineTime;
  layers.trail.geometry.setDrawRange(0, p.i + 1);
  updateStrategy(p.i, t);

  const lap = lapInfo(t);
  $("lap").textContent = lap.text;
  $("time").textContent = `t = ${t.toFixed(2)} s · ${lap.sub}`;
  $("speed").textContent = `${p.speed.toFixed(1)} m/s (${(p.speed * 3.6).toFixed(0)} km/h)`;
  $("state").textContent = p.state.replace(/_/g, " ");
  $("scrub").value = Math.round((t - run.t0) * 20);
  const lapButtons = $("laps").children;
  const k = lastAtOrBefore(run.lap_starts, t);
  for (let i = 0; i < lapButtons.length; i++) lapButtons[i].classList.toggle("on", i === k);

  if (state.chase) {
    // Behind and above the car, following its heading with a little lag.
    const back = 9.5, up = 3.6;
    chaseOffset.set(-Math.cos(p.yaw) * back, up, Math.sin(p.yaw) * back);
    const goal = car.position.clone().add(chaseOffset);
    const a = dt > 0 ? 1 - Math.exp(-dt * 6) : 1;
    camera.position.lerp(goal, a);
    const look = v3(p.x + Math.cos(p.yaw) * 4, p.y + Math.sin(p.yaw) * 4, 0.6);
    camera.lookAt(look);
    orbit.target.copy(car.position);
  } else orbit.update();
}

function seek(t) {
  state.t = Math.min(run.t1, Math.max(run.t0, t));
  update(0);
}

// ---------------------------------------------------------------- UI
function setPlaying(on) {
  state.playing = on;
  $("play").textContent = on ? "❚❚ Pause" : "▶ Play";
}
function setChase(on) {
  state.chase = on;
  orbit.enabled = !on;
  $("cam").textContent = on ? "Chase camera" : "Orbit camera";
  $("cam").title = "c: switch camera";
  if (!on && run) {
    orbit.target.copy(run.center);
    camera.position.copy(run.center).add(new THREE.Vector3(0, run.span * 0.75, run.span * 0.55));
  }
}
$("play").onclick = () => { if (run && state.t >= run.t1) seek(run.t0); setPlaying(!state.playing); };
$("cam").onclick = () => setChase(!state.chase);
$("lidarcolor").onchange = (e) => setLidarColor(e.target.value);
$("scrub").oninput = (e) => seek(run.t0 + e.target.value / 20);
for (const box of document.querySelectorAll("[data-layer]")) {
  box.onchange = () => {
    const obj = layers[box.dataset.layer];
    if (obj) obj.visible = box.checked;
    if (run) update(0);
  };
}
window.addEventListener("keydown", (e) => {
  if (!run || e.target.tagName === "INPUT" && e.target.type !== "range") return;
  if (e.code === "Space") { e.preventDefault(); setPlaying(!state.playing); }
  else if (e.key === "c") setChase(!state.chase);
  else if (e.key === "ArrowRight") seek(state.t + 1);
  else if (e.key === "ArrowLeft") seek(state.t - 1);
});

let last = performance.now();
function loop(now) {
  const dt = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (run) {
    if (state.playing) {
      state.t += dt * Number($("rate").value);
      if (state.t >= run.t1) { state.t = run.t1; setPlaying(false); }
    }
    update(dt);
  }
  renderer.render(scene, camera);
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);

// ---------------------------------------------------------------- loading
// baseUrl: where the run's JSON came from, to find its LiDAR file (none for a dropped file).
function load(data, baseUrl = null) {
  if (data.format !== "apex-viewer/1") throw new Error("not an apex-viewer/1 export");
  data.baseUrl = baseUrl;
  build(data);
  setChase(params.get("cam") !== "orbit");
  if (params.has("t")) seek(Number(params.get("t")));
  if (params.has("lidar")) {
    $("lidarcolor").value = params.get("lidar") === "class" ? "class" : "distance";
    const box = document.querySelector("[data-layer=lidar]");
    box.checked = true;
    box.onchange();
  }
  if (params.has("play")) setPlaying(true);
}
const params = new URLSearchParams(location.search);
const file = params.get("run") ?? "runs/mixed.json";
const fileUrl = new URL(file, location.href);
fetch(fileUrl).then((r) => { if (!r.ok) throw new Error(r.status); return r.json(); })
  .then((data) => load(data, fileUrl))
  .catch((err) => {
    $("runname").textContent = `could not load ${file} (${err.message})`;
    $("drop").classList.add("show");
  });
$("file").onchange = async (e) => load(JSON.parse(await e.target.files[0].text()));
window.addEventListener("dragover", (e) => e.preventDefault());
window.addEventListener("drop", async (e) => {
  e.preventDefault();
  if (e.dataTransfer.files[0]) load(JSON.parse(await e.dataTransfer.files[0].text()));
});

// For scripted screenshots: window.apexViewer.seek(t), .setChase(bool).
window.apexViewer = { seek: (t) => seek(t), setChase, get run() { return run; } };
