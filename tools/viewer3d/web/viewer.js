// SO-101 long-arm 3D viewer. Data comes from tools/viewer3d/export_viewer.py (data/scene.json + data/parts/*.glb).
// Robot frame is Z-up metres (MuJoCo); the scene root is rotated -90 deg about X so three.js sees Y-up.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const $ = (id) => document.getElementById(id);
const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const DEG = 180 / Math.PI;
const CAT = {
  printed_new: { label: 'Printed, NEW', cv: '--new' },
  printed_reused: { label: 'Printed, reused stock', cv: '--reused' },
  servo: { label: 'Servo (purchased)', cv: '--servo' },
  camera: { label: 'Wrist camera (Jack)', cv: '--camera' },
};
const store = {
  get(k) { try { return localStorage.getItem('so101v.' + k); } catch (e) { return null; } },
  set(k, v) { try { localStorage.setItem('so101v.' + k, v); } catch (e) { /* private window */ } },
};

// ------------------------------------------------------------------ scene
const canvas = $('gl');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.localClippingEnabled = true;
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xffffff, 0x8892a6, 1.1));
const sun = new THREE.DirectionalLight(0xffffff, 2.2); sun.position.set(1.5, 2.5, 1.2); scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.9); fill.position.set(-2, 1, -1.5); scene.add(fill);
const root = new THREE.Group(); root.rotation.x = -Math.PI / 2; scene.add(root);   // robot Z-up -> three Y-up
let grid;
function makeGrid() {
  if (grid) scene.remove(grid);
  grid = new THREE.GridHelper(2, 40, new THREE.Color(css('--grid1')), new THREE.Color(css('--grid2')));
  grid.position.y = -0.0005; grid.visible = $('showgrid').checked; scene.add(grid);
}
function applyTheme() {
  scene.background = new THREE.Color(css('--scene-bg'));
  makeGrid();
  for (const p of parts) p.mesh.material.color.set(partColor(p));
}

// load with at most 4 requests in flight: python -m http.server has a listen backlog of 5 and drops bursts
async function pool(tasks, n = 4) {
  const out = new Array(tasks.length); let i = 0;
  await Promise.all(Array.from({ length: n }, async () => { while (i < tasks.length) { const k = i++; out[k] = await tasks[k](); } }));
  return out;
}

// ------------------------------------------------------------------ state
let SC, parts = [], bodies = {}, jointVals = {}, selected = null, isolated = null, explode = 0;
const hidden = new Set(), catOff = new Set();
const clip = new THREE.Plane(new THREE.Vector3(1, 0, 0), 0);
const clipArr = [clip];
let asStep = null, plateGroup = null, plateMeshes = [], printOn = false, curPlate = null;
let spring, springMesh, weakEls = [], measure = { on: false, pts: [], marks: [], line: null };

function partColor(p) {
  const c = new THREE.Color(css(CAT[p.category].cv));
  return c;
}

// ------------------------------------------------------------------ build
async function init() {
  setStatus('loading scene.json');
  SC = await (await fetch('data/scene.json')).json();
  $('sub').textContent = `${SC.arm.name} | MuJoCo ${SC.generator.mujoco}`;
  for (const b of SC.arm.bodies) {
    const g = new THREE.Group(); g.name = b.name;
    bodies[b.name] = { def: b, group: g, parts: [] };
  }
  for (const b of SC.arm.bodies) (b.parent ? bodies[b.parent].group : root).add(bodies[b.name].group);
  const loader = new GLTFLoader();
  const glbs = await pool(SC.parts.map((p) => () => loader.loadAsync('data/' + p.glb)));
  SC.parts.forEach((p, i) => {
    let geo; glbs[i].scene.traverse((o) => { if (o.isMesh && !geo) geo = o.geometry; });
    geo.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ color: partColor(p), roughness: 0.55, metalness: p.category === 'servo' ? 0.35 : 0.05, side: THREE.DoubleSide,
      clippingPlanes: [], transparent: !!p.translucent, opacity: p.translucent ? 0.38 : 1, depthWrite: !p.translucent, flatShading: false });
    const mesh = new THREE.Mesh(geo, mat); mesh.userData.part = p; p.mesh = mesh;
    p.ex = new THREE.Vector3(...p.explode);
    bodies[p.body].group.add(mesh); bodies[p.body].parts.push(p);
    parts.push(p);
  });
  // joint rest transforms
  for (const b of SC.arm.bodies) {
    const g = bodies[b.name].group;
    g.userData.t0 = new THREE.Vector3(...b.pos);
    g.userData.q0 = new THREE.Quaternion(b.quat[1], b.quat[2], b.quat[3], b.quat[0]);
    if (b.joint) jointVals[b.joint.name] = 0;
  }
  buildSpring(); buildWeak(); buildUI(); buildAssembly(); await buildPlates();
  applyTheme();
  const h = parseHash();
  setPreset(h.pose && SC.presets[h.pose] ? h.pose : 'READY');
  fitCamera('iso');
  $('loading').style.display = 'none';
  setStatus('ready');
  applyHash(h);
  resize(); loop();
}

// forward kinematics (same formula as tests/test_viewer3d_export.py: T = T(pos) R(quat) T(jpos) R(axis, q) T(-jpos))
function updatePose() {
  for (const b of SC.arm.bodies) {
    const g = bodies[b.name].group;
    const q = new THREE.Quaternion().copy(g.userData.q0);
    g.position.copy(g.userData.t0);
    if (b.joint) {
      const ang = jointVals[b.joint.name] || 0;
      const qa = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(...b.joint.axis), ang);
      const jp = new THREE.Vector3(...b.joint.pos);
      // R(quat) T(jpos) R(axis) T(-jpos): position += R0 (jpos - Rq jpos)
      const off = jp.clone().sub(jp.clone().applyQuaternion(qa)).applyQuaternion(q);
      g.position.add(off);
      q.multiply(qa);
    }
    g.quaternion.copy(q);
  }
  root.updateMatrixWorld(true);
  updateSpring(); updateWeakPositions(); updateSliderUI();
}
function applyExplode() {
  for (const p of parts) p.mesh.position.copy(p.ex).multiplyScalar(explode);
  root.updateMatrixWorld(true);
  refreshVis();
  updateWeakPositions();
}

// ------------------------------------------------------------------ spring (helix between the two anchors, follows the pose)
function buildSpring() {
  const sp = SC.spring;
  spring = new THREE.Group(); scene.add(spring);
  springMesh = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshStandardMaterial({ color: 0xc9ced6, metalness: 0.9, roughness: 0.3, clippingPlanes: [] }));
  spring.add(springMesh);
}
function anchorWorld(a) {
  const v = new THREE.Vector3(...a.pos); bodies[a.body].group.localToWorld(v); return v;
}
function updateSpring() {
  const sp = SC.spring, A = anchorWorld(sp.base), B = anchorWorld(sp.arm);
  const L = A.distanceTo(B), axis = B.clone().sub(A).normalize();
  const side = new THREE.Vector3(0, 0, 1);  // world Z (robot Y after the root rotation is -Z); anything not parallel
  let u = new THREE.Vector3().crossVectors(axis, side); if (u.lengthSq() < 1e-6) u.set(1, 0, 0); u.normalize();
  const w = new THREE.Vector3().crossVectors(axis, u);
  const turns = 22, n = 22 * 12, R = sp.od_m / 2 - sp.wire_m / 2, pts = [];
  const slack = L < sp.free_len_m;
  const sag = slack ? Math.sqrt(Math.max(0, sp.free_len_m * sp.free_len_m - L * L)) * 0.35 : 0;
  for (let i = 0; i <= n; i++) {
    const s = i / n, ang = s * turns * 2 * Math.PI;
    const c = A.clone().lerp(B, s).addScaledVector(new THREE.Vector3(0, -1, 0), sag * Math.sin(Math.PI * s));
    pts.push(c.addScaledVector(u, R * Math.cos(ang)).addScaledVector(w, R * Math.sin(ang)));
  }
  springMesh.geometry.dispose();
  springMesh.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), n * 2, sp.wire_m / 2, 5, false);
  $('status').textContent = `${statusText()} | spring ${(L * 1000).toFixed(0)} mm hook-to-hook` + (L > 0.173 ? ' (PAST the 173 mm hard stop)' : '');
}

// ------------------------------------------------------------------ weak spots
function buildWeak() {
  for (const [i, w] of SC.weak_spots.entries()) {
    const el = document.createElement('div'); el.className = 'wk ' + w.severity; el.textContent = String(i + 1); el.title = w.title;
    el.addEventListener('click', (e) => { e.stopPropagation(); showWeak(w); });
    $('stage').appendChild(el); weakEls.push({ el, w });
  }
}
const _v = new THREE.Vector3();
function projectTo(v, el) {
  _v.copy(v).project(camera);
  const r = canvas.getBoundingClientRect();
  const vis = _v.z < 1 && Math.abs(_v.x) < 1.05 && Math.abs(_v.y) < 1.05;
  el.style.left = ((_v.x + 1) / 2 * r.width) + 'px'; el.style.top = ((1 - _v.y) / 2 * r.height) + 'px';
  return vis;
}
function updateWeakPositions() { /* positions are projected per frame */ }
function drawWeak() {
  const on = $('showweak').checked && !printOn;
  for (const { el, w } of weakEls) {
    if (!on || !bodies[w.body]) { el.style.display = 'none'; continue; }
    const p = new THREE.Vector3(...w.pos);
    const part = parts.find((q) => q.body === w.body);
    if (part) p.add(part.mesh.position);    // follow the explode offset of the body's first part
    bodies[w.body].group.localToWorld(p);
    el.style.display = projectTo(p, el) ? 'flex' : 'none';
  }
}

// ------------------------------------------------------------------ UI
function setStatus(t) { $('status').textContent = t; }
function statusText() {
  const q = SC.arm.joints.map((n) => `${n.replace('shoulder_', 's.').replace('_flex', '')} ${(jointVals[n] * DEG).toFixed(0)}`).join('  ');
  return q;
}
function buildUI() {
  // tabs
  for (const b of document.querySelectorAll('#tabs button')) b.addEventListener('click', () => showPane(b.dataset.pane));
  // chips
  const chips = $('chips');
  for (const [k, v] of Object.entries(CAT)) {
    if (!parts.some((p) => p.category === k)) continue;
    const c = document.createElement('span'); c.className = 'chip';
    c.innerHTML = `<i style="background:var(${v.cv})"></i>${v.label}`;
    c.onclick = () => { catOff.has(k) ? catOff.delete(k) : catOff.add(k); c.classList.toggle('off', catOff.has(k)); refreshVis(); };
    chips.appendChild(c);
  }
  $('showall').onclick = () => { hidden.clear(); catOff.clear(); isolated = null; document.querySelectorAll('.chip').forEach((c) => c.classList.remove('off')); refreshVis(); };
  $('unisolate').onclick = () => { isolated = null; refreshVis(); };
  // tree
  const tree = $('tree');
  for (const b of SC.arm.bodies) {
    const ps = bodies[b.name].parts; if (!ps.length) continue;
    const g = document.createElement('div'); g.className = 'grp';
    g.textContent = b.name + (b.joint ? `  (${b.joint.name})` : ''); tree.appendChild(g);
    for (const p of ps) {
      const r = document.createElement('div'); r.className = 'part'; r.dataset.id = p.id;
      r.innerHTML = `<span class="sw" style="background:var(${CAT[p.category].cv})"></span><span class="nm">${p.name}</span><button data-a="eye" title="Show / hide">hide</button><button data-a="iso" title="Isolate">solo</button>`;
      r.onclick = (e) => {
        const a = e.target.dataset.a;
        if (a === 'eye') { hidden.has(p.id) ? hidden.delete(p.id) : hidden.add(p.id); refreshVis(); }
        else if (a === 'iso') { isolated = isolated === p.id ? null : p.id; refreshVis(); }
        else selectPart(p, true);
      };
      p.row = r; tree.appendChild(r);
    }
  }
  // sliders
  const sl = $('sliders');
  for (const b of SC.arm.bodies) {
    if (!b.joint) continue;
    const j = b.joint, [lo, hi] = j.range_view || j.range;
    const d = document.createElement('div'); d.className = 'slider'; d.id = 's_' + j.name;
    d.innerHTML = `<label for="r_${j.name}">${j.name}</label><input type="range" id="r_${j.name}" min="${(lo * DEG).toFixed(1)}" max="${(hi * DEG).toFixed(1)}" step="0.1" value="0"><output></output>`;
    d.querySelector('input').addEventListener('input', (e) => { jointVals[j.name] = parseFloat(e.target.value) / DEG; updatePose(); });
    sl.appendChild(d);
  }
  const pr = $('presets');
  for (const k of Object.keys(SC.presets)) {
    const b = document.createElement('button'); b.className = 'btn'; b.textContent = k; b.dataset.p = k; b.onclick = () => setPreset(k); pr.appendChild(b);
  }
  $('softlim').onchange = updateSliderUI;
  // view
  $('explode').oninput = (e) => { const prev = explode; explode = parseFloat(e.target.value); $('explode_o').textContent = Math.round(explode * 100) + '%'; applyExplode();
    const k = (1 + 0.6 * explode) / (1 + 0.6 * prev);      // dolly out so the spread parts stay in frame
    const off = camera.position.clone().sub(controls.target).multiplyScalar(k); camera.position.copy(controls.target).add(off); };
  const sec = () => {
    const ax = $('secax').value, flip = $('secflip').checked ? -1 : 1, pos = parseFloat($('secpos').value);
    $('secpos_o').textContent = Math.round(pos * 1000) + ' mm';
    const on = ax !== 'off';
    // robot axes -> three world axes: x->x, y->-z, z->y
    const n = ax === 'x' ? [1, 0, 0] : ax === 'y' ? [0, 0, -1] : [0, 1, 0];
    clip.normal.set(n[0] * flip, n[1] * flip, n[2] * flip);
    const pw = new THREE.Vector3(n[0] * pos, n[1] * pos, n[2] * pos);
    clip.constant = -clip.normal.dot(pw);
    for (const m of [...parts.map((p) => p.mesh.material), springMesh.material]) { m.clippingPlanes = on ? clipArr : []; m.needsUpdate = true; }
  };
  for (const id of ['secax', 'secflip', 'secpos']) $(id).addEventListener('input', sec);
  window.__setSection = (ax, pos, flip) => { $('secax').value = ax; $('secpos').value = pos; $('secflip').checked = !!flip; sec(); };
  $('showspring').onchange = applyExplode;
  $('showgrid').onchange = () => { grid.visible = $('showgrid').checked; };
  $('wire').onchange = () => { for (const p of parts) p.mesh.material.wireframe = $('wire').checked; };
  for (const b of document.querySelectorAll('[data-cam]')) b.onclick = () => fitCamera(b.dataset.cam);
  for (const b of document.querySelectorAll('[data-theme]')) b.onclick = () => setTheme(b.dataset.theme);
  // toolbar
  $('b_reset').onclick = () => fitCamera('iso');
  $('b_shot').onclick = screenshot;
  $('b_measure').onclick = () => setMeasure(!measure.on);
  $('b_clear').onclick = clearMeasure;
  canvas.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
  canvas.addEventListener('pointerup', onPick);
  window.addEventListener('resize', resize);
  window.addEventListener('keydown', (e) => { if (e.key === 'Escape') { setMeasure(false); selectPart(null); } });
  const th = store.get('theme'); if (th && th !== 'auto') setTheme(th, false);
}
function buildAssembly() {
  const L = $('as_list');
  SC.assembly_steps.forEach((st, i) => {
    const d = document.createElement('div'); d.className = 'part'; d.style.cssText = 'flex-direction:column;align-items:flex-start;gap:2px;margin:4px 0;padding:6px 8px;border:1px solid var(--line)';
    d.innerHTML = `<b>${st.title}</b><span class="hint" style="display:block">${st.text}</span>`; d.dataset.i = i;
    d.onclick = () => gotoStep(i); L.appendChild(d);
  });
  $('as_prev').onclick = () => gotoStep(Math.max(0, (asStep ?? 1) - 1));
  $('as_next').onclick = () => gotoStep(Math.min(SC.assembly_steps.length - 1, (asStep ?? -1) + 1));
  $('as_off').onclick = () => gotoStep(null);
  $('as_ghost').onchange = refreshVis;
}
function gotoStep(i) {
  asStep = i;
  for (const d of document.querySelectorAll('#as_list .part')) d.style.borderColor = d.dataset.i == i ? 'var(--accent)' : 'var(--line)';
  if (i != null) { const st = SC.assembly_steps[i]; setPreset(st.pose); }
  refreshVis();
}

async function buildPlates() {
  plateGroup = new THREE.Group(); plateGroup.rotation.x = -Math.PI / 2; plateGroup.visible = false; scene.add(plateGroup);
  const bed = new THREE.Mesh(new THREE.BoxGeometry(0.256, 0.256, 0.004), new THREE.MeshStandardMaterial({ color: css('--panel2'), roughness: 0.9 }));
  bed.position.set(0.128, 0.128, -0.002); plateGroup.add(bed);
  const edge = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(0.256, 0.256, 0.004)), new THREE.LineBasicMaterial({ color: css('--muted') }));
  edge.position.copy(bed.position); plateGroup.add(edge);
  const ex = new THREE.Mesh(new THREE.PlaneGeometry(0.018, 0.028), new THREE.MeshBasicMaterial({ color: 0xe53e3e, transparent: true, opacity: 0.35 }));
  ex.position.set(0.009, 0.014, 0.0003); plateGroup.add(ex);                       // X1C bed exclusion area (front-left)
  const lab = (t, x, y) => { const c = document.createElement('canvas'); c.width = 256; c.height = 64; const g = c.getContext('2d'); g.fillStyle = css('--muted'); g.font = '28px sans-serif'; g.fillText(t, 4, 40);
    const sp = new THREE.Mesh(new THREE.PlaneGeometry(0.08, 0.02), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(c), transparent: true })); sp.position.set(x, y, 0.0004); plateGroup.add(sp); };
  lab('256 mm', 0.128, -0.014); lab('X1C bed', 0.04, 0.27);
  const loader = new GLTFLoader(), btns = $('pl_btns');
  const jobs = [];
  SC.plates.forEach((pl, i) => {
    const grp = new THREE.Group(); grp.visible = false; plateGroup.add(grp); pl.grp = grp;
    for (const it of pl.items) {
      jobs.push(() => loader.loadAsync('data/' + it.glb).then((g) => {
        let geo; g.scene.traverse((o) => { if (o.isMesh && !geo) geo = o.geometry; }); geo.computeVertexNormals();
        const p = it.part_id ? parts.find((q) => q.id === it.part_id) : null;
        const col = p ? css(CAT[p.category].cv) : css('--reused');
        const m = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color: col, roughness: 0.55, side: THREE.DoubleSide })); m.userData.plateItem = it; it.mesh = m; grp.add(m);
      }));
    }
    const b = document.createElement('button'); b.className = 'btn'; b.textContent = pl.id.replace(/_/g, ' '); b.dataset.pl = pl.id; b.onclick = () => showPlate(pl.id); btns.appendChild(b);
  });
  $('pl_off').onclick = () => showPlate(null);
  await pool(jobs);
}
function showPlate(id) {
  printOn = id != null; curPlate = id;
  root.visible = !printOn; plateGroup.visible = printOn; grid.visible = !printOn && $('showgrid').checked;
  for (const pl of SC.plates) pl.grp.visible = pl.id === id;
  for (const b of document.querySelectorAll('#pl_btns .btn')) b.classList.toggle('on', b.dataset.pl === id);
  for (const w of weakEls) w.el.style.display = 'none';
  refreshVis();
  if (printOn) {
    const pl = SC.plates.find((q) => q.id === id);
    $('pl_note').textContent = `${pl.file} | ` + pl.items.map((i) => i.label).join(', ');
    camera.position.set(0.128, 0.62, -0.1279); controls.target.set(0.128, 0, -0.128); controls.update();   // bed (x, y) -> three (x, -z)
  } else fitCamera('iso');
}

function showPane(n) {
  for (const b of document.querySelectorAll('#tabs button')) b.setAttribute('aria-selected', String(b.dataset.pane === n));
  for (const p of document.querySelectorAll('.pane')) p.classList.toggle('on', p.id === 'pane-' + n);
}
function setTheme(t, save = true) {
  if (t === 'auto') document.documentElement.removeAttribute('data-theme'); else document.documentElement.setAttribute('data-theme', t);
  if (save) store.set('theme', t);
  applyTheme();
}
function updateSliderUI() {
  const soft = SC.arm.soft_limits_rad.shoulder_lift[0];
  for (const b of SC.arm.bodies) {
    if (!b.joint) continue;
    const j = b.joint, d = $('s_' + j.name), v = jointVals[j.name] || 0;
    d.querySelector('input').value = (v * DEG).toFixed(1);
    d.querySelector('output').textContent = (v * DEG).toFixed(1) + '°';
    const out = v < j.range[0] - 1e-3 || v > j.range[1] + 1e-3 || (j.name === 'shoulder_lift' && $('softlim').checked && v < soft - 1e-3);
    d.classList.toggle('lim', out);
    d.title = out ? 'outside the powered limit (model range ' + (j.range[0] * DEG).toFixed(0) + '..' + (j.range[1] * DEG).toFixed(0) + ' deg)' : '';
  }
}
function setPreset(k) {
  const pr = SC.presets[k]; if (!pr) return;
  SC.arm.joints.forEach((n, i) => { jointVals[n] = pr.q[i]; });
  $('posenote').textContent = k + (pr.provisional ? ' (PROVISIONAL)' : '') + ': ' + pr.note;
  for (const b of document.querySelectorAll('#presets .btn')) b.classList.toggle('on', b.dataset.p === k);
  updatePose();
}
function refreshVis() {
  const step = asStep != null ? SC.assembly_steps[asStep] : null;
  const ghost = step && $('as_ghost').checked;
  for (const p of parts) {
    let vis = isolated ? p.id === isolated : (!hidden.has(p.id) && !catOff.has(p.category));
    let g = false;
    if (step && !isolated) { const inStep = step.show.includes(p.id); if (!inStep) { g = ghost && vis; vis = g; } }
    p.mesh.visible = vis && !printOn;
    const m = p.mesh.material;
    m.transparent = g || !!p.translucent; m.opacity = g ? 0.07 : (p.translucent ? 0.38 : 1); m.depthWrite = !m.transparent; m.needsUpdate = true;
    p.row.querySelector('.nm').classList.toggle('hid', !vis);
  }
  const iso = isolated && parts.find((p) => p.id === isolated);
  if (spring) spring.visible = $('showspring').checked && explode < 0.05 && !printOn && (!step || !!step.spring);
  setStatus(iso ? 'isolated: ' + iso.name : statusText());
}
function selectPart(p, fromTree) {
  if (selected) { selected.mesh.material.emissive.set(0x000000); selected.row.classList.remove('sel'); }
  selected = p;
  if (!p) return;
  p.mesh.material.emissive.set(css('--accent')); p.mesh.material.emissiveIntensity = 0.35; p.row.classList.add('sel');
  p.row.scrollIntoView({ block: 'nearest' });
  showCard(p);
}
const ghl = (rel) => SC.links.repo + rel;
function showCard(p) {
  const i = p.info, m = p.mass;
  const dd = [];
  const add = (k, v) => { if (v) dd.push(`<dt>${k}</dt><dd>${v}</dd>`); };
  add('Body', p.body + (bodies[p.body].def.joint ? ` (joint ${bodies[p.body].def.joint.name})` : ''));
  add('Mass', m ? `${m.g} g ${m.measured ? '(measured)' : '(ESTIMATE, not weighed)'}<br><span class="hint">${m.note}</span>` : '');
  add('Source', i.source && i.source.startsWith('hardware') ? `<a target="_blank" rel="noopener" href="${ghl(i.source)}">${i.source}</a>` : i.source);
  add('Geometry', i.geometry + (i.registration_rms_mm != null ? ` (registered, rms ${i.registration_rms_mm} mm)` : ''));
  add('Print plate', i.plate && SC.plates_meta.names[i.plate] ? SC.plates_meta.names[i.plate] : i.plate);
  add('X1C estimate', i.plate_estimate ? `${i.plate_estimate.x1c} (PARTS.md row ${i.plate_estimate.parts_md_row})` : '');
  add('BOM / parts', i.bom);
  add('Note', i.note);
  const ws = SC.weak_spots.filter((w) => w.body === p.body).map((w) => `<a href="#" data-w="${w.id}">${w.title}</a>`).join('<br>');
  add('Weak spots', ws);
  const docs = SC.links.docs.map((d) => `<a target="_blank" rel="noopener" href="${ghl(d)}">${d.split('/').pop()}</a>`).join(' | ');
  $('pane-info').innerHTML = `<h3>${p.name}</h3><span class="tag" style="border-color:var(${CAT[p.category].cv})">${CAT[p.category].label}</span><span class="tag">${p.id}</span>
    <dl>${dd.join('')}</dl><h2>Docs</h2><div class="hint">${docs}</div>`;
  for (const a of $('pane-info').querySelectorAll('[data-w]')) a.onclick = (e) => { e.preventDefault(); showWeak(SC.weak_spots.find((w) => w.id === a.dataset.w)); };
  showPane('info');
}
function showPlateItem(it) {
  $('pane-info').innerHTML = `<h3>${it.label}</h3><span class="tag">print plate ${curPlate}</span><dl><dt>Plate file</dt><dd>${SC.plates.find((q) => q.id === curPlate).file}</dd>
    <dt>Size on the bed</dt><dd>${it.bbox_mm[1].map((v, k) => (v - it.bbox_mm[0][k]).toFixed(0)).join(' x ')} mm</dd></dl>`;
  showPane('info');
}
function showWeak(w) {
  $('pane-info').innerHTML = `<h3>${w.title}</h3><span class="tag" style="border-color:var(--warn)">weak spot: ${w.severity}</span><span class="tag">${w.body}</span>
    <div class="warn">${w.text}</div>
    <dl><dt>Issue</dt><dd><a target="_blank" rel="noopener" href="https://github.com/flhkl1/chess-bot/issues/${w.issue.slice(1)}">${w.issue}</a></dd>
    <dt>Doc</dt><dd><a target="_blank" rel="noopener" href="${w.gh}">${w.doc}</a></dd></dl>`;
  showPane('info');
}

// ------------------------------------------------------------------ picking, measuring
let downAt = null;
const ray = new THREE.Raycaster();
function pick(e) {
  const r = canvas.getBoundingClientRect();
  ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), camera);
  const meshes = printOn ? SC.plates.filter((pl) => pl.id === curPlate).flatMap((pl) => pl.items.map((i) => i.mesh).filter(Boolean)) : parts.filter((p) => p.mesh.visible).map((p) => p.mesh);
  const hits = ray.intersectObjects(meshes, false).filter((h) => !$('secax') || $('secax').value === 'off' || clip.distanceToPoint(h.point) >= 0);
  return hits[0] || null;
}
function onPick(e) {
  if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 5) return;
  const h = pick(e);
  if (measure.on) { if (h) addMeasurePoint(h.point); return; }
  if (printOn) { const it = h && h.object.userData.plateItem; if (it) it.part_id ? selectPart(parts.find((q) => q.id === it.part_id)) : showPlateItem(it); return; }
  selectPart(h ? h.object.userData.part : null);
}
function setMeasure(on) {
  measure.on = on; $('b_measure').classList.toggle('on', on); canvas.style.cursor = on ? 'crosshair' : '';
  $('b_clear').hidden = !on && !measure.pts.length;
  if (on) setStatus('measure: click two points on the model');
}
function addMeasurePoint(pt) {
  if (measure.pts.length >= 2) clearMeasure();
  measure.pts.push(pt.clone());
  const m = new THREE.Mesh(new THREE.SphereGeometry(0.004, 12, 8), new THREE.MeshBasicMaterial({ color: 0xff3366, depthTest: false }));
  m.position.copy(pt); m.renderOrder = 10; scene.add(m); measure.marks.push(m);
  if (measure.pts.length === 2) {
    const [a, b] = measure.pts;
    measure.line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([a, b]), new THREE.LineBasicMaterial({ color: 0xff3366, depthTest: false }));
    measure.line.renderOrder = 10; scene.add(measure.line);
    const d = a.distanceTo(b) * 1000;
    // robot-frame deltas (three -> robot: x->x, y->z, z->-y)
    const dx = (b.x - a.x) * 1000, dy = -(b.z - a.z) * 1000, dz = (b.y - a.y) * 1000;
    measure.text = `${d.toFixed(1)} mm`; measure.detail = `dx ${dx.toFixed(1)}  dy ${dy.toFixed(1)}  dz ${dz.toFixed(1)} mm`;
    setStatus(`distance ${d.toFixed(2)} mm (${measure.detail})`);
  }
  $('b_clear').hidden = false;
}
function clearMeasure() {
  for (const m of measure.marks) scene.remove(m);
  if (measure.line) scene.remove(measure.line);
  measure.pts = []; measure.marks = []; measure.line = null; measure.text = null; $('mlabel').style.display = 'none'; $('b_clear').hidden = !measure.on;
}
function drawMeasureLabel() {
  const el = $('mlabel');
  if (measure.pts.length === 2 && measure.text) {
    const mid = measure.pts[0].clone().lerp(measure.pts[1], 0.5);
    el.textContent = measure.text; el.style.display = 'block'; projectTo(mid, el);
  } else el.style.display = 'none';
}

// ------------------------------------------------------------------ camera / misc
function fitCamera(kind) {
  const t = new THREE.Vector3(0, 0.3, 0);
  const d = 1.2;
  const dirs = { iso: [0.75, 0.45, 0.85], front: [0, 0.2, 1], side: [1, 0.2, 0], top: [0.001, 1, 0.001] };
  const v = new THREE.Vector3(...dirs[kind]).normalize().multiplyScalar(d);
  camera.position.copy(t).add(v); controls.target.copy(t); controls.update();
}
function screenshot() {
  renderer.render(scene, camera);
  canvas.toBlob((b) => {
    const a = document.createElement('a'); a.href = URL.createObjectURL(b); a.download = 'so101_view.png'; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  });
}
function resize() {
  const r = $('stage').getBoundingClientRect();
  renderer.setSize(r.width, r.height, false); camera.aspect = r.width / Math.max(1, r.height); camera.updateProjectionMatrix();
}
function loop() {
  requestAnimationFrame(loop);
  controls.update(); drawWeak(); drawMeasureLabel();
  renderer.render(scene, camera);
}

// URL hash state: #pose=READY&explode=0.6&section=x:0.1&select=upper_arm&cam=front&q=0,-30,...(deg)
function parseHash() { return Object.fromEntries(location.hash.slice(1).split('&').filter(Boolean).map((s) => s.split('=').map(decodeURIComponent))); }
function applyHash(h) {
  if (h.q) { const q = h.q.split(',').map(Number); SC.arm.joints.forEach((n, i) => { if (!isNaN(q[i])) jointVals[n] = q[i] / DEG; }); updatePose(); }
  if (h.cam) fitCamera(h.cam);
  if (h.explode) { $('explode').value = h.explode; $('explode').oninput({ target: $('explode') }); }
  if (h.section) { const [ax, pos, fl] = h.section.split(':'); window.__setSection(ax, pos, fl === 'flip'); }
  if (h.select) { const p = parts.find((q) => q.id === h.select); if (p) selectPart(p); }
  if (h.isolate) { isolated = h.isolate; refreshVis(); }
  if (h.step != null) gotoStep(+h.step);
  if (h.plate) showPlate(h.plate);
  if (h.tab) showPane(h.tab);
  if (h.theme) setTheme(h.theme, false);
}
window.addEventListener('hashchange', () => SC && applyHash(parseHash()));
window.__viewer = { get parts() { return parts; }, setPreset, camera, controls, THREE, jointVals, updatePose, bodies: () => bodies, get SC() { return SC; }, root };

window.addEventListener('unhandledrejection', (e) => { console.error('UNHANDLED', e.reason); });
window.addEventListener('error', (e) => { console.error('ERR', e.message); });
init().catch((e) => { $('loading').textContent = 'Failed to load: ' + e.message; console.error(e); });
