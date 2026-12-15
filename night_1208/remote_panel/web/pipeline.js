// The Observe tab's Pipeline card: where every second of a move goes and how far off each stage is, from a traced game's spans
// (traced_play_loop.py -> run_logs/trace/*.jsonl -> observe.py / trace_view.py -> Firestore observe/trace).
// createPipeline(section) -> { render(doc, skew), tick() }. The diagram shows the live state, each state's last time and share of its
// move; a state's click shows its calculations (IK, clearance search, plan attempts, streams, looks, jaw, grasp checks).

const SVG = "http://www.w3.org/2000/svg";
const KIND = {
  plan: ["planning", "#d95926"], motion: ["arm motion", "#3987e5"], look: ["looks", "#199e70"], check: ["checks", "#c99412"],
  think: ["engine", "#9085e9"], wait: ["waiting", "#8f8d86"], ctl: ["bookkeeping", "#5d5c57"],
};
const KORDER = ["think", "plan", "motion", "look", "check", "wait", "ctl"];
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
const sv = (tag, attrs = {}, text) => {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) if (v != null) e.setAttribute(k, v);
  if (text != null) e.textContent = text;
  return e;
};
function dur(s) {
  if (s == null || !isFinite(s)) return "–";
  if (s < 0.95) return Math.round(s * 1000) + " ms";
  if (s < 10) return s.toFixed(1) + " s";
  if (s < 60) return Math.round(s) + " s";
  return `${Math.floor(s / 60)}:${String(Math.round(s % 60)).padStart(2, "0")}`;
}
const num = (x, d = 1) => x == null || !isFinite(x) ? "–" : (+x).toFixed(d);
const mm = (x, d = 1) => x == null ? "–" : num(x, d) + " mm";
const deg = (x, d = 1) => x == null ? "–" : num(x, d) + "°";

// ---- the state machine (viewBox 1240 x 344)
const NODES = {
  engine: { x: 20, y: 16, w: 170, h: 58, l: ["Engine think"] },
  arm: { x: 230, y: 16, w: 170, h: 58, l: ["Arm move"] },
  confirm: { x: 440, y: 16, w: 170, h: 58, l: ["Board-state confirm"] },
  person: { x: 650, y: 16, w: 170, h: 58, l: ["Person's move"] },
  pause: { x: 1040, y: 16, w: 180, h: 58, l: ["Waiting for help"], dash: true },
  home: { x: 1100, y: 178, w: 120, h: 96, l: ["Go home"] },
  ol_home: { x: 22, y: 252, w: 104, h: 68, l: ["Go home", "first"] },
  ol_leave: { x: 136, y: 252, w: 104, h: 68, l: ["Leave home"] },
  ol_plan: { x: 250, y: 252, w: 210, h: 68, l: ["Plan · IK · clearance", "search · TOPP"] },
  ol_exec: { x: 470, y: 252, w: 150, h: 68, l: ["Execute", "(stream)"] },
  ol_check: { x: 630, y: 252, w: 104, h: 68, l: ["Grasp check"], note: "inside execute" },
  ol_verify: { x: 744, y: 252, w: 104, h: 68, l: ["Verify"] },
};
const CL = [["cl_leave", "Leave home"], ["cl_hover", "Hover"], ["cl_look", "Look ×N"], ["cl_servo", "Servo steps"], ["cl_descend", "Descend"],
  ["cl_close", "Close / ease"], ["cl_check", "Grasp check"], ["cl_lift", "Lift"], ["cl_carry", "Carry"], ["cl_place", "Place"],
  ["cl_release", "Release"], ["cl_post", "Post-release", "look"]];
CL.forEach(([k, a, b], i) => { NODES[k] = { x: 22 + i * 89, y: 140, w: 81, h: 68, l: b ? [a, b] : [a] }; });
const LANE_CL = CL.map(c => c[0]);
const LANE_OL = ["ol_home", "ol_leave", "ol_plan", "ol_exec", "ol_check", "ol_verify"];
const ALL_ST = Object.keys(NODES);
// states that have no node: their time shows in the waterfall and tables only
const EXTRA_LABEL = { cl: "Loop bookkeeping", ol: "Runner (other)", look: "Look (runner)", ply: "Between stages", run: "Outside a move" };

export function createPipeline(section) {
  section.innerHTML = `
    <div class="h2">Pipeline <span class="sp"></span><small data-p="note"></small></div>
    <div class="pl-now" data-p="now"></div>
    <div class="pl-diag" data-p="diag"></div>
    <div class="pl-legend" data-p="legend"></div>
    <div class="pl-pick" data-p="pick"></div>
    <div class="pl-detail" data-p="detail"></div>
    <div class="pl-sub">Waterfall of the move <small data-p="wfNote"></small></div>
    <div class="pl-wf" data-p="wf"></div>
    <div class="pl-cols">
      <div><div class="pl-sub">Latency per move <small>exclusive time: every second counts once, for the innermost stage</small></div>
        <div class="ob-tablewrap"><table class="ob-table pl-table"><thead><tr><th>#</th><th>Move</th><th>By</th><th class="r">Total</th>
          <th style="width:38%">What the time was</th><th>Biggest stages</th></tr></thead><tbody data-p="rows"></tbody></table></div></div>
      <div><div class="pl-sub">Accuracy per move <small>mm / deg, from the move's own looks, streams and jaw readings</small></div>
        <div class="ob-tablewrap"><table class="ob-table pl-table"><thead><tr><th>Move</th>
          <th class="r" title="the camera pose from the board against forward kinematics, at the first look of the hop">FK→camera</th>
          <th class="r" title="the camera pose against the tracked prediction, median of the later looks">Track</th>
          <th class="r" title="the camera-measured grasp point against the loop's command (xy / z), worst look">Residual</th>
          <th class="r" title="the piece read against the estimate before that look, worst look">Piece read</th>
          <th class="r" title="jaw: reading minus command at the close (the piece stops it)">Jaw</th>
          <th class="r" title="the closed loop's grasp check: how far the jaw stopped above its command (held at ≥ the need)">Grasp gap</th>
          <th class="r" title="where the post-release look sees the piece, from the square's centre">Landing</th>
          <th class="r" title="the streams' worst joint tracking error (measured minus planned) and the TCP / distal deviation">Tracking</th>
          <th class="r" title="the planner's closest approach to a neighbour (and what the clearance search made of it)">Clearance</th>
        </tr></thead><tbody data-p="acc"></tbody></table></div></div>
    </div>
    <div class="pl-foot" data-p="foot"></div>`;
  const $ = {};
  for (const e of section.querySelectorAll("[data-p]")) $[e.dataset.p] = e;
  let doc = null, skew = 0, selPly = null, selSt = null, pinnedPly = false, lastKey = "";
  try { selSt = localStorage.getItem("pl.st") || null; } catch { /* private window */ }

  const label = st => (doc?.labels?.[st]) || EXTRA_LABEL[st] || (NODES[st] ? NODES[st].l.join(" ") : st);
  const robotSels = () => (doc?.sel || []);
  const moveOf = id => (doc?.moves || []).find(m => m.id === id);
  const selDetail = () => robotSels().find(s => s.id === selPly) || robotSels()[0] || null;

  // ---------------------------------------------------------------- legend
  $.legend.append(...KORDER.map(k => { const s = el("span"); const i = el("i"); i.style.background = KIND[k][1]; s.append(i, KIND[k][0]); return s; }),
    (() => { const s = el("span", "pl-live-key"); s.append(el("i"), "live state"); return s; })());

  // ---------------------------------------------------------------- the diagram
  const svg = sv("svg", { viewBox: "0 0 1240 344", class: "pl-svg", role: "img", "aria-label": "state machine of the game, the closed loop and the open loop" });
  const defs = sv("defs");
  const mk = sv("marker", { id: "pl-arr", viewBox: "0 0 10 10", refX: "9", refY: "5", markerWidth: "7", markerHeight: "7", orient: "auto-start-reverse" });
  mk.append(sv("path", { d: "M0,0 L10,5 L0,10 z", class: "pl-arrhead" }));
  defs.append(mk);
  svg.append(defs);
  // the arm move's two pipelines
  svg.append(sv("rect", { x: 10, y: 100, width: 1220, height: 236, rx: 16, class: "pl-box" }));
  svg.append(sv("text", { x: 24, y: 128, class: "pl-lane" }, "CLOSED LOOP · wrist camera (run_real.hop)"));
  svg.append(sv("text", { x: 24, y: 240, class: "pl-lane" }, "OPEN LOOP · the runner's planner (Session.robot_move)"));
  const line = (d, cls = "pl-edge") => svg.append(sv("path", { d, class: cls, "marker-end": "url(#pl-arr)" }));
  const cx = n => NODES[n].x + NODES[n].w / 2, cy = n => NODES[n].y + NODES[n].h / 2, R = n => NODES[n].x + NODES[n].w, B = n => NODES[n].y + NODES[n].h;
  line(`M${R("engine")},${cy("engine")} H${NODES.arm.x}`);
  line(`M${cx("arm")},${B("arm")} V100`);
  line(`M${R("confirm")},${cy("confirm")} H${NODES.person.x}`);
  line(`M${cx("person")},${NODES.person.y} V8 H${cx("engine")} V${NODES.engine.y}`);
  line(`M${cx("home")},${NODES.home.y} V88 H${cx("confirm")} V${B("confirm")}`);
  for (const lane of [LANE_CL, LANE_OL]) for (let i = 0; i + 1 < lane.length; i++) line(`M${R(lane[i])},${cy(lane[i])} H${NODES[lane[i + 1]].x}`);
  line(`M${R("cl_post")},${cy("cl_post")} H${NODES.home.x}`);
  line(`M${R("ol_verify")},${cy("ol_verify")} H${NODES.home.x}`);
  svg.append(sv("text", { x: cx("pause"), y: 92, class: "pl-hint", "text-anchor": "middle" }, "any stage may stop here"));
  const G = {};
  for (const [st, n] of Object.entries(NODES)) {
    const g = sv("g", { class: "pl-node" + (n.dash ? " dash" : ""), tabindex: "0", role: "button" });
    const r = sv("rect", { x: n.x, y: n.y, width: n.w, height: n.h, rx: 10, class: "bg" });
    const lines = n.l.map((t, i) => sv("text", { x: n.x + n.w / 2, y: n.y + 15 + i * 13, class: "lbl", "text-anchor": "middle" }, t));
    const off = n.l.length > 1 ? 13 : 0;
    const v = sv("text", { x: n.x + n.w / 2, y: n.y + 33 + off, class: "val", "text-anchor": "middle" }, "");
    const sh = sv("text", { x: n.x + n.w / 2, y: n.y + 47 + off, class: "share", "text-anchor": "middle" }, "");
    const bar = sv("g", {});
    const title = sv("title", {}, "");
    g.append(title, r, ...lines, v, sh, bar);
    g.addEventListener("click", () => pickState(st));
    g.addEventListener("keydown", e => { if (e.key === "Enter" || e.key === " ") { e.preventDefault(); pickState(st); } });
    svg.append(g);
    G[st] = { g, v, sh, bar, title, n };
  }
  $.diag.append(svg);

  function pickState(st) {
    selSt = selSt === st ? null : st;
    try { if (selSt) localStorage.setItem("pl.st", selSt); else localStorage.removeItem("pl.st"); } catch { /* ignore */ }
    paint();
  }

  // ---------------------------------------------------------------- render
  function render(d, sk = 0) {
    doc = d; skew = sk;
    const key = JSON.stringify([d?.t_last, d?.current, (d?.moves || []).length, (d?.sel || []).map(s => s.id), d?.file]);
    if (!pinnedPly || !robotSels().some(s => s.id === selPly)) {
      const cur = d?.current?.ply, live = robotSels().find(s => s.id === cur);
      selPly = live ? live.id : robotSels()[0]?.id ?? null;
      pinnedPly = false;
    }
    if (key === lastKey) { tick(); return; }
    lastKey = key;
    paint();
  }

  function paint() {
    const d = doc;
    section.classList.toggle("empty", !d);
    if (!d) {
      $.note.textContent = "";
      $.now.replaceChildren(el("span", "muted", "No traced game yet. Start the game with CL_MAIN=traced_play_loop.py (same arguments) to see every stage here."));
      for (const st of ALL_ST) G[st].g.classList.add("off");
      $.wf.replaceChildren(); $.rows.replaceChildren(); $.acc.replaceChildren(); $.detail.replaceChildren(); $.pick.replaceChildren();
      return;
    }
    $.note.textContent = `${d.file}${d.mode ? " · " + (d.mode === "dry" ? "DRY RUN (twin)" : d.mode === "real" ? "real arm" : d.mode) : ""}${d.live ? " · live" : d.exited ? " · ended" : " · not running"}`;
    renderNow();
    renderPick();
    const det = selDetail();
    const mv = det ? moveOf(det.id) : null;
    const states = det?.states || {};
    const curSt = d.live ? d.current?.st : null;
    // the arm move node: the whole arm move (every state under it), not only its own bookkeeping
    const armIn = det ? Object.entries(states).filter(([k]) => !["engine", "confirm", "person", "pause", "ply", "run"].includes(k)).reduce((a, [, v]) => a + (v.s || 0), 0) : 0;
    for (const st of ALL_ST) {
      const N = G[st];
      let s = st === "ol_check" ? olCheck(det) : states[st];
      if (st === "arm" && armIn > 0) s = { ...(s || {}), s: armIn, share: det.total ? 100 * armIn / det.total : null, kinds: armKinds(det), arm: true };
      const has = s && (s.s > 0.004 || st === "ol_check");
      const last = !has ? d.last?.[st] : null;
      N.g.classList.toggle("off", !has && !last && st !== curSt);
      N.g.classList.toggle("stale", !has && !!last && st !== curSt);
      N.g.classList.toggle("live", st === curSt);
      N.g.classList.toggle("sel", st === selSt);
      N.g.classList.toggle("hot", !!(has && !s.arm && s.share >= 15));
      const cnt = countOf(det, st);
      N.v.textContent = has ? (st === "ol_check" ? s.text : dur(s.s)) : last ? dur(last.s) : "–";
      N.sh.textContent = has ? (st === "ol_check" ? s.sub : `${num(s.share, s.share < 10 ? 1 : 0)} %${s.arm ? " · all stages" : ""}${cnt ? " · ×" + cnt : ""}`)
        : st === curSt ? "now" : last ? `last · ${last.san || "ply " + last.ply}` : "";
      N.bar.replaceChildren();
      if (has && st !== "ol_check") {
        const n = N.n, kd = s.kinds || {}, tot = Object.values(kd).reduce((a, b) => a + b, 0) || 1;
        let x = n.x + 6;
        const w = n.w - 12;
        for (const k of KORDER) {
          if (!kd[k]) continue;
          const ww = w * kd[k] / tot;
          N.bar.append(sv("rect", { x, y: n.y + n.h - 9, width: Math.max(0.5, ww), height: 4, rx: 1.5, fill: KIND[k][1] }));
          x += ww;
        }
      }
      const lastS = d.last?.[st];
      N.title.textContent = `${label(st)}${has && st !== "ol_check" ? `: ${dur(s.s)} (${num(s.share)} % of ${mv?.san || "the move"})` : ""}` +
        (lastS ? `\nlast seen: ${dur(lastS.s)} in ${lastS.san || "ply " + lastS.ply}` : "") + (N.n.note ? `\n(${N.n.note})` : "") + "\nclick for its calculations";
    }
    renderWaterfall(det);
    renderRows();
    renderAcc();
    renderDetail(det);
    $.foot.textContent = `${d.wrapped || 0} functions traced${(d.missing || []).length ? " · not traced: " + d.missing.join("; ") : ""} · ` +
      `the arm's numbers are the ones the code already computes (no extra IK, no servo reads)`;
    tick();
  }

  function armKinds(det) {
    const out = {};
    for (const [k, v] of Object.entries(det?.states || {})) {
      if (["engine", "confirm", "person", "pause", "ply", "run"].includes(k)) continue;
      for (const [kk, vv] of Object.entries(v.kinds || {})) out[kk] = (out[kk] || 0) + vv;
    }
    return out;
  }
  function countOf(det, st) {
    if (!det) return 0;
    const top = det.states?.[st]?.top || [];
    if (st === "cl_look") return (top.find(t => t.n === "look") || {}).c || 0;
    if (st === "cl_servo" || st === "cl_descend") return (top.find(t => t.n === "step") || {}).c || 0;
    return 0;
  }
  function olCheck(det) {
    const acc = moveOf(det?.id)?.acc?.runner_grasp || [];
    if (!acc.length) return null;
    const bad = acc.filter(x => x.ok === false).length;
    return { s: 0.25 * acc.length, share: 0, text: bad ? `${bad} miss` : `${acc.length} held`, sub: acc.map(x => `${num(x.jaw)}° vs ${num(x.plan)}°`).join(", ") };
  }

  function renderNow() {
    const d = doc, c = d.current;
    const parts = [];
    if (d.live && c) {
      const b = el("span", "pl-now-st"); b.append(el("i"), label(c.st)); parts.push(b);
      const t = el("span", "num pl-now-t"); t.dataset.since = c.since; parts.push(t);
      if (c.path?.length) parts.push(el("span", "pl-path", c.path.join(" › ")));
    } else if (d.live) parts.push(el("span", "muted", "running · between spans"));
    else parts.push(el("span", "muted", d.exited ? "The traced run has ended; the last moves stay below." : "The traced process is not running."));
    $.now.replaceChildren(...parts);
  }

  function renderPick() {
    const s = robotSels();
    $.pick.replaceChildren(...(s.length ? [el("span", "muted", "Move:")] : []), ...s.map(x => {
      const m = moveOf(x.id) || {};
      const b = el("button", "pl-pill" + (x.id === selPly ? " on" : ""), `${m.ply != null ? m.ply + ". " : ""}${m.san || "arm move"}${m.open ? " · now" : ""}`);
      b.title = `${m.by ? "by " + m.by + " · " : ""}${dur(m.dur)}`;
      b.onclick = () => { selPly = x.id; pinnedPly = true; paint(); };
      return b;
    }));
  }

  // ---------------------------------------------------------------- waterfall
  function renderWaterfall(det) {
    if (!det || !det.segs?.length) { $.wf.replaceChildren(el("div", "ob-empty", "No arm move traced yet.")); $.wfNote.textContent = ""; return; }
    const m = moveOf(det.id) || {};
    $.wfNote.textContent = `${m.san || ""} · ${dur(det.total)}${m.open ? " · in progress" : ""}`;
    const order = [];
    for (const s of det.segs) if (!order.includes(s.s)) order.push(s.s);
    const LW = 150, W = 1080, RH = 17, top = 20, H = top + order.length * RH + 6;
    const T = Math.max(det.total || 0, ...det.segs.map(s => s.b));
    const x = t => LW + (W - LW - 8) * t / (T || 1);
    const g = sv("svg", { viewBox: `0 0 ${W} ${H}`, class: "pl-wfsvg", role: "img", "aria-label": "waterfall of the move's stages" });
    const step = [0.5, 1, 2, 5, 10, 15, 30, 60, 120, 300].find(s => T / s <= 10) || 600;
    for (let t = 0; t <= T + 1e-6; t += step) {
      g.append(sv("line", { x1: x(t), x2: x(t), y1: top - 4, y2: H - 4, class: "pl-grid" }));
      g.append(sv("text", { x: x(t), y: 12, class: "pl-tick", "text-anchor": "middle" }, t >= 60 ? `${Math.floor(t / 60)}:${String(Math.round(t % 60)).padStart(2, "0")}` : `${t} s`));
    }
    order.forEach((st, i) => {
      const y = top + i * RH;
      const row = sv("g", { class: "pl-wfrow" + (st === selSt ? " sel" : "") });
      row.append(sv("rect", { x: 0, y: y - 1, width: W, height: RH, class: "pl-wfhit" }));
      row.append(sv("text", { x: LW - 8, y: y + 11, class: "pl-wflbl", "text-anchor": "end" }, label(st)));
      for (const s of det.segs) {
        if (s.s !== st) continue;
        const r = sv("rect", { x: x(s.a), y: y + 2, width: Math.max(1, x(s.b) - x(s.a)), height: RH - 5, rx: 2, fill: (KIND[s.k] || KIND.ctl)[1] });
        r.append(sv("title", {}, `${label(st)} · ${s.n} (${(KIND[s.k] || KIND.ctl)[0]}): ${dur(s.b - s.a)} at ${num(s.a)} s`));
        row.append(r);
      }
      row.addEventListener("click", () => pickState(st));
      g.append(row);
    });
    $.wf.replaceChildren(g);
  }

  // ---------------------------------------------------------------- tables
  function renderRows() {
    const rows = (doc.moves || []).slice().reverse();
    const maxT = Math.max(1, ...rows.map(r => r.dur || 0));
    $.rows.replaceChildren(...rows.map(r => {
      const tr = el("tr", (r.id === selPly ? "on " : "") + (robotSels().some(s => s.id === r.id) ? "clk" : ""));
      const who = r.who === "person" ? "person" : (r.by || "arm");
      const bar = el("div", "ob-tbar pl-kbar");
      bar.style.width = Math.max(3, 100 * (r.dur || 0) / maxT) + "%";
      for (const k of KORDER) {
        const v = r.kinds?.[k];
        if (!v) continue;
        const s = el("span"); s.style.flex = String(v); s.style.background = KIND[k][1]; s.title = `${KIND[k][0]}: ${dur(v)}`; bar.append(s);
      }
      const td = el("td"); td.append(bar);
      const top = Object.entries(r.st || {}).filter(([k]) => k !== "ply").slice(0, 3).map(([k, v]) => `${label(k)} ${dur(v)}`).join(" · ");
      tr.append(el("td", "num muted", r.ply != null ? String(r.ply) : ""), el("td", "mv", r.san || r.uci || "–"), el("td", null, who + (r.open ? " · now" : "")),
        el("td", "r num", dur(r.dur)), td, el("td", "pl-top", top));
      if (robotSels().some(s => s.id === r.id)) tr.onclick = () => { selPly = r.id; pinnedPly = true; paint(); };
      return tr;
    }));
  }

  function renderAcc() {
    const rows = (doc.moves || []).filter(r => r.who === "robot").slice().reverse();
    $.acc.replaceChildren(...(rows.length ? rows.map(r => {
      const a = r.acc || {}, L = a.looks || {}, J = (a.jaw || []).find(j => /close/.test(j.what)), gc = (a.grasp_check || [])[0], tr = a.tracking;
      const land = (a.landing || []).map(x => num(x.mm)).join(" / ");
      const worst = tr ? Math.max(...(tr.max_deg || [0])) : null;
      const cl = (a.clearance || [])[0];
      const td = (t, title, cls = "r num") => { const e = el("td", cls, t); if (title) e.title = title; return e; };
      const tro = el("tr", r.id === selPly ? "on" : "");
      tro.append(el("td", "mv", `${r.ply != null ? r.ply + ". " : ""}${r.san || "–"}`),
        td(L.fk_cam_first_mm != null ? mm(L.fk_cam_first_mm) : "–"),
        td(L.cam_track_med_mm != null ? mm(L.cam_track_med_mm) : "–"),
        td(L.cmd_residual_max_mm != null ? `${num(L.cmd_residual_max_mm)} / ${num(L.cmd_residual_z_max_mm)}` : "–", "xy / z mm"),
        td(L.piece_shift_max_mm != null ? mm(L.piece_shift_max_mm) : "–"),
        td(J ? `${num(J.cmd)}→${num(J.read)}°` : (a.runner_grasp || [])[0] ? `${num(a.runner_grasp[0].jaw)}° (plan ${num(a.runner_grasp[0].plan)}°)` : "–"),
        td(gc ? `${num(gc.gap)}° ${gc.held ? "held" : "MISS"}` : (a.runner_grasp || []).length ? (a.runner_grasp.every(x => x.ok) ? "held" : "MISS") : "–"),
        td(land || "–", "mm from the square's centre"),
        td(tr ? `${num(worst)}° · ${num(tr.dev_max_mm, 0)} mm` : "–", tr ? `per joint ${tr.max_deg.map(v => num(v)).join(", ")}° · paced ${num(tr.paced_s)} s · ${tr.clamps || 0} goal clamps` : ""),
        td(cl ? `${num(cl.min_mm)} mm${cl.search?.length ? " (" + cl.search.map(s => `${num(s.from)}→${num(s.to)}`).join(", ") + ")" : ""}` : "–",
          cl ? `closest in the ${cl.where}${cl.twin_place_err_mm != null ? "; the twin lands the piece " + num(cl.twin_place_err_mm) + " mm off" : ""}` : ""));
      return tro;
    }) : [(() => { const t = el("tr"); const c = el("td", "muted", "No arm moves yet."); c.colSpan = 10; t.append(c); return t; })()]));
  }

  // ---------------------------------------------------------------- the calculations of a state
  function kv(pairs) {
    const box = el("div", "pl-kv");
    for (const [k, v] of pairs) if (v != null && v !== "") { box.append(el("span", "k", k), el("span", "v", String(v))); }
    return box;
  }
  function table(head, rows) {
    const t = el("table", "ob-table pl-mini");
    const th = el("tr"); head.forEach((h, i) => th.append(el("th", i ? "r" : null, h)));
    const thead = el("thead"); thead.append(th);
    const tb = el("tbody");
    for (const r of rows) { const tr = el("tr"); r.forEach((c, i) => tr.append(el("td", i ? "r num" : null, c == null ? "–" : String(c)))); tb.append(tr); }
    t.append(thead, tb);
    const w = el("div", "ob-tablewrap"); w.append(t);
    return w;
  }
  function renderDetail(det) {
    const st = selSt;
    if (!st) { $.detail.replaceChildren(el("div", "pl-hintline", "Click a state (or a waterfall row) to see what it calculated and what its time was made of.")); return; }
    const s = det?.states?.[st] || (st === "ol_check" ? det?.states?.ol_exec : null);
    const m = det ? moveOf(det.id) : null;
    const head = el("div", "pl-dhead");
    head.append(el("b", null, label(st)), el("span", "muted", s ? ` · ${dur(s.s)} · ${num(s.share)} % of ${m?.san || "the move"}` : ` · not in ${m?.san || "this move"}`));
    const close = el("button", "ob-toggle", "Close"); close.onclick = () => pickState(st);
    head.append(close);
    const out = [head];
    if (!s) {
      const l = doc.last?.[st];
      out.push(el("div", "pl-hintline", l ? `Last seen in ${l.san || "ply " + l.ply}: ${dur(l.s)} (${num(l.share)} % of that move).` : "Not reached in the traced moves yet."));
      $.detail.replaceChildren(...out);
      return;
    }
    const kd = Object.entries(s.kinds || {}).sort((a, b) => b[1] - a[1]).map(([k, v]) => `${KIND[k]?.[0] || k} ${dur(v)}`).join(" · ");
    out.push(kv([["made of", kd], ["spans", (s.top || []).filter(t => t.s >= 0.005).map(t => `${t.n}${t.c > 1 ? " ×" + t.c : ""} ${dur(t.s)}`).join(" · ")]]));
    const c = s.calc || {};
    const blocks = [];
    if (c.plans || c.ik) {
      blocks.push(["Planning (the twin)", kv([["plans", c.plans ? `${c.plans} · ${dur(c.plan_s)} wall` : null],
        ["IK solves", c.ik ? `${c.ik.solves} · ${num(c.ik.conv_pct)} % converged · residual ${num(c.ik.res_mm, 3)} mm · ${c.ik.evals} residual evals · ${dur(c.ik.s)}` : null]])]);
    }
    if (c.agg) blocks.push(["Hot calls (counted, not traced one by one)", table(["call", "×", "s"], Object.entries(c.agg).map(([k, v]) => [k, v.n, num(v.s, 2)]))]);
    if (c.attempts?.length) blocks.push(["Plan attempts (each a full twin plan)", table(["#", "clearance search", "s", "ok", "twin landing mm", "yaw offset °", "clearance mm"],
      c.attempts.map((a, i) => [i + 1, a.search ? "on" : "off (plain)", num(a.s), a.ok ? "ok" : "failed", num(a.twin_err_mm), num(a.yaw_off, 0), num(a.clear_mm)]))]);
    if (c.placement?.length) blocks.push(["Placement retries (twin landing over 3 mm: re-plan with other put-down headings)", kv(c.placement.map((p, i) => [`#${i + 1}`, `${dur(p.s)} of re-planning · kept the ${num(p.err_mm)} mm one · tried ${p.tries || "–"}`]))]);
    if (c.search?.length) blocks.push(["Clearance search", table(["what", "from mm", "to mm", "chosen", "work", "budget", "s"],
      c.search.map(x => [x.what, num(x.from, 2), num(x.to, 2), x.chosen, x.evals, x.budget, num(x.s)]))]);
    if (c.not_worse?.length) blocks.push(["Not-worse check (searched vs plain plan, measured on the stream)", kv(c.not_worse.map(x => ["kept " + x.kept, `${x.why} · searched ${num(x.searched_mm, 2)} mm, plain ${num(x.plain_mm, 2)} mm · ${dur(x.s)}`]))]);
    if (c.measure?.length) blocks.push(["Clearance measured on the executed stream", kv(c.measure.map((x, i) => [`#${i + 1}`, `${num(x.min_mm, 2)} mm · ${dur(x.s)}`]))]);
    if (c.clear?.length) blocks.push(["Plans and their clearance", table(["plan", "ticks", "planned s", "plan s", "wall s", "closest mm", "where"],
      c.clear.map(x => [x.plan, x.ticks, num(x.planned_s), num(x.plan_s), num(x.wall_s), num(x.min_mm, 1), x.where]))]);
    if (c.topp?.length || c.cap?.length) blocks.push(["Timing", kv([...(c.topp || []).map(x => ["TOPP", `${num(x.old)} s → ${num(x.new)} s (${dur(x.s)} to compute)`]),
      ...(c.cap || []).map(x => ["speed cap", `x${num(x.scale, 2)} · +${dur(x.stretch_s)} of motion`])])]);
    if (c.streams?.length) blocks.push(["Streams (the arm moving)", table(["plan", "planned s", "expected s", "actual s", "scale", "paced s", "worst joint °", "dev mm", "jaw °", "goal clamps"],
      c.streams.map(x => [x.plan, num(x.planned), num(x.expected), num(x.actual), num(x.scale, 2), num(x.paced), x.track ? `${num(Math.max(...x.track))} (${["pan", "lift", "elbow", "flex", "roll"][x.track.indexOf(Math.max(...x.track))]})` : "–", num(x.dev), num(x.jaw_track), x.clamps ? `${x.clamps} (${num(x.clamp_deg)}°)` : "0"]))]);
    if (c.looks?.length) blocks.push(["Looks (frames · corner net · board fit · piece net · log)", table(["look", "s", "frames", "frame s", "corners s", "fit s", "piece s", "log s", "cam vs pred mm", "residual mm", "Δz mm", "piece Δ mm", "rms px"],
      c.looks.map(x => [x.tag + (x.board === false ? " (no board)" : ""), num(x.s, 2), `${x.ok ?? "–"}/${x.frames ?? "–"}`, num(x.frame_s, 2), num(x.corner_s, 2), num(x.fit_s, 2), num(x.piece_s, 2), num(x.io_s, 2), num(x.cam_mm), num(x.res_mm), num(x.res_dz), num(x.piece_mm), num(x.rms, 2)]))]);
    if (c.steps?.length) blocks.push(["Servo / descent steps", table(["#", "step mm", "Δz mm", "s", "settle s"], c.steps.map((x, i) => [i + 1, num(x.step), num(x.dz), num(x.s, 2), num(x.settle, 2)]))]);
    if (c.jaw?.length) blocks.push(["Jaw", table(["what", "cmd °", "read °", "read − cmd °", "s", "arm moved °"], c.jaw.map(x => [x.what, num(x.cmd), num(x.read), num(x.d), num(x.s, 2), num(x.arm_moved, 2)]))]);
    if (c.checks?.length) blocks.push(["Grasp check", kv(c.checks.map((x, i) => [`#${i + 1} ${x.held ? "held" : "MISSED"}`, `${num(x.gap)}° above the command (needs ${num(x.need)}°) · ${x.why}`]))]);
    if (c.post?.length) blocks.push(["Post-release look", kv(c.post.map((x, i) => [`#${i + 1}`, `${num(x.mm)} mm off the centre (${(x.err || []).map(v => num(v)).join(", ")}) · ${x.reads ?? "–"} reads`]))]);
    if (c.hop?.length) blocks.push(["Hops", table(["hop", "ok", "stage", "s", "landing mm", "why"], c.hop.map(x => [`${x.from}→${x.to}`, x.ok ? "done" : "stopped", x.stage, num(x.s), num(x.land_mm), x.why || ""]))]);
    if (c.engine?.length) blocks.push(["Engine", kv(c.engine.map(x => [x.move || "?", `${dur(x.s)} (limit ${x.limit} s)`]))]);
    if (c.rejected?.length) blocks.push(["Rejected by validation", kv(c.rejected.map((x, i) => [`#${i + 1}`, `${x.n} problems`]))]);
    for (const [t, b] of blocks) { const box = el("div", "pl-block"); box.append(el("div", "pl-bt", t), b); out.push(box); }
    if (!blocks.length) out.push(el("div", "pl-hintline", "No calculations recorded for this state (waits and bookkeeping only)."));
    $.detail.replaceChildren(...out);
  }

  // ---------------------------------------------------------------- every second
  function tick() {
    for (const e of section.querySelectorAll("[data-since]")) {
      const t = parseFloat(e.dataset.since);
      e.textContent = isFinite(t) ? "for " + dur(Math.max(0, Date.now() / 1000 - (t + skew))) : "";
    }
  }
  paint();
  return { render, tick };
}
