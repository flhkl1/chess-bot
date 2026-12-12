// The Observe tab: what the robot runs, which planner, the stage of the move, the cameras (live, else the newest saved frames).
// Data: Firestore observe/{current,history,log,live,board,trace,frame_wrist,frame_overhead,frame_side}, written by observe.py on the robot PC
// (observe/board: the board-state service's newest read of the board from the cameras; observe/eval: Stockfish on its tracked
// position while the toggle in observe/controls is on). control(key, value) writes observe/controls.
// createObserve(root, subscribe, beat): subscribe(name, onData, onError) -> unsubscribe; beat(on) writes this person's heartbeat
// (observe_watch/{uid}: observe.py sends live camera frames only while someone watches). Both only while the tab is open and visible.

import { createPipeline } from "./pipeline.js";

const STATE = {
  IDLE: ["Idle", "#8f8d86", "rgba(143,141,134,.10)"],
  STARTING: ["Starting", "#8db8f0", "rgba(57,135,229,.16)"],
  PLANNING: ["Planning", "#a99ff0", "rgba(144,133,233,.20)"],
  MOVING: ["Moving", "#5aa0ee", "rgba(57,135,229,.24)"],
  LOOKING: ["Looking", "#2fd29a", "rgba(25,158,112,.24)"],
  WAITING: ["Waiting for a person", "#f26b6b", "rgba(208,59,59,.30)"],
  COOLING: ["Cooling down", "#fab219", "rgba(250,178,25,.20)"],
  STOPPED: ["Stopped", "#ec835a", "rgba(236,131,90,.22)"],
  FINISHING: ["Finishing", "#8f8d86", "rgba(143,141,134,.12)"],
};
const MODE_C = { loop: "var(--c-loop)", slow: "var(--c-slow)", fast: "var(--c-fast)" };
const BY_C = { loop: "var(--c-loop)", planner: "var(--c-slow)", "loop+planner": "var(--c-slow)", "fast mover": "var(--c-fast)", person: "#8f8d86", "loop+person": "#8f8d86" };
const BY_LABEL = { loop: "loop", planner: "planner", "loop+planner": "loop + planner", "fast mover": "fast mover", person: "person", "loop+person": "loop + person" };
const GLYPH = { k: "♚", q: "♛", r: "♜", b: "♝", n: "♞", p: "♟" };
const HOLLOW = { k: "♔", q: "♕", r: "♖", b: "♗", n: "♘", p: "♙" };
const glyphText = p => p ? (p === p.toUpperCase() ? HOLLOW : GLYPH)[p.toLowerCase()] + "\uFE0E" : "";
const SERVO = ["shoulder pan", "shoulder lift", "elbow", "wrist flex", "wrist roll", "gripper"];
const EV_ICON = { good: "✓", bad: "✕", stop: "■", pause: "!", warn: "!", hot: "▲", handoff: "⇄", move: "▸", run: "●", info: "·" };
const CAMS = ["wrist", "overhead", "side"];

const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
function pieceOn(b, sq) {
  if (!b?.fen || !sq) return null;
  const rows = b.fen.split(" ")[0].split("/"), row = rows[8 - +sq[1]] || "";
  let f = 0;
  for (const ch of row) { if (/\d/.test(ch)) f += +ch; else { if (f === "abcdefgh".indexOf(sq[0])) return ch; f++; } }
  return null;
}
const glyph = p => (GLYPH[(p || "").toLowerCase()] || "") + "︎";

function dur(s) {
  if (s == null || !isFinite(s)) return "";
  s = Math.max(0, s);
  if (s < 10) return s.toFixed(1) + " s";
  if (s < 60) return Math.round(s) + " s";
  if (s < 3600) return `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
  return `${Math.floor(s / 3600)} h ${Math.floor(s / 60) % 60} min`;
}
function ago(s) {
  if (s == null || !isFinite(s)) return "";
  s = Math.max(0, Math.round(s));
  return s < 60 ? `${s} s ago` : s < 3600 ? `${Math.floor(s / 60)} min ago` : s < 86400 ? `${Math.floor(s / 3600)} h ${Math.floor(s / 60) % 60} min ago` : `${Math.floor(s / 86400)} d ago`;
}
const hhmm = (t, sec = false) => new Date(t * 1000).toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", hourCycle: "h23", ...(sec ? { second: "2-digit" } : {}) });

const TEMPLATE = `
<div class="ob-offline" data-r="offline" hidden></div>
<section class="ob-pause" data-r="pause" hidden>
  <div class="ob-pause-icon">!</div>
  <div><div class="ob-pause-title" data-r="pauseTitle">WAITING FOR A PERSON · THE ROBOT IS BLOCKED</div>
    <div class="ob-pause-text" data-r="pauseText"></div><div class="ob-pause-sub" data-r="pauseSub"></div></div>
  <div class="ob-pause-timer"><small>waiting</small><span data-r="pauseTimer"></span></div>
</section>
<section class="card ob-hero" data-r="hero">
  <div>
    <div class="ob-state"><span class="ob-glyph"></span><span class="ob-state-word" data-r="stateWord">Connecting…</span></div>
    <div class="ob-state-detail"><span data-r="stateDetail"></span> <span class="el" data-r="stateEl"></span></div>
    <div class="ob-badges"><span class="ob-mode none" data-r="mode">No planner running</span><span class="ob-chip dry" data-r="dry" hidden>DRY RUN · twin only</span>
      <span class="ob-mode" data-r="mode2" style="--mc:var(--c-slow)" hidden>Open loop: slow planner · this move</span>
      <span class="ob-chip" data-r="sub" hidden></span><span class="ob-chip" data-r="phase" hidden></span></div>
    <div class="ob-handoff" data-r="handoff" hidden><span class="arrow">⇄</span><span data-r="handoffText"></span></div>
  </div>
  <div class="ob-hero-move" data-r="moveBox">
    <div class="ob-move-label" data-r="moveLabel">Current move</div>
    <div class="ob-move-piece none" data-r="movePiece">–</div>
    <div class="ob-move-uci" data-r="moveUci">–</div>
    <div class="ob-move-meta" data-r="moveMeta"></div>
    <div class="ob-move-foot" data-r="moveFoot"></div>
  </div>
  <div class="ob-runline" data-r="runline"></div>
</section>
<section class="card" data-r="stepCard">
  <div class="h2">Stage of the move <span class="sp"></span><small data-r="stepHint"></small></div>
  <ol class="ob-steps" data-r="steps"></ol>
  <div class="ob-stage-note" data-r="stageNote"></div>
</section>
<section class="card ob-pipe" data-r="pipe"></section>
<div class="ob-grid">
  <div class="ob-col">
    <section class="card">
      <div class="h2">Cameras <span class="sp"></span><small data-r="camsNote"></small></div>
      <div class="ob-cams" data-r="cams"></div>
    </section>
    <section class="card">
      <div class="h2">Board state <span class="sp"></span><small data-r="bsNote"></small></div>
      <div class="ob-bs-stale" data-r="bsStale" hidden></div>
      <div class="ob-sf off" data-r="sf">
        <label class="ob-sf-toggle" title="Stockfish 16 at Elo 2500 on the tracked position: one ~1 s search per new position, on the robot PC at low priority">
          <input type="checkbox" data-r="sfToggle"><span class="sw"></span><span>Stockfish 2500</span></label>
        <div class="ob-sf-bar" data-r="sfBar" title="White's share (from the evaluation)"><div class="w" data-r="sfBarW"></div></div>
        <div class="ob-sf-num" data-r="sfNum">–</div>
        <div class="ob-sf-body" data-r="sfBody">Off. Turn it on to evaluate the tracked position.</div>
      </div>
      <div data-r="bs"><div class="ob-empty">Waiting for the board-state service (it reads the board from the cameras every few seconds).</div></div>
    </section>
    <section class="card">
      <div class="h2">Moves <span class="sp"></span><span class="ob-legend"><span><i class="ob-dot" style="background:var(--orange)"></i>planning</span>
        <span><i class="ob-dot" style="background:var(--blue)"></i>motion</span><span><i class="ob-dot" style="background:#55544f"></i>looks, reads, waits</span></span></div>
      <div class="ob-tablewrap"><table class="ob-table">
        <thead><tr><th>#</th><th>Move</th><th>By</th><th class="r hide-sm">Try</th><th style="width:30%">Where the time went</th><th class="r">Total</th>
          <th>Result</th><th class="r hide-sm">Place err</th></tr></thead>
        <tbody data-r="rows"></tbody></table></div>
      <div class="ob-empty" data-r="rowsEmpty">No moves in this run yet.</div>
    </section>
    <section class="card"><div class="h2">Events</div><ul class="ob-events" data-r="events"></ul></section>
  </div>
  <div class="ob-col">
    <section class="card"><div class="h2">Board <span class="sp"></span><small data-r="boardSrc"></small></div><div data-r="board"></div></section>
    <section class="card"><div class="h2">This run</div><div class="ob-tiles" data-r="tiles"></div><div data-r="byBox"></div></section>
    <section class="card"><div class="h2">Servo temperatures <span class="sp"></span><small data-r="tempsAt"></small></div><div class="ob-temps" data-r="temps"></div></section>
    <section class="card"><div class="h2">Arm and processes</div><div class="ob-kv" data-r="sys"></div></section>
  </div>
</div>
<section class="card"><div class="h2">Log <span class="sp"></span><small data-r="logName"></small><button class="ob-toggle" data-r="logToggle">Hide</button></div>
    <pre class="ob-log" data-r="log"></pre></section>
<div class="ob-foot"><span data-r="pubLine"></span><span>Read-only: nothing here moves the arm. Cameras: the run's own frames, or short grabs while no program uses them.</span></div>`;

export function createObserve(root, subscribe, beat = () => {}, control = null) {
  root.classList.add("ob");
  root.innerHTML = TEMPLATE;
  const $ = {};
  for (const e of root.querySelectorAll("[data-r]")) $[e.dataset.r] = e;
  const pipe = createPipeline($.pipe);       // the Pipeline card (observe/trace): its own module
  let cur = null, hist = null, skew = 0, subs = [], live = false, lastKeys = {}, liveStep = null;
  const frames = {};
  let liveDoc = null, beatTimer = 0, bsDoc = null, ctlDoc = null, evalDoc = null, sfPending = null;
  let logOpen = true;
  try { logOpen = localStorage.getItem("ob.log") !== "0"; } catch { /* private window */ }

  // camera tiles
  const tiles = {};
  for (const cam of CAMS) {
    const t = el("div", "ob-cam" + (cam === "wrist" ? " big" : ""));
    const a = el("img"), b = el("img");
    a.alt = b.alt = `${cam} camera frame`;
    const empty = el("div", "empty", `No ${cam} frame yet`);
    const tag = el("div", "tagname", cam);
    const cap = el("div", "cap"), ct = el("span", "t"), age = el("span", "age");
    cap.append(ct, age);
    t.append(a, b, empty, tag, cap);
    cap.hidden = true;
    $.cams.append(t);
    tiles[cam] = { t, imgs: [a, b], front: 0, empty, cap, ct, age, url: null, mtime: null, run: null, key: null, live: false };
  }
  $.camnote = el("p", "ob-camnote", "");
  $.cams.append($.camnote);

  const pcToLocal = t => t == null ? null : t + skew;
  const since = t => t == null ? null : Date.now() / 1000 - pcToLocal(t);

  // ---------------------------------------------------------------- current
  function renderCurrent(c) {
    cur = c;
    if (c?.at?.toMillis && c.pc_now) skew = c.at.toMillis() / 1000 - c.pc_now;
    live = !!c?.live;
    if (!c) { $.stateWord.textContent = "No data yet"; $.stateDetail.textContent = "The publisher (chessbot-observe on the robot PC) has not written anything."; return; }
    const h = c.hero || {}, st = STATE[h.state] || STATE.IDLE;
    root.dataset.state = h.state || "IDLE";
    root.style.setProperty("--st", st[1]);
    root.style.setProperty("--st-glow", st[2]);
    $.stateWord.textContent = h.state === "WAITING" && c.pause?.kind === "your_move" ? "Your move" : st[0];
    const run = c.run || {};
    let detail = h.detail || "";
    if (!live) detail = run.name ? "No robot program is running." : "No robot program is running, and no run log was found.";
    else if (h.state === "WAITING" && c.pause) detail = c.pause.kind === "your_move" ? "The camera watches the board for your move." : "Paused until a person answers (see the banner).";
    $.stateDetail.textContent = detail;
    $.stateEl.dataset.since = live && h.since ? h.since : "";

    // planner badge
    const m = c.mode || {};
    if (m.key) {
      $.mode.className = "ob-mode";
      $.mode.style.setProperty("--mc", MODE_C[m.key] || "#555");
      $.mode.textContent = (live ? "" : "Last run: ") + m.label;
    } else {
      $.mode.className = "ob-mode none";
      $.mode.style.removeProperty("--mc");
      $.mode.textContent = live ? "Unknown planner" : "No planner running";
    }
    $.dry.hidden = !m.dry;
    $.sub.hidden = !m.sub; $.sub.textContent = m.sub || "";
    $.phase.hidden = !(live && m.phase); $.phase.textContent = m.phase ? "joint phase: " + m.phase : "";
    const ho = m.handoff;
    $.handoff.hidden = !ho;
    $.mode2.hidden = !(ho && live);
    if (ho) {
      $.handoffText.replaceChildren(el("b", null, `The closed loop handed ${ho.uci} to the open-loop slow planner`), document.createTextNode(` (Session.robot_move): ${ho.why}`));
    }
    renderMove(c);
    renderSteps(c.move);
    renderRunline(c);
    renderPause(c.pause);
    renderBoard(c.board);
    renderTiles(c.stats);
    renderTemps(c.temps);
    renderSys(c);
    $.pubLine.dataset.at = c.at?.toMillis ? c.at.toMillis() / 1000 : "";
    tick();
  }

  function renderMove(c) {
    const mv = c.move, done = !mv || mv.done || !live;
    const next = c.next;
    const show = live && done && next?.uci ? { uci: next.uci, ply: next.ply, piece: pieceOn(c.board, next.uci.slice(0, 2)), upcoming: true } : mv;
    $.moveLabel.textContent = !mv && !next ? "Current move" : (live && !done) ? "Current move" : (live && next?.uci) ? "Next move" : "Last move";
    if (!show || !show.uci) {
      $.movePiece.className = "ob-move-piece none"; $.movePiece.textContent = "–";
      $.moveUci.textContent = mv && !mv.uci ? "move…" : "–";
      $.moveMeta.textContent = live ? "waiting for the run to start a move" : "";
      $.moveFoot.replaceChildren();
      return;
    }
    const pc = show.piece;
    $.movePiece.className = "ob-move-piece" + (pc ? (pc === pc.toUpperCase() ? " w" : "") : " none");
    $.movePiece.textContent = pc ? glyph(pc) : "?";
    const u = show.uci;
    $.moveUci.replaceChildren(document.createTextNode(u.slice(0, 2)), el("span", "to", "→"), document.createTextNode(u.slice(2, 4) + (u[4] ? "=" + u[4].toUpperCase() : "")));
    const bits = [];
    if (show.san && show.san !== u) bits.push(show.san);
    const pname = show.piece_name || { k: "king", q: "queen", r: "rook", b: "bishop", n: "knight", p: "pawn" }[(pc || "").toLowerCase()];
    if (pname) bits.push((pc && pc === pc.toUpperCase() ? "white " : "black ") + pname);
    if (show.ply != null) bits.push("ply " + show.ply);
    if (show.try > 1) bits.push("try " + show.try);
    if (show.upcoming) bits.push("starting next");
    $.moveMeta.textContent = bits.join(" · ");
    const foot = [];
    if (!show.upcoming && mv) {
      if (mv.by) { const b = el("span", "ob-chip"); b.append(el("span", "ob-by", BY_LABEL[mv.by] || mv.by)); b.firstChild.style.setProperty("--bc", BY_C[mv.by] || "#6d6c66"); foot.push(b); }
      if (live && !mv.done && mv.since) { const t = el("span", "ob-chip num"); t.dataset.since = mv.since; t.dataset.prefix = "move "; foot.push(t); }
      if (mv.plan_s) foot.push(el("span", "ob-chip num", `planned ${dur(mv.plan_s)} · motion ${dur(mv.motion_s)}`));
      for (const hp of mv.hops || []) foot.push(el("span", "ob-chip", `hop ${hp.frm}→${hp.to}: ${hp.ok ? "done" : "stopped"}${hp.err_mm != null ? " · " + hp.err_mm + " mm" : ""}`));
      if (mv.err_mm != null && !(mv.hops || []).length) foot.push(el("span", "ob-chip", `placed ${mv.err_mm} mm off centre`));
    }
    $.moveFoot.replaceChildren(...foot);
  }

  function renderSteps(mv) {
    const key = JSON.stringify([mv?.stages, live]);
    if (key === lastKeys.steps) return;
    lastKeys.steps = key;
    const stages = mv?.stages || [];
    $.stepCard.hidden = !mv;
    if (!mv) return;
    $.stepHint.textContent = mv.planner ? "the open-loop planner's part shows by its joint phases" : live ? "" : "last move of the run";
    const lis = stages.map((s, i) => {
      let stCls = s.st;
      if (!live && stCls === "live") stCls = "done";
      const li = el("li", "ob-step " + stCls);
      const node = el("div", "node", stCls === "bad" ? "✕" : (stCls === "done" || stCls === "skip") ? "✓" : String(i + 1));
      const tm = el("div", "tm num");
      if (stCls === "live" && s.t0 != null) tm.dataset.since = s.t0;
      else if (s.t0 != null && s.t1 != null && s.t1 - s.t0 >= 0.1) tm.textContent = dur(s.t1 - s.t0);
      li.title = s.note ? `${s.label}: ${s.note}` : s.label;
      li.append(node, el("div", "lbl", s.label), tm);
      return li;
    });
    $.steps.replaceChildren(...lis);
    const liveI = stages.findIndex(s => s.st === "live");
    let focusI = liveI >= 0 ? liveI : stages.map(s => s.st).lastIndexOf("bad");
    if (focusI < 0) focusI = Math.max(stages.map(s => s.st).lastIndexOf("done"), 0);
    const bad = stages.filter(s => s.st === "bad");
    const note = [];
    if (liveI >= 0 && live) {
      note.push(el("span", "k", "Now:"), el("b", null, stages[liveI].label));
      if (stages[liveI].note) note.push(el("span", null, stages[liveI].note));
    } else if (stages.some(s => s.note)) {
      const lastNote = [...stages].reverse().find(s => s.note && s.st !== "todo");
      if (lastNote && lastNote.st !== "bad") note.push(el("span", "k", lastNote.label + ":"), el("span", null, lastNote.note));
    }
    for (const b of bad) note.push(el("span", null, `✕ ${b.label}${b.note ? ": " + b.note : ""}`));
    $.stageNote.replaceChildren(...note);
    if (focusI !== liveStep) {
      liveStep = focusI;
      const li = lis[focusI], box = $.steps;
      if (box.scrollWidth > box.clientWidth + 4) box.scrollTo({ left: li.offsetLeft - box.clientWidth / 2 + li.offsetWidth / 2, behavior: "smooth" });
    }
  }

  function renderRunline(c) {
    const r = c.run;
    const parts = [];
    if (!r) { $.runline.replaceChildren(el("span", null, "No run log found in run_logs, yuan-closed-loop/out or the scratchpad.")); return; }
    const oc = r.outcome || {};
    const ocText = { running: "RUNNING", done: "FINISHED", stopped: "STOPPED", failed: "FAILED", ended: "ENDED" }[oc.kind] || "";
    if (ocText) parts.push(el("span", "ob-outcome " + (oc.kind || "ended"), ocText));
    const name = el("span"); name.append(live ? "Run " : "Last run ", el("b", null, r.name));
    parts.push(name);
    if (r.title) parts.push(el("span", null, r.title));
    if (r.started) parts.push(el("span", "num", "started " + hhmm(pcToLocal(r.started))));
    if (live && r.started) { const s = el("span", "num"); s.dataset.since = r.started; s.dataset.prefix = "running "; parts.push(s); }
    if (!live && r.last_line) { const s = el("span", "num"); s.dataset.ago = r.last_line; s.dataset.prefix = "last line "; parts.push(s); }
    if (!live && oc.text) parts.push(el("span", null, oc.text));
    $.runline.replaceChildren(...parts);
    $.runline.title = [r.log && "log " + r.log, r.rec_dir && "recording " + r.rec_dir, r.out_dir && "wrist frames " + r.out_dir].filter(Boolean).join("\n");
  }

  function renderPause(p) {
    $.pause.hidden = !(p && live);
    if (!p || !live) return;
    $.pause.classList.toggle("your-move", p.kind === "your_move");
    $.pauseTitle.textContent = p.kind === "your_move" ? "YOUR MOVE · THE ROBOT WAITS FOR THE BOARD" : "WAITING FOR A PERSON · THE ROBOT IS BLOCKED";
    $.pauseText.textContent = p.text;
    $.pauseSub.textContent = p.sub || (p.kind === "enter" ? "The run reads its answer on stdin (Enter / r / q): answer in the terminal that runs it, or its FIFO." : "");
    $.pauseTimer.dataset.since = p.since || "";
  }

  function renderBoard(b) {
    const key = JSON.stringify(b);
    if (key === lastKeys.board) return;
    lastKeys.board = key;
    if (!b?.fen) { $.board.replaceChildren(el("div", "ob-empty", "No position in the log yet (a GAME / PNP line, the run's FEN or its JSON gives one).")); $.boardSrc.textContent = ""; return; }
    const pos = {};
    b.fen.split(" ")[0].split("/").forEach((row, ri) => {
      let f = 0;
      for (const ch of row) { if (/\d/.test(ch)) f += +ch; else { pos["abcdefgh"[f] + (8 - ri)] = ch; f++; } }
    });
    const last = b.last ? [b.last.slice(0, 2), b.last.slice(2, 4)] : [], now = b.cur ? [b.cur.slice(0, 2), b.cur.slice(2, 4)] : [];
    const wrap = el("div", "ob-boardwrap"), ranks = el("div", "ob-ranks"), grid = el("div", "ob-board-grid"), files = el("div", "ob-files");
    for (let r = 8; r >= 1; r--) {
      ranks.append(el("span", null, String(r)));
      for (let f = 0; f < 8; f++) {
        const sq = "abcdefgh"[f] + r, p = pos[sq];
        const d = el("div", "ob-sq " + ((f + r) % 2 ? "d" : "l") + (last.includes(sq) ? " last" : "") + (now.includes(sq) ? " cur" : ""));
        d.title = sq + (p ? " " + p : "");
        if (p) d.append(el("span", "pc" + (p === p.toUpperCase() ? " w" : ""), glyph(p)));
        grid.append(d);
      }
    }
    for (const f of "abcdefgh") files.append(el("span", null, f));
    wrap.append(ranks, grid, files);
    const note = el("div", "ob-boardnote");
    note.append(el("span", null, [b.last && `last move ${b.last}`, b.cur && `now moving ${b.cur.slice(0, 2)}→${b.cur.slice(2, 4)}`].filter(Boolean).join(" · ")),
      el("span", null, "blue: last move · green: the move in progress"));
    $.board.replaceChildren(wrap, note, el("div", "ob-fen", b.fen));
    $.boardSrc.textContent = b.src ? "from " + b.src : "";
  }

  function renderTiles(s) {
    const key = JSON.stringify(s);
    if (key === lastKeys.tiles) return;
    lastKeys.tiles = key;
    if (!s) { $.tiles.replaceChildren(); $.byBox.replaceChildren(); return; }
    const tile = (v, k, small) => { const t = el("div", "ob-tile"), vv = el("div", "v num", v); if (small) vv.append(el("small", null, small)); t.append(vv, el("div", "k", k)); return t; };
    $.tiles.replaceChildren(
      tile(String(s.ok), "arm moves done", ` / ${s.moves}${s.planned ? " · " + s.planned + " planned" : ""}`),
      tile(String(s.missed), "misses / retries"),
      tile(s.err_mm != null ? String(s.err_mm) : "–", "mean place error", s.err_mm != null ? " mm" : ""),
      tile(String(s.failed), "failed / board off"));
    const by = Object.entries(s.by || {}).filter(([, n]) => n > 0);
    const total = by.reduce((a, [, n]) => a + n, 0);
    if (!total) { $.byBox.replaceChildren(); return; }
    const bar = el("div", "ob-byrow"), leg = el("div", "ob-bylegend");
    for (const [k, n] of by) {
      const sp = el("span"); sp.style.width = (100 * n / total) + "%"; sp.style.background = BY_C[k] || "#6d6c66"; sp.title = `${BY_LABEL[k] || k}: ${n}`;
      bar.append(sp);
      const l = el("span"), d = el("i", "ob-dot"); d.style.background = BY_C[k] || "#6d6c66"; l.append(d, `${BY_LABEL[k] || k} ${n}`); leg.append(l);
    }
    $.byBox.replaceChildren(bar, leg);
  }

  function renderTemps(t) {
    const key = JSON.stringify(t);
    if (key === lastKeys.temps) return;
    lastKeys.temps = key;
    if (!t?.c?.length) { $.temps.replaceChildren(el("div", "ob-temps-note", "No reading yet: they come from the run's joints.jsonl (or a HOT line).")); $.tempsAt.textContent = ""; return; }
    const rows = t.c.map((v, i) => {
      const r = el("div", "ob-temp" + (v >= 50 ? " hot" : v >= 45 ? " warm" : ""));
      const bar = el("div", "bar"), fill = el("i"), mark = el("b");
      fill.style.width = Math.min(100, Math.max(2, (v - 20) / 50 * 100)) + "%";
      mark.style.left = ((50 - 20) / 50 * 100) + "%"; mark.title = "50 °C: the runs park and wait";
      bar.append(fill, mark);
      r.append(el("span", "n", SERVO[i] || "servo " + (i + 1)), bar, el("span", "v", `${v >= 50 ? "▲ " : ""}${v} °C`));
      return r;
    });
    $.temps.replaceChildren(...rows, el("div", "ob-temps-note", "Red line: 50 °C, where the runs park until 42 °C. ▲ = hot."));
    $.tempsAt.dataset.ago = t.at || "";
    $.tempsAt.dataset.prefix = t.src === "log" ? "HOT line · " : "joints.jsonl · ";
    if (!t.at) $.tempsAt.textContent = "from the last run";
  }

  function renderSys(c) {
    const key = JSON.stringify([c.lock, c.procs, c.run?.source, c.run?.log, c.run?.rec_dir, c.run?.out_dir, c.run?.cmd]);
    if (key === lastKeys.sys) return;
    lastKeys.sys = key;
    const kv = [];
    const add = (k, v) => { kv.push(el("span", "k", k)); const vv = el("span", "v"); if (typeof v === "string") vv.textContent = v; else vv.append(v); kv.push(vv); };
    const L = c.lock || {};
    const lk = el("span", "ob-lock " + (L.held ? "held" : L.held === false ? "free" : ""), L.held ? `held by pid ${L.pid}` : L.held === false ? "free" : "unknown");
    const lockBox = el("span"); lockBox.append(lk);
    if (L.held && L.cmd) { lockBox.append(el("br"), el("code", null, L.cmd)); }
    add("Arm lock", lockBox);
    if ((c.procs || []).length) for (const p of c.procs) {
      const b = el("span"); b.append(el("b", null, `${p.script}.py`), ` pid ${p.pid} · ${MODE_LABEL_SHORT[p.mode] || p.mode}`, el("br"), el("code", null, p.cmd));
      add("Running", b);
    } else add("Running", "no robot program");
    const r = c.run || {};
    if (r.source) add("Source", r.source);
    if (r.log) add("Log", el("code", null, r.log));
    if (r.rec_dir) add("Recording", el("code", null, r.rec_dir));
    if (r.out_dir) add("Wrist frames", el("code", null, r.out_dir));
    $.sys.replaceChildren(...kv);
  }
  const MODE_LABEL_SHORT = { loop: "closed loop", slow: "slow planner", fast: "fast mover" };

  // ---------------------------------------------------------------- history
  function renderHistory(h) {
    hist = h;
    const key = JSON.stringify([h, live, cur?.move?.ply, cur?.move?.uci]);
    if (key === lastKeys.hist) return;
    lastKeys.hist = key;
    const rows = (h?.moves || []).slice(-40).reverse();
    $.rowsEmpty.hidden = rows.length > 0;
    const maxT = Math.max(1, ...rows.map(r => r.total_s || ((r.plan_s || 0) + (r.motion_s || 0))));
    $.rows.replaceChildren(...rows.map(r => {
      const tr = el("tr");
      const mv = el("td", "mv", r.uci ? `${r.uci.slice(0, 2)}→${r.uci.slice(2)}` : "–");
      if (r.san && r.san !== r.uci) mv.append(el("small", null, r.san));
      if (r.piece) { const g = el("span", "pcg", glyphText(r.piece)); g.title = (r.piece === r.piece.toUpperCase() ? "white " : "black ") + r.piece.toLowerCase(); mv.prepend(g); }
      const by = el("td"), bys = el("span", "ob-by", BY_LABEL[r.by] || r.by || "?"); bys.style.setProperty("--bc", BY_C[r.by] || "#6d6c66"); by.append(bys);
      const tb = el("td"), bar = el("div", "ob-tbar");
      const P = r.plan_s || 0, M = r.motion_s || 0, T = r.total_s || 0, O = Math.max(0, T - P - M);
      if (P + M + O > 0) {
        const W = (P + M + O) / maxT * 100;
        bar.style.width = Math.max(4, W) + "%";
        for (const [cls, v, nm] of [["p", P, "planning"], ["m", M, "motion"], ["o", O, "looks, reads, waits"]]) {
          if (v <= 0) continue;
          const s = el("span", cls); s.style.flex = String(v); s.title = `${nm}: ${dur(v)}`; bar.append(s);
        }
        tb.title = `planning ${dur(P)} · motion ${dur(M)}${T ? " · other " + dur(O) + " · total " + dur(T) : ""}${T && P + M > T ? " (dry run: the motion was not waited for)" : ""}`;
      }
      tb.append(bar);
      const res = el("td"), rs = el("span", "ob-res " + resultClass(r), resultText(r)); res.append(rs);
      if (r.note) res.title = r.note;
      tr.append(el("td", "num muted", r.ply != null ? String(r.ply) : ""), mv, by, el("td", "r hide-sm", String(r.tries || 1)), tb,
        el("td", "r", r.total_s != null ? dur(r.total_s) : ""), res, el("td", "r hide-sm", r.err_mm != null ? r.err_mm + " mm" : ""));
      return tr;
    }));
    const evs = (h?.events || []).slice(-40).reverse();
    $.events.replaceChildren(...(evs.length ? evs.map(e => {
      const li = el("li", e.k);
      li.append(el("span", "t", e.t ? hhmm(pcToLocal(e.t), true) : ""), el("span", "i", EV_ICON[e.k] || "·"), el("span", "s", e.s));
      return li;
    }) : [el("li", "muted", "No events yet.")]));
  }
  const resultText = r => ({ held: "✓ held", done: "✓ done", "done (after abort)": "✓ done after abort", "by hand": "✋ by hand", missed: "✕ missed",
    retry: "↻ missed, retry", failed: "✕ failed", stopped: "■ stopped", skipped: "– skipped", "board off": "! board off" })[r.result] || r.result || "";
  const resultClass = r => r.ok ? (r.result === "by hand" ? "neutral" : "ok") : ["retry", "board off", "skipped"].includes(r.result) ? "warn" : "bad";

  // ---------------------------------------------------------------- log
  function renderLog(d) {
    const box = $.log, atEnd = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
    $.logName.textContent = d?.run ? d.run : "";
    box.replaceChildren(...(d?.lines || []).map(l => {
      const s = el("span", "ln " + (l.k || "info"));
      if (l.t) s.append(el("span", "lt", hhmm(pcToLocal(l.t), true)));
      s.append(l.s + "\n");
      return s;
    }));
    if (atEnd) box.scrollTop = box.scrollHeight;
  }

  // ---------------------------------------------------------------- frames
  // A tile shows the live frame (observe/live) when it is newer than the camera's newest saved frame (observe/frame_<cam>).
  function renderFrame(cam, d) {
    frames[cam] = d;
    show(cam);
  }
  function renderLive(d) {
    liveDoc = d;
    for (const cam of CAMS) show(cam);
    camsNote();
  }
  function show(cam) {
    const T = tiles[cam], s = frames[cam], l = liveDoc?.cams?.[cam];
    let v = null;
    if (l?.jpeg && (!s?.jpeg || l.t >= (s.mtime || 0) - 1))
      v = { key: "live@" + l.t, jpeg: l.jpeg, label: `${cam} · live ${l.src === "idle" ? "(idle grab)" : "(from the run)"}`, t: l.t, run: null, live: true,
            title: `live frame · ${l.w}×${l.h}${l.und ? " · undistorted" : ""} · ${l.kb} KB` };
    else if (s?.jpeg)
      v = { key: `${s.name}@${s.mtime}`, jpeg: s.jpeg, label: s.label || s.name, t: s.mtime, run: s.run, live: false, title: `${s.name} · ${s.w}×${s.h} · run ${s.run}` };
    if (!v) { T.empty.hidden = false; T.cap.hidden = true; T.mtime = null; return; }
    if (v.key === T.key) return;
    T.key = v.key;
    const bytes = v.jpeg.toUint8Array ? v.jpeg.toUint8Array() : v.jpeg;
    const url = URL.createObjectURL(new Blob([bytes], { type: "image/jpeg" }));
    const back = T.imgs[1 - T.front], front = T.imgs[T.front];
    back.onload = () => {
      back.classList.add("on"); front.classList.remove("on");
      T.front = 1 - T.front;
      setTimeout(() => { if (T.url && T.url !== url) URL.revokeObjectURL(T.url); T.url = url; }, 600);
    };
    back.src = url;
    T.empty.hidden = true; T.cap.hidden = false;
    T.ct.textContent = v.label;
    T.t.title = v.title;
    T.mtime = v.t; T.run = v.run; T.live = v.live;
    tick();
  }
  const GRAB = { off: "idle grabs off", run: "a robot program has the cameras", busy: "a program has the cameras open", idle: "idle grabs every few seconds" };
  function camsNote() {
    const g = liveDoc?.grabber, mode = liveDoc?.mode;
    $.camsNote.textContent = !liveDoc ? "saved frames · waiting for live" : mode === "run" ? "live from the run" : "live";
    const bits = [];
    if (mode === "run") bits.push("Live: the running program's own cameras, about every 2 s while this tab is open (a camera the run does not use shows its last frame).");
    else bits.push("Live: no robot program runs, so the robot PC grabs a frame from each camera every few seconds while this tab is open (it lets go at once when a program starts).");
    if (g) {
      if (g.status && g.status.startsWith("unavailable")) bits.push("Idle grabs are off: " + g.status + ".");
      else if (mode !== "run" && GRAB[g.status] && g.status !== "idle") bits.push("Now: " + GRAB[g.status] + ".");
      for (const [c, h] of Object.entries(g.cams || {}))
        bits.push(`${c === "diagonal" ? "side" : c} camera: ${h.err}${h.retry ? ", next try " + hhmm(pcToLocal(h.retry)) : ""}.`);
    }
    bits.push("Without a live frame a tile shows the newest frame a program saved (the wrist loop's looks, the runner's board checks).");
    $.camnote.textContent = bits.join(" ");
  }
  camsNote();

  // ---------------------------------------------------------------- board state (the board-state service, observe/board)
  const SQS = []; for (let r = 8; r >= 1; r--) for (const f of "abcdefgh") SQS.push(f + r);
  const fenPos = fen => {
    const pos = {};
    (fen || "").split(" ")[0].split("/").forEach((row, ri) => {
      let f = 0;
      for (const ch of row) { if (/\d/.test(ch)) f += +ch; else { pos["abcdefgh"[f] + (8 - ri)] = ch; f++; } }
    });
    return pos;
  };
  const camName = c => c === "diagonal" ? "side" : c;
  // pos {sq: letter}; cls {sq: extra classes}; tip {sq: title}; faint {sq: true} draws a low-confidence piece pale
  function boardDiagram(pos, { cls = {}, tip = {}, faint = {}, small = false } = {}) {
    const wrap = el("div", "ob-boardwrap" + (small ? " ob-bs-small" : "")), ranks = el("div", "ob-ranks"), grid = el("div", "ob-board-grid"), files = el("div", "ob-files");
    for (let r = 8; r >= 1; r--) ranks.append(el("span", null, String(r)));
    for (const sq of SQS) {
      const f = "abcdefgh".indexOf(sq[0]), r = +sq[1], p = pos[sq];
      const d = el("div", "ob-sq " + ((f + r) % 2 ? "d" : "l") + (cls[sq] ? " " + cls[sq] : ""));
      d.title = tip[sq] || sq + (p ? " " + p : "");
      if (p) d.append(el("span", "pc" + (p === p.toUpperCase() ? " w" : "") + (faint[sq] ? " lo" : ""), glyph(p)));
      grid.append(d);
    }
    for (const f of "abcdefgh") files.append(el("span", null, f));
    wrap.append(ranks, grid, files);
    return wrap;
  }
  function renderBoardState(d) {
    bsDoc = d;
    if (!d) { $.bs.replaceChildren(el("div", "ob-empty", "Waiting for the board-state service (it reads the board from the cameras every few seconds).")); $.bsNote.textContent = ""; bsTick(); return; }
    const per = d.per_cam && typeof d.per_cam === "object" ? d.per_cam : {};
    const cams = Array.isArray(d.cams) && d.cams.length ? d.cams : Object.keys(per);
    const fused = d.fused && typeof d.fused === "object" ? d.fused : {};
    const tracked = fenPos(d.fen);
    const pos = {}, cls = {}, tip = {}, faint = {};
    const lastMv = Array.isArray(d.moves) && d.moves.length ? d.moves[d.moves.length - 1] : null;
    const last = lastMv?.uci ? [lastMv.uci.slice(0, 2), lastMv.uci.slice(2, 4)] : [];
    const candUci = typeof d.candidate === "string" ? d.candidate : d.candidate?.uci;
    const cand = candUci ? [candUci.slice(0, 2), candUci.slice(2, 4)] : [];
    let nDis = 0, nOff = 0;
    const haveReads = Object.keys(fused).length > 0;
    for (const sq of SQS) {
      const fz = fused[sq], letter = fz?.letter || "";
      if (letter) pos[sq] = letter;
      const seen = cams.filter(c => per[c]).map(c => per[c][sq]?.letter || "");
      const dis = seen.length > 1 && new Set(seen).size > 1;
      const off = haveReads && (tracked[sq] || "") !== letter;
      const k = [];
      if (dis) { k.push("dis"); nDis++; }
      if (off) { k.push("off"); nOff++; }
      if (last.includes(sq)) k.push("last");
      if (cand.includes(sq)) k.push("cur");
      cls[sq] = k.join(" ");
      const votes = cams.filter(c => per[c]).map(c => { const v = per[c][sq]; return `${camName(c)} ${v?.letter || "empty"}${v?.conf != null ? " " + Number(v.conf).toFixed(2) : ""}`; });
      tip[sq] = `${sq}: ${letter || "empty"}${fz?.score != null ? " (score " + Number(fz.score).toFixed(2) + ")" : ""}` + (votes.length ? " · " + votes.join(" · ") : "")
        + (off ? ` · tracked position: ${tracked[sq] || "empty"}` : "");
    }
    const main = el("div", "ob-bs-main");
    main.append(haveReads ? boardDiagram(pos, { cls, tip }) : boardDiagram(tracked, { cls: Object.fromEntries(last.map(q => [q, "last"])) }));
    const legend = el("div", "ob-boardnote");
    legend.append(el("span", null, haveReads ? `${nDis ? nDis + " square" + (nDis > 1 ? "s" : "") + " where the cameras disagree" : "the cameras agree"}${nOff ? " · " + nOff + " differ" + (nOff > 1 ? "" : "s") + " from the tracked position" : ""}` : "no read: showing the tracked position"),
      el("span", null, "red: cameras disagree · dashed: not the tracked position · blue: last move · green: candidate"));
    main.append(legend);
    // tracked position and moves
    const info = el("div", "ob-bs-info");
    info.append(el("div", "ob-fen", d.fen || "no tracked position"));
    const mv = el("ul", "ob-bs-moves");
    for (const m of (Array.isArray(d.moves) ? d.moves : []).slice(-8).reverse()) {
      const li = el("li");
      li.append(el("b", null, m.san || m.uci || "?"), el("span", null, (m.san && m.uci ? " " + m.uci : "") + (m.t ? " · " + hhmm(pcToLocal(m.t), true) : "")));
      mv.append(li);
    }
    if (!mv.children.length) mv.append(el("li", "muted", "no moves seen yet"));
    info.append(el("div", "ob-bs-k", "Last moves the cameras saw"), mv);
    const meta = [];
    if (d.best && typeof d.best === "object") meta.push(`best ${d.best.uci || "no move"}${d.best.cost != null ? " (cost " + Number(d.best.cost).toFixed(2) + ")" : ""}`);
    if (d.still_cost != null) meta.push(`no-move cost ${Number(d.still_cost).toFixed(2)}`);
    if (candUci) meta.push(`candidate ${candUci}${d.streak ? " · seen " + d.streak + "×" : ""}`);
    if (d.seconds != null) meta.push(`read in ${Number(d.seconds).toFixed(2)} s`);
    const why = typeof d.why === "string" ? d.why : d.why && Object.keys(d.why).length ? Object.entries(d.why).map(([k, v]) => `${k}: ${typeof v === "string" ? v : JSON.stringify(v)}`).join(" · ") : "";
    if (meta.length) info.append(el("div", "ob-bs-meta", meta.join(" · ")));
    if (why) info.append(el("div", "ob-bs-why" + (d.ok === false ? " bad" : ""), (d.ok === false ? "Read failed: " : "") + why));
    // each camera's own read
    const side = el("div", "ob-bs-cams");
    for (const c of cams) {
      const m = per[c] || {}, p2 = {}, f2 = {}, t2 = {};
      for (const sq of SQS) {
        const v = m[sq];
        if (v?.letter) { p2[sq] = v.letter; if (v.conf != null && v.conf < 0.6) f2[sq] = true; }
        t2[sq] = `${camName(c)} ${sq}: ${v?.letter || "empty"}${v?.conf != null ? " " + Number(v.conf).toFixed(2) : ""}`;
      }
      const age = d.ages?.[c] ?? d.ages?.[camName(c)];
      const box = el("div", "ob-bs-cam");
      const h = el("div", "ob-bs-k", camName(c));
      const a = el("span", "ob-bs-age" + (age == null ? "" : age > 15 ? " stale" : age < 6 ? " fresh" : ""), age == null ? "no frame" : `frame ${Number(age).toFixed(1)} s old`);
      h.append(a);
      box.append(h, per[c] ? boardDiagram(p2, { tip: t2, faint: f2, small: true }) : el("div", "ob-empty", "no read"));
      side.append(box);
    }
    const grid = el("div", "ob-bs-grid");
    const left = el("div", "ob-bs-left");
    left.append(main, info);
    grid.append(left, side);
    $.bs.replaceChildren(grid);
    $.bsNote.textContent = d.n != null ? `read #${d.n}` : "";
    bsTick();
  }
  // ---------------------------------------------------------------- Stockfish (observe/controls toggle, observe/eval result)
  const sfOn = () => sfPending != null ? sfPending : ctlDoc?.stockfish_eval === true;
  $.sfToggle.disabled = !control;
  $.sfToggle.onchange = () => {
    const on = $.sfToggle.checked;
    sfPending = on;
    renderEval(evalDoc);
    Promise.resolve(control && control("stockfish_eval", on)).catch(e => { sfPending = null; renderEval(evalDoc); onErr && onErr(e); });
  };
  function renderControls(d) {
    ctlDoc = d;
    if (sfPending != null && (d?.stockfish_eval === true) === sfPending) sfPending = null;
    renderEval(evalDoc);
  }
  const evNum = r => r?.over ? r.over : r?.mate != null ? (r.mate > 0 ? "M" + r.mate : r.mate < 0 ? "-M" + -r.mate : "#") : r?.cp != null ? (r.cp >= 0 ? "+" : "") + (r.cp / 100).toFixed(1) : "–";
  const whiteShare = r => r?.over ? (r.over === "1-0" ? 1 : r.over === "0-1" ? 0 : .5) : r?.mate != null ? (r.mate > 0 ? 1 : r.mate < 0 ? 0 : .5)
    : r?.cp != null ? .5 + .5 * (2 / (1 + Math.exp(-0.00368208 * r.cp)) - 1) : .5;
  function numbered(fen, sans) {
    const f = (fen || "").split(" "), white = f[1] !== "b";
    let n = parseInt(f[5]) || 1, out = [], wm = white;
    sans.forEach((m, i) => {
      if (wm) out.push(`${n}. ${m}`); else out.push(i === 0 ? `${n}... ${m}` : m);
      if (!wm) n++;
      wm = !wm;
    });
    return out.join(" ");
  }
  function renderEval(d) {
    evalDoc = d;
    const on = sfOn();
    $.sfToggle.checked = on;
    $.sf.classList.toggle("off", !on);
    if (!on) {
      $.sfNum.textContent = "–"; $.sfBarW.style.width = "50%";
      $.sfBody.textContent = sfPending === false ? "Turning off…" : "Off. Turn it on to evaluate the tracked position.";
      return;
    }
    if (!d?.on) { $.sfBody.textContent = "Starting Stockfish on the robot PC…"; return; }
    const r = d.result, body = [];
    if (r && r.ok !== false) {
      $.sfNum.textContent = evNum(r);
      $.sfNum.title = r.cp != null ? `${r.cp} centipawns from White's view` : r.mate != null ? `mate in ${Math.abs(r.mate)} for ${r.mate > 0 ? "White" : "Black"}` : "";
      $.sfBarW.style.width = (100 * whiteShare(r)).toFixed(1) + "%";
      if (r.over) body.push(el("span", null, `Game over: ${r.over} (${r.why})`));
      else {
        const bits = [`depth ${r.depth ?? "?"}`];
        body.push(el("span", null, bits.join(" · ") + " · "));
        const bm = el("span"); bm.append("2500 plays ", el("b", null, r.best_san || r.best_uci || "?"));
        body.push(bm);
        if (r.pv_san?.length) { body.push(el("span", null, " · line ")); body.push(el("b", "ob-sf-pv", numbered(r.fen, r.pv_san))); }
      }
    } else if (r && r.ok === false) {
      $.sfNum.textContent = "?"; $.sfBarW.style.width = "50%";
      body.push(el("span", "bad", "Not evaluated: " + (r.err || "error")));
    } else {
      $.sfNum.textContent = "…"; $.sfBarW.style.width = "50%";
    }
    const state = d.state === "thinking" ? "evaluating the new position…" : d.state === "starting" ? "starting the engine…" : d.state === "error" ? "engine error: " + (d.err || "?") : "";
    if (state) body.push(el("div", d.state === "error" ? "bad" : null, state));
    if (r?.fen) {
      const f = el("div", "ob-sf-fen");
      f.append(el("span", null, "evaluated "), el("code", null, r.fen));
      const a = el("span"); a.dataset.ago = r.t; a.dataset.prefix = " · "; a.textContent = r.t ? " · " + ago(since(r.t)) : "";
      f.append(a);
      if (bsDoc?.fen && bsDoc.fen !== r.fen && d.state !== "thinking") f.append(el("span", null, " · the tracked position has changed since"));
      body.push(f);
    } else if (!r && d.state === "ready") body.push(el("div", null, "Waiting for a tracked position from the board-state service."));
    if (d.engine) body.push(el("div", "ob-sf-eng", d.engine + " · about 1 s a position · low priority on the robot PC"));
    $.sfBody.replaceChildren(...body);
  }
  renderEval(null);

  function bsTick() {
    const d = bsDoc;
    if (!d) { $.bsStale.hidden = true; return; }
    const a = d.t ? since(d.t) : null;
    const stale = a == null || a > 15;
    $.bsStale.hidden = !(stale || d.ok === false);
    if (stale) $.bsStale.textContent = `Stale: the board-state service's last read is ${a == null ? "of unknown age" : ago(a)}. It may have stopped, or nobody's cameras are giving it frames.`;
    else if (d.ok === false) $.bsStale.textContent = `The last read failed${typeof d.why === "string" && d.why ? ": " + d.why : ""} (${ago(a)}).`;
    $.bsNote.textContent = (d.n != null ? `read #${d.n} · ` : "") + (a == null ? "" : ago(a));
  }

  // ---------------------------------------------------------------- every second: elapsed times, ages
  function tick() {
    for (const e of root.querySelectorAll("[data-since]")) {
      const t = parseFloat(e.dataset.since);
      e.textContent = isFinite(t) ? (e.dataset.prefix || "") + dur(since(t)) : "";
    }
    for (const e of root.querySelectorAll("[data-ago]")) {
      const t = parseFloat(e.dataset.ago);
      if (isFinite(t)) e.textContent = (e.dataset.prefix || "") + ago(since(t));
    }
    if ($.stateEl.dataset.since) $.stateEl.textContent = "for " + dur(since(parseFloat($.stateEl.dataset.since)));
    pipe.tick();
    bsTick();
    const runName = cur?.run?.name;
    for (const cam of CAMS) {
      const T = tiles[cam];
      if (T.mtime == null) continue;
      const a = since(T.mtime), other = !T.live && runName && T.run && T.run !== runName;
      T.age.textContent = T.live && a < 6 ? "● live" : other ? "earlier run · " + ago(a) : ago(a);
      T.age.className = "age " + (other || a > 600 ? "stale" : T.live && a < 20 ? "fresh" : a < 15 && live ? "fresh" : "");
      T.t.classList.toggle("old", !!other);
    }
    const at = parseFloat($.pubLine.dataset.at);
    if (isFinite(at)) {
      const a = Date.now() / 1000 - at, p = cur?.pub || {};
      $.pubLine.textContent = `Robot PC (${p.host || "?"}) last wrote ${ago(a)} · ${p.writes_today ?? "?"} writes today${p.saver ? " · saving writes (" + p.saver + " budget)" : ""}`;
      const off = a > 330;
      $.offline.hidden = !off;
      if (off) $.offline.textContent = `The observe publisher on the robot PC has not written for ${ago(a).replace(" ago", "")}: the PC is off or chessbot-observe stopped (systemctl --user status chessbot-observe). What you see may be old.`;
    }
  }
  const timer = setInterval(() => { if (!root.hidden) tick(); }, 1000);

  // ---------------------------------------------------------------- listening only while visible
  $.logToggle.onclick = () => {
    logOpen = !logOpen;
    try { localStorage.setItem("ob.log", logOpen ? "1" : "0"); } catch { /* ignore */ }
    applyLog();
    if (active) { stop(); start(); }
  };
  function applyLog() { $.log.hidden = !logOpen; $.logToggle.textContent = logOpen ? "Hide" : "Show"; }
  applyLog();

  let active = false, onErr = null;
  function start() {
    if (subs.length) return;
    subs.push(subscribe("current", renderCurrent, onErr));
    subs.push(subscribe("history", renderHistory, onErr));
    if (logOpen) subs.push(subscribe("log", renderLog, onErr));
    for (const cam of CAMS) subs.push(subscribe("frame_" + cam, d => renderFrame(cam, d), onErr));
    subs.push(subscribe("live", renderLive, onErr));
    subs.push(subscribe("board", renderBoardState, onErr));
    subs.push(subscribe("controls", renderControls, onErr));
    subs.push(subscribe("eval", renderEval, onErr));
    subs.push(subscribe("trace", d => pipe.render(d, d?.at?.toMillis && d.pc_now ? d.at.toMillis() / 1000 - d.pc_now : skew), onErr));
    beat(true);
    clearInterval(beatTimer);
    beatTimer = setInterval(() => beat(true), 40000);
  }
  function stop() {
    if (subs.length) beat(false);
    clearInterval(beatTimer);
    subs.forEach(f => f()); subs = [];
  }
  document.addEventListener("visibilitychange", () => { if (!active) return; if (document.hidden) stop(); else start(); });

  return {
    show(errHandler) { onErr = errHandler; active = true; if (!document.hidden) start(); },
    hide() { active = false; stop(); },
    destroy() { stop(); clearInterval(timer); },
  };
}
