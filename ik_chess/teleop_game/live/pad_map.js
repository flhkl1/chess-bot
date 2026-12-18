// Gamepad -> operator input, shared by the game page (index.html), the dry test page (pad.html) and the node test (test_pad_map.mjs).
// Pure functions of a Gamepad-like object ({id, mapping, connected, axes[], buttons[{pressed,value}]}): nothing here touches the arm.
// Standard mapping (W3C), the same indices on a DualShock 4 (USB or Bluetooth) and an Xbox controller (USB or Bluetooth):
//   axes 0/1 left stick x/y, 2/3 right stick x/y; buttons 0 A/Cross, 1 B/Circle, 2 X/Square, 3 Y/Triangle, 4 LB/L1, 5 RB/R1, 6 LT/L2, 7 RT/R2,
//   8 View/Share, 9 Menu/Options, 12-15 d-pad up/down/left/right.
(function (root, factory){
  if (typeof module === 'object' && module.exports) module.exports = factory(); else root.PadMap = factory();
})(typeof self !== 'undefined' ? self : this, function (){
  const DEADZONE = 0.15;
  const dz = (v, d = DEADZONE) => Math.abs(v) < d ? 0 : Math.sign(v) * (Math.abs(v) - d) / (1 - d);
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)) + 0;      // + 0: no negative zero
  // Buttons that act once per press.
  const EDGES = { estop: 8, grip: 0, ready: 1, resume: 9, finish: 3, next: 2, cam: 5 };

  // Only pads with the 'standard' layout drive the arm: on others a resting trigger can read as a full stick and View is not View.
  function usable(p){
    return !!(p && p.connected && p.mapping === 'standard' && p.axes && p.axes.length >= 4 && p.buttons && p.buttons.length >= 10);
  }

  // prev: the previous call's pressed[] (edge detection). Returns the stick part of the input and the one-shot events.
  function read(p, prev){
    prev = prev || [];
    const ax = i => { const v = p.axes[i]; return Number.isFinite(v) ? v : 0; };
    const bv = i => p.buttons[i] ? (Number.isFinite(p.buttons[i].value) ? p.buttons[i].value : 0) : 0;
    const pr = i => !!(p.buttons[i] && p.buttons[i].pressed);
    const edge = i => pr(i) && !prev[i];
    const out = {
      fwd: -dz(ax(1)), right: dz(ax(0)),
      up: bv(7) - bv(6) + (pr(12) ? 1 : 0) - (pr(13) ? 1 : 0),
      yaw: -dz(ax(2)), tilt: -dz(ax(3)),
      slow: pr(4), events: [], pressed: p.buttons.map(b => !!b.pressed),
    };
    for (const k of Object.keys(EDGES)) if (edge(EDGES[k])) out.events.push(k);
    out.fwd = clamp(out.fwd, -1, 1); out.right = clamp(out.right, -1, 1); out.up = clamp(out.up, -1, 1);
    out.yaw = clamp(out.yaw, -1, 1); out.tilt = clamp(out.tilt, -1, 1);
    return out;
  }

  // A pad that was driving and is no longer usable (unplugged, Bluetooth link lost, tab lost focus) must stop the arm like a lost link.
  // state: {driving:boolean}; returns 'estop' once on the transition, else null.
  function watch(state, p, hasFocus){
    const ok = usable(p) && hasFocus !== false;
    if (ok){ state.driving = true; return null; }
    if (state.driving){ state.driving = false; return 'estop'; }
    return null;
  }

  // The command line the dry page shows for an input (the same fields gather() in index.html sends).
  function describe(r){
    const f = v => (v >= 0 ? '+' : '') + v.toFixed(2);
    return `mv fwd ${f(r.fwd)} right ${f(r.right)} up ${f(r.up)}  yaw ${f(r.yaw)}  tilt ${f(r.tilt)}  ${r.slow ? 'precision' : 'normal'}` + (r.events.length ? '  -> ' + r.events.join(', ') : '');
  }
  return { DEADZONE, EDGES, dz, usable, read, watch, describe };
});
