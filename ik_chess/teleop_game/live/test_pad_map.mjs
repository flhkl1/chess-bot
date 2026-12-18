// Node test of the gamepad mapping with simulated Gamepad states: node test_pad_map.mjs (exit 1 on a failure). No browser, no arm.
import { createRequire } from 'node:module';
import assert from 'node:assert/strict';
const PadMap = createRequire(import.meta.url)('./pad_map.js');

const pad = (o = {}) => ({ id: 'sim', mapping: 'standard', connected: true, axes: [0, 0, 0, 0], buttons: Array.from({ length: 17 }, () => ({ pressed: false, value: 0 })), ...o });
const withAxes = (a, extra = {}) => pad({ axes: a, ...extra });
const withBtn = (idx, value = 1) => { const p = pad(); p.buttons[idx] = { pressed: value > 0.5, value }; return p; };
const near = (a, b, e = 1e-9) => assert.ok(Math.abs(a - b) < e, `${a} != ${b}`);

// the same standard layout on a DualShock 4 and an Xbox pad (USB or Bluetooth): only the id differs, so one mapping serves all four
for (const id of ['Wireless Controller (STANDARD GAMEPAD Vendor: 054c Product: 09cc)', 'Xbox Wireless Controller (STANDARD GAMEPAD Vendor: 045e Product: 02fd)', 'Xbox 360 Controller (XInput STANDARD GAMEPAD)']) {
  const r = PadMap.read(withAxes([0.5, -1, 1, 0], { id }), []);
  assert.ok(PadMap.usable(withAxes([0, 0, 0, 0], { id })));
  assert.ok(r.fwd > 0.9 && r.right > 0.3 && r.right < 0.5 && r.yaw < -0.99 && r.tilt === 0, JSON.stringify(r));    // stick up (axis -1) = forward
}
// deadzone: a resting stick that reads 0.1 sends nothing; just past it ramps from 0
let r = PadMap.read(withAxes([0.1, -0.14, 0.149, 0]), []);
assert.ok(r.fwd == 0 && r.right == 0 && r.yaw == 0, JSON.stringify(r));
near(PadMap.dz(0.575), 0.5); near(PadMap.dz(-1), -1);
// non-finite axis values (a flaky driver) read as 0
r = PadMap.read(withAxes([NaN, undefined, Infinity, 0]), []); assert.equal(r.right, 0); assert.equal(r.fwd, 0);
// triggers: RT up, LT down, d-pad too, clamped to [-1, 1]
assert.equal(PadMap.read(withBtn(7, 1), []).up, 1); assert.equal(PadMap.read(withBtn(6, 1), []).up, -1);
{ const p = pad(); p.buttons[7] = { pressed: true, value: 1 }; p.buttons[12] = { pressed: true, value: 1 }; assert.equal(PadMap.read(p, []).up, 1); }
near(PadMap.read(withBtn(7, 0.4), []).up, 0.4);
// precision (LB/L1) is held, not toggled
assert.equal(PadMap.read(withBtn(4), []).slow, true); assert.equal(PadMap.read(pad(), []).slow, false);
// one-shot buttons fire once per press (rising edge), including E-STOP on View/Share (8), and re-fire after a release
let prev = [];
for (const [idx, ev] of [[8, 'estop'], [0, 'grip'], [1, 'ready'], [9, 'resume'], [3, 'finish'], [2, 'next'], [5, 'cam']]) {
  prev = [];
  r = PadMap.read(withBtn(idx), prev); assert.deepEqual(r.events, [ev]);
  r = PadMap.read(withBtn(idx), r.pressed); assert.deepEqual(r.events, [], 'held button must not repeat');
  r = PadMap.read(pad(), r.pressed); r = PadMap.read(withBtn(idx), r.pressed); assert.deepEqual(r.events, [ev], 're-press fires again');
}
// layouts the game must refuse: non-standard mapping, disconnected, too few axes or buttons
assert.equal(PadMap.usable(pad({ mapping: '' })), false);
assert.equal(PadMap.usable(pad({ connected: false })), false);
assert.equal(PadMap.usable(pad({ axes: [0, 0] })), false);
assert.equal(PadMap.usable(pad({ buttons: [] })), false);
assert.equal(PadMap.usable(null), false);
// watch: a pad that was driving and goes away (unplug, Bluetooth drop, null slot) or the tab loses focus -> exactly one E-STOP; hot-plug back -> drives again
const w = { driving: false };
assert.equal(PadMap.watch(w, null, true), null);                        // never had a pad: no E-STOP
assert.equal(PadMap.watch(w, pad(), true), null); assert.equal(w.driving, true);
assert.equal(PadMap.watch(w, null, true), 'estop');                     // unplugged
assert.equal(PadMap.watch(w, null, true), null);                        // only once
assert.equal(PadMap.watch(w, pad(), true), null);                       // plugged back in
assert.equal(PadMap.watch(w, pad({ connected: false }), true), 'estop'); // Bluetooth dropped but the slot still lists it
assert.equal(PadMap.watch(w, pad(), true), null);
assert.equal(PadMap.watch(w, pad(), false), 'estop');                   // tab lost focus while driving
assert.equal(PadMap.watch(w, pad({ mapping: '' }), true), null);        // a non-standard pad never drives, so losing it is not an event
// describe() is what the dry page shows
assert.match(PadMap.describe(PadMap.read(withAxes([0, -1, 0, 0]), [])), /fwd \+1\.00/);
assert.match(PadMap.describe(PadMap.read(withBtn(8), [])), /-> estop/);
console.log('pad_map: all checks passed');
