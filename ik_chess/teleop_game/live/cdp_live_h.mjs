// LIVE test: MOVES THE REAL ARM (back 12 cm, H, Esc during the ready move, resume, H again, disconnect). node cdp_live.mjs http://localhost:8771/ OUT_DIR
// LIVE browser test of the real arm: up, E-STOP mid-move (W kept held), resume (no jump), back, H ready pose, then kill the browser with W held (link loss).
import { spawn } from 'node:child_process';
import { writeFileSync, mkdirSync } from 'node:fs';
const URL_ = process.argv[2] || 'http://localhost:8771/', OUT = process.argv[3] || '.';
const PORT = 9334, prof = `${process.env.HOME}/snap/chromium/common/teleop-test-profile`;
mkdirSync(prof, { recursive: true });
const ch = spawn('/snap/bin/chromium', ['--headless=new', `--remote-debugging-port=${PORT}`, `--user-data-dir=${prof}`, '--no-first-run', '--window-size=1500,900', '--disable-gpu', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
const sleep = ms => new Promise(r => setTimeout(r, ms));
process.on('exit', () => { try { ch.kill('SIGKILL'); } catch {} });
process.on('uncaughtException', e => { console.log('ERROR', e && e.stack || e); process.exit(1); });
let ver = null;
for (let i = 0; i < 60 && !ver; i++){ try { ver = await (await fetch(`http://127.0.0.1:${PORT}/json/version`)).json(); } catch { await sleep(500); } }
if (!ver){ console.log('chromium did not start'); ch.kill(); process.exit(1); }
const t = await (await fetch(`http://127.0.0.1:${PORT}/json/new?about:blank`, { method: 'PUT' })).json();
const ws = new WebSocket(t.webSocketDebuggerUrl); await new Promise(r => ws.onopen = r);
let id = 0; const pend = new Map(), logs = [];
ws.onmessage = ev => { const m = JSON.parse(ev.data); if (m.id && pend.has(m.id)){ pend.get(m.id)(m); pend.delete(m.id); }
  if (m.method === 'Runtime.exceptionThrown') logs.push('EXCEPTION: ' + JSON.stringify(m.params.exceptionDetails).slice(0, 300)); };
const call = (method, params = {}) => new Promise(r => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
const ev = async expr => { const r = await call('Runtime.evaluate', { expression: expr, returnByValue: true }); return r.result && r.result.result ? r.result.result.value : null; };
await call('Runtime.enable'); await call('Page.enable');
await call('Emulation.setDeviceMetricsOverride', { width: 1500, height: 900, deviceScaleFactor: 1, mobile: false });
await call('Page.navigate', { url: URL_ });
const S = async () => JSON.parse(await ev(`JSON.stringify(LIVE.st ? {state: LIVE.st.state, why: LIVE.st.why, tcp: LIVE.st.tcp, target: LIVE.st.target, tip: LIVE.st.tip, tilt: LIVE.st.tilt, mode: LIVE.st.mode, load: LIVE.st.load, q: LIVE.st.q, qc: LIVE.st.qc} : null)`));
const d = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]).toFixed(1);
const VK = { KeyW: 87, KeyS: 83, KeyR: 82, KeyH: 72, Escape: 27, ArrowUp: 38 };
const key = (type, code) => call('Input.dispatchKeyEvent', { type, code, key: code.replace('Key', '').toLowerCase(), windowsVirtualKeyCode: VK[code] || 0 });
const press = async code => { await key('keyDown', code); await sleep(60); await key('keyUp', code); };
const hold = async (code, ms) => { await key('keyDown', code); await sleep(ms); await key('keyUp', code); };
let s0 = null;
for (let i = 0; i < 90; i++){ await sleep(1000); s0 = await S(); if (s0 && s0.state === 'ok') break; }
console.log('S0 connected:', JSON.stringify(s0));
if (!s0 || s0.mode !== 'live' || s0.state !== 'ok'){ console.log('not live/ok: stop'); ch.kill(); process.exit(2); }
const T = () => new Date().toISOString().slice(11, 19);
await hold('KeyS', 3000); await sleep(1500);
const a = await S(); console.log(`A back 3 s: tcp ${s0.tcp} -> ${a.tcp}, state ${a.state} at ${T()}`);
await press('KeyH'); console.log(`H pressed at ${T()}`); await sleep(9000);
await press('Escape'); console.log(`Esc pressed at ${T()} (during the ready move)`);
let b = null; for (let i = 0; i < 40; i++){ await sleep(500); b = await S(); if (b.state === 'estop') break; }
await sleep(1500); b = await S();
console.log(`B after Esc: state ${b.state} (${b.why}), tcp ${b.tcp} at ${T()}`);
await sleep(2000); const b2 = await S(); console.log(`B2 2 s later: tcp ${b2.tcp} (moved ${d(b.tcp, b2.tcp)} mm), state ${b2.state}`);
await press('KeyR'); await sleep(1500); const c = await S(); console.log(`C resume: state ${c.state}, |target - tcp| ${d(c.target, c.tcp)} mm`);
await press('KeyH'); let seen = false, e = null;
for (let i = 0; i < 90; i++){ await sleep(500); e = await S(); if (e.state === 'auto') seen = true; if (seen && e.state !== 'auto') break; }
await sleep(1000); e = await S(); console.log(`E second H: autopilot seen ${seen}, state ${e.state}, tcp ${e.tcp}, tip ${e.tip} at ${T()}`);
console.log('page exceptions:', logs.join(' | ') || 'none');
await ev(`document.getElementById('bStop').click()`); await sleep(3000);
console.log('disconnected:', await ev(`document.getElementById('cLink').textContent`));
process.exit(0);
