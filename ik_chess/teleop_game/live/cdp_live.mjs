// LIVE test: MOVES THE REAL ARM (up 4 cm, E-STOP, resume, back 4 cm, H ready pose, then a killed browser). node cdp_live.mjs http://localhost:8771/ OUT_DIR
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
await hold('ArrowUp', 1000); await sleep(1200);
const s1 = await S(); console.log(`S1 up 1 s: tcp ${s0.tcp} -> ${s1.tcp} (moved ${d(s0.tcp, s1.tcp)} mm), tip ${s1.tip}, state ${s1.state}`);
await key('keyDown', 'KeyW'); await sleep(500); await press('Escape'); await sleep(300);
const s2a = await S(); await sleep(1000); const s2b = await S(); await key('keyUp', 'KeyW');
console.log(`S2 W + Esc: state ${s2a.state} / ${s2b.state} (${s2b.why}); W held 1 s more: tcp moved ${d(s2a.tcp, s2b.tcp)} mm, target moved ${d(s2a.target, s2b.target)} mm; tcp ${s2b.tcp}`);
await press('KeyR'); await sleep(1500);
const s3 = await S(); console.log(`S3 resume: state ${s3.state}, tcp moved ${d(s2b.tcp, s3.tcp)} mm since the stop, |target - tcp| ${d(s3.target, s3.tcp)} mm`);
await hold('KeyS', 1000); await sleep(1200);
const s4 = await S(); console.log(`S4 S 1 s: tcp ${s3.tcp} -> ${s4.tcp} (moved ${d(s3.tcp, s4.tcp)} mm), state ${s4.state}, loads ${s4.load}`);
await press('KeyH'); let seenAuto = false, s5 = null;
for (let i = 0; i < 60; i++){ await sleep(500); s5 = await S(); if (s5.state === 'auto') seenAuto = true; if (seenAuto && s5.state !== 'auto') break; }
await sleep(1000); s5 = await S();
console.log(`S5 H ready pose: autopilot seen ${seenAuto}, state ${s5.state} ${s5.why}, tcp ${s5.tcp}, tip ${s5.tip}, tilt ${s5.tilt}, q ${s5.q}`);
const shot = await call('Page.captureScreenshot', { format: 'png' }); writeFileSync(`${OUT}/live_ready.png`, Buffer.from(shot.result.data, 'base64'));
console.log('page exceptions:', logs.join(' | ') || 'none');
await key('keyDown', 'KeyW'); await sleep(400);
const s6 = await S(); console.log(`S6 W held, killing the browser now: tcp ${s6.tcp} target ${s6.target} at ${new Date().toISOString()}`);
ch.kill('SIGKILL'); process.exit(0);
