// Dry smoke test of the live page (nothing moves): node cdp_test.mjs http://localhost:8771/?dry=1 OUT_DIR
// Headless check of the live teleop page: open it (dry run), wait for the link and the pictures, hold W, take screenshots, disconnect.
import { spawn } from 'node:child_process';
import { writeFileSync, mkdirSync } from 'node:fs';
const URL_ = process.argv[2] || 'http://localhost:8771/?dry=1';
const OUT = process.argv[3] || '.';
const PORT = 9333, prof = `${process.env.HOME}/snap/chromium/common/teleop-test-profile`;
mkdirSync(prof, { recursive: true });
const ch = spawn('/snap/bin/chromium', ['--headless=new', `--remote-debugging-port=${PORT}`, `--user-data-dir=${prof}`, '--no-first-run',
  '--window-size=1500,900', '--disable-gpu', '--autoplay-policy=no-user-gesture-required', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
const sleep = ms => new Promise(r => setTimeout(r, ms));
process.on('exit', () => { try { ch.kill('SIGKILL'); } catch {} });
process.on('uncaughtException', e => { console.log('ERROR', e && e.stack || e); process.exit(1); });
let ver = null;
for (let i = 0; i < 60 && !ver; i++){ try { ver = await (await fetch(`http://127.0.0.1:${PORT}/json/version`)).json(); } catch { await sleep(500); } }
if (!ver){ console.log('chromium did not start'); ch.kill(); process.exit(1); }
const t = await (await fetch(`http://127.0.0.1:${PORT}/json/new?${encodeURIComponent('about:blank')}`, { method: 'PUT' })).json();
const ws = new WebSocket(t.webSocketDebuggerUrl);
await new Promise(r => ws.onopen = r);
let id = 0; const pend = new Map(); const logs = [];
ws.onmessage = ev => { const m = JSON.parse(ev.data); if (m.id && pend.has(m.id)){ pend.get(m.id)(m); pend.delete(m.id); }
  if (m.method === 'Runtime.consoleAPICalled') logs.push(m.params.type + ': ' + m.params.args.map(a => a.value ?? a.description).join(' '));
  if (m.method === 'Runtime.exceptionThrown') logs.push('EXCEPTION: ' + JSON.stringify(m.params.exceptionDetails).slice(0, 400)); };
const call = (method, params = {}) => new Promise(r => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
const ev = async expr => { const r = await call('Runtime.evaluate', { expression: expr, returnByValue: true, awaitPromise: true }); return r.result && r.result.result ? r.result.result.value : r; };
await call('Runtime.enable'); await call('Page.enable');
await call('Emulation.setDeviceMetricsOverride', { width: 1500, height: 900, deviceScaleFactor: 1, mobile: false });
await call('Page.navigate', { url: URL_ });
const snap = async name => { const r = await call('Page.captureScreenshot', { format: 'png' }); writeFileSync(`${OUT}/${name}.png`, Buffer.from(r.result.data, 'base64')); };
const state = () => ev(`(() => { try { return JSON.stringify({link: document.getElementById('cLink').textContent, mode: document.getElementById('cMode').textContent, state: document.getElementById('cState').textContent,
  rtt: document.getElementById('cRtt').textContent, st: LIVE.st && {state: LIVE.st.state, tcp: LIVE.st.tcp, target: LIVE.st.target, reach: LIVE.st.reach, grip: LIVE.st.grip, main: LIVE.st.main},
  frames: Object.fromEntries(Object.entries(LIVE.frames).map(([k, f]) => [k, {fps: +(f.fps||0).toFixed(1), w: f.w, h: f.h, age_ms: Math.round(Date.now() - f.t * 1000)}])),
  log: document.getElementById('log').textContent.split('\\n').slice(-8)}); } catch (e) { return JSON.stringify({err: String(e), frames: {}}); } })()`);
let s = null;
for (let i = 0; i < 90; i++){ await sleep(1000); s = JSON.parse(await state()); if (s.st && Object.keys(s.frames).length >= 2 && Object.values(s.frames).some(f => f.fps > 0)) break; }
console.log('after connect:', JSON.stringify(s, null, 1));
await sleep(2000);
await snap('1_connected');
const key = async (type, code, key) => call('Input.dispatchKeyEvent', { type, code, key, windowsVirtualKeyCode: { KeyW: 87, KeyC: 67, KeyL: 76, Space: 32 }[code] || 0 });
const before = JSON.parse(await state()).st || {};
await key('keyDown', 'KeyW', 'w'); await sleep(1500); await key('keyUp', 'KeyW', 'w');
await sleep(800);
const after = JSON.parse(await state()).st || {};
console.log('W held 1.5 s: target', before.target, '->', after.target, 'reach', after.reach);
await key('keyDown', 'KeyC', 'c'); await key('keyUp', 'KeyC', 'c'); await sleep(2500);
console.log('after C:', (JSON.parse(await state()).st || {}).main);
await snap('2_after_C');
await key('keyDown', 'KeyC', 'c'); await key('keyUp', 'KeyC', 'c'); await sleep(2500); await snap('3_wrist');
await key('keyDown', 'KeyC', 'c'); await key('keyUp', 'KeyC', 'c'); await sleep(1500); await snap('4_next'); console.log('views:', await ev('JSON.stringify({main: LIVE.st && LIVE.st.main})'));
await key('keyDown', 'KeyL', 'l'); await key('keyUp', 'KeyL', 'l'); await sleep(7000); await snap('5_night');
console.log('night on:', await ev(`JSON.stringify({night: LIVE.st && LIVE.st.night, main: LIVE.st && LIVE.st.main, banner: document.getElementById('banner').textContent, button: document.getElementById('bNight').textContent})`));
console.log('night cams:', await ev(`JSON.stringify({night_cams: LIVE.hello && LIVE.hello.night_cams, light: LIVE.st && LIVE.st.light})`));
await key('keyDown', 'KeyC', 'c'); await key('keyUp', 'KeyC', 'c'); await sleep(800); await key('keyDown', 'KeyC', 'c'); await key('keyUp', 'KeyC', 'c'); await sleep(5000); await snap('5b_night_overhead');
console.log('night, overhead view:', await ev(`JSON.stringify({main: LIVE.st && LIVE.st.main, banner: document.getElementById('banner').textContent})`));
await key('keyDown', 'KeyL', 'l'); await key('keyUp', 'KeyL', 'l'); await sleep(2500);
console.log('night off:', await ev(`JSON.stringify({night: LIVE.st && LIVE.st.night, button: document.getElementById('bNight').textContent})`));
console.log('console:', logs.slice(-15).join('\n'));
await ev(`document.getElementById('bStop').click()`);
await sleep(4000);
console.log('after disconnect:', JSON.parse(await state()).link);
ws.close(); ch.kill(); await sleep(500); process.exit(0);
