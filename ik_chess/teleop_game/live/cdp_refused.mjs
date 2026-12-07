// A refused session must say why on the page (2026-12-06: three connects while a closed-loop pick held the arm showed nothing).
// The controller's refusal comes before the browser's channel opens; the bridge must hold it and send it then.
// Run against a server whose robot side refuses at once (see the README): node cdp_refused.mjs URL OUT_DIR
// Exit 0 when the banner gives the reason and still does 3 s after the link closed, 1 otherwise.
import { spawn } from 'node:child_process';
import { writeFileSync, mkdirSync } from 'node:fs';
const URL_ = process.argv[2] || 'http://localhost:8772/?dry=1';
const OUT = process.argv[3] || '.';
const PORT = 9333, prof = `${process.env.HOME}/snap/chromium/common/teleop-test-profile`;
mkdirSync(prof, { recursive: true });
const ch = spawn('/snap/bin/chromium', ['--headless=new', `--remote-debugging-port=${PORT}`, `--user-data-dir=${prof}`, '--no-first-run',
  '--window-size=1500,900', '--disable-gpu', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
const sleep = ms => new Promise(r => setTimeout(r, ms));
process.on('exit', () => { try { ch.kill('SIGKILL'); } catch {} });
let ver = null;
for (let i = 0; i < 60 && !ver; i++){ try { ver = await (await fetch(`http://127.0.0.1:${PORT}/json/version`)).json(); } catch { await sleep(500); } }
if (!ver){ console.log('chromium did not start'); process.exit(1); }
const t = await (await fetch(`http://127.0.0.1:${PORT}/json/new?${encodeURIComponent('about:blank')}`, { method: 'PUT' })).json();
const ws = new WebSocket(t.webSocketDebuggerUrl);
await new Promise(r => ws.onopen = r);
let id = 0; const pend = new Map();
ws.onmessage = ev => { const m = JSON.parse(ev.data); if (m.id && pend.has(m.id)){ pend.get(m.id)(m); pend.delete(m.id); } };
const call = (method, params = {}) => new Promise(r => { const i = ++id; pend.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
const ev = async expr => { const r = await call('Runtime.evaluate', { expression: expr, returnByValue: true }); return r.result && r.result.result ? r.result.result.value : r; };
await call('Runtime.enable'); await call('Page.enable');
await call('Page.navigate', { url: URL_ });
let s = {}, sawReason = false, closedAt = null;
for (let i = 0; i < 40; i++){                   // until 3 s after the link closes: the reason must still be on the page then
  await sleep(1000);
  s = JSON.parse(await ev(`JSON.stringify({banner: document.getElementById('banner').textContent, link: document.getElementById('cLink').textContent,
    log: document.getElementById('log').textContent.split('\\n').filter(l => /FATAL|in use/.test(l)).slice(-3)})`));
  if (/in use/.test(s.banner)) sawReason = true;
  if (closedAt === null && /closed|failed|disconnected/i.test(s.link)) closedAt = i;
  if (closedAt !== null && i >= closedAt + 3) break;
}
const r = await call('Page.captureScreenshot', { format: 'png' }); writeFileSync(`${OUT}/refused.png`, Buffer.from(r.result.data, 'base64'));
console.log(JSON.stringify(s));
const ok = sawReason && closedAt !== null && /in use/.test(s.banner);
console.log(ok ? 'PASS: the page says why the session was refused, and still does 3 s after the link closed'
  : 'FAIL: ' + (!sawReason ? 'the page never said why' : closedAt === null ? 'the link never closed' : 'the reason was gone after the link closed'));
ws.close(); ch.kill(); await sleep(300); process.exit(ok ? 0 : 1);
