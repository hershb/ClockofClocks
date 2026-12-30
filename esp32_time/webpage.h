// The command page the ESP32 serves (see WEB PAGE AND OTA in esp32_time.ino)
#pragma once
const char WEB_PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Clock of Clocks </title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; height: 100vh; height: 100dvh; display: flex; flex-direction: column; gap: 10px;
         padding: 12px; background: #14161a; color: #e8e8e8; font: 16px system-ui, sans-serif; }
  h1 { font-size: 18px; margin: 0; display: flex; justify-content: space-between; color: #ffb000; }
  #state { font-weight: normal; font-size: 14px; color: #ff5c5c; }
  #state.on { color: #4cd964; }
  #log { flex: 1; min-height: 0; overflow: auto; margin: 0; padding: 10px; background: #000; border-radius: 8px;
         font: 13px/1.4 ui-monospace, Consolas, monospace; white-space: pre-wrap; overflow-wrap: anywhere; }
  #quick { display: flex; flex-wrap: wrap; gap: 8px; }
  form { display: flex; gap: 8px; }
  input { flex: 1; min-width: 0; font: 16px ui-monospace, Consolas, monospace; padding: 12px; border-radius: 8px;
          border: 1px solid #555; background: #1e2127; color: #fff; }
  button { font-size: 15px; padding: 11px 14px; border: 0; border-radius: 8px; background: #333a45; color: #fff; }
  form button { background: #2f6fd0; }
</style></head><body>
<h1>Clock of Clocks <span id="state">Connecting...</span></h1>
<pre id="log"></pre>
<div id="quick">
  <button data-c="x">Time only</button><button data-c="p 30">Pattern 30 s</button>
  <button data-c="pat">Patterns</button><button data-c="t">Status</button>
</div>
<form id="f"><input id="c" placeholder="say I LOVE YOU +10" aria-label="Command" maxlength="200"
  autocomplete="off" autocapitalize="none" autocorrect="off" spellcheck="false"><button>Send</button></form>
<script>
const $ = id => document.getElementById(id), log = $('log'), box = $('c');
const state = (t, on) => { $('state').textContent = t; $('state').className = on ? 'on' : ''; };   // on = green, otherwise red
let pos = 0, busy = false, old = [], at = 0;
async function poll() {
  if (busy || document.hidden) return;
  busy = true;
  try {
    const r = await fetch('/log?from=' + pos, { signal: AbortSignal.timeout(6000) });
    if (!r.ok) throw 0;
    const text = await r.text(), end = log.scrollHeight - log.scrollTop - log.clientHeight < 40;
    pos = +r.headers.get('X-Next');
    if (text) {
      log.textContent = (log.textContent + text.replace(/\r/g, '')).slice(-40000);
      if (end) log.scrollTop = log.scrollHeight;
    }
    state('Connected', true);
  } catch (e) { state('Not Answering'); }
  busy = false;
}
async function send(c) {
  try {
    const r = await fetch('/cmd', { method: 'POST', headers: { 'X-Clock': '1', 'Content-Type': 'text/plain' }, body: c });
    if (!r.ok) throw 0;
    setTimeout(poll, 150);
    return true;
  } catch (e) { state('Not Sent - Try Again'); return false; }
}
$('quick').onclick = e => { if (e.target.dataset.c) send(e.target.dataset.c); };
$('f').onsubmit = async e => {
  e.preventDefault();
  const c = box.value.trim();
  if (c && await send(c)) { old.push(c); at = old.length; box.value = ''; }
};
box.onkeydown = e => {              // up / down arrow = earlier commands
  if (e.key != 'ArrowUp' && e.key != 'ArrowDown') return;
  e.preventDefault();
  at = Math.max(0, Math.min(old.length, at + (e.key == 'ArrowUp' ? -1 : 1)));
  box.value = old[at] || '';
};
poll();
setInterval(poll, 1000);
</script></body></html>
)HTML";
