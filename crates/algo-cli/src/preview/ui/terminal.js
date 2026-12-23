// Terminals of the Locust preview, shown with xterm.js. Each tab is a shell on this machine,
// started in the graph's folder with LOCUST_PREVIEW_URL and LOCUST_PREVIEW_TOKEN set, so an AI
// tool started here (Claude Code, Codex CLI, ...) can show its changes in the preview through
// Locust's MCP server. Keystrokes go to the server as POSTs; the output of all terminals comes
// back through one long poll, since a browser opens only six connections to a server and a
// waiting request per terminal would leave none for keystrokes or the rest of the page.
'use strict';

const TOKEN_KEY = 'locust-preview-token';
const $ = (id) => document.getElementById(id);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function headers(json) {
  const h = { 'X-Locust-Token': localStorage.getItem(TOKEN_KEY) || '' };
  if (json) h['Content-Type'] = 'application/json';
  return h;
}

async function post(path, body) {
  const res = await fetch(path, { method: 'POST', headers: headers(true), body: JSON.stringify(body) });
  const data = await res.json().catch(() => ({ ok: false, error: `the server answered ${res.status}` }));
  if (!res.ok || data.ok === false) throw new Error(data.error || `the server answered ${res.status}`);
  return data;
}

const THEME = {
  background: '#1d2024',
  foreground: '#e3e6ea',
  cursor: '#7cc4a0',
  cursorAccent: '#1d2024',
  selectionBackground: '#3d4a44',
};

const terms = new Map(); // id -> { id, title, term, fit, pane, tab, since, exited, sending }
let active = null;
let counter = 0;
let polling = null; // AbortController of the read in flight
let wakeReader = null; // resolves the reader's wait while no terminal runs

function message(text) {
  $('term-msg').textContent = text;
  $('term-msg').hidden = !text;
}

// On Windows, Ctrl+C with text selected copies it and Ctrl+V pastes, as in other terminals there.
// The browser does both once xterm leaves the key alone. Without a selection, which goes with the
// copy, Ctrl+C still stops the program.
function useWindowsKeys(term, pane) {
  term.attachCustomKeyEventHandler((e) => {
    if (!e.ctrlKey || e.shiftKey || e.altKey || e.metaKey) return true;
    // By key code, like xterm: `key` is another letter on a Thai or Greek keyboard.
    const [C, V] = [67, 86];
    return !(e.keyCode === V || (e.keyCode === C && term.hasSelection()));
  });
  pane.addEventListener('copy', () => setTimeout(() => term.clearSelection()));
}

function createView() {
  const pane = document.createElement('div');
  pane.className = 'term-pane';
  $('term-panes').append(pane);
  const term = new Terminal({
    cursorBlink: true,
    fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Consolas, "Liberation Mono", monospace',
    fontSize: 13,
    scrollback: 5000,
    theme: THEME,
  });
  const fit = new FitAddon.FitAddon();
  term.loadAddon(fit);
  if (/^Win/.test(navigator.platform)) useWindowsKeys(term, pane);
  term.open(pane);
  return { term, fit, pane };
}

function attach(view, info) {
  const t = { ...view, id: info.id, title: info.title || 'shell', since: 0, exited: false, sending: Promise.resolve() };
  counter += 1;
  const label = document.createElement('span');
  label.textContent = `${t.title} ${counter}`;
  const close = document.createElement('span');
  close.className = 'term-close';
  close.textContent = '×';
  close.title = 'Close this terminal (stops what runs in it)';
  close.addEventListener('click', (e) => { e.stopPropagation(); closeTerm(t); });
  t.tab = document.createElement('button');
  t.tab.type = 'button';
  t.tab.className = 'term-tab';
  t.tab.append(label, close);
  t.tab.addEventListener('click', () => activate(t));
  $('term-tabs').insertBefore(t.tab, $('term-new'));

  t.term.onData((data) => {
    if (t.exited) return;
    // One request at a time per terminal, so keystrokes arrive in order.
    t.sending = t.sending.then(() => post('/api/term/input', { id: t.id, data })).catch(() => {});
  });
  t.term.onResize(({ cols, rows }) => {
    if (!t.exited) post('/api/term/resize', { id: t.id, cols, rows }).catch(() => {});
  });
  terms.set(t.id, t);
  restartRead();
  return t;
}

// Ask again with the current set of terminals (one was opened or closed).
function restartRead() {
  if (polling) polling.abort();
  if (wakeReader) { wakeReader(); wakeReader = null; }
}

function decodeBase64(text) {
  const raw = atob(text);
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  return bytes;
}

// Output of every running terminal, through one long poll.
async function readLoop() {
  for (;;) {
    const running = [...terms.values()].filter((t) => !t.exited);
    if (!running.length) {
      await new Promise((resolve) => { wakeReader = resolve; });
      continue;
    }
    const ask = running.map((t) => `${t.id}:${t.since}`).join(',');
    const ctl = new AbortController();
    polling = ctl;
    let data;
    try {
      const res = await fetch(`/api/term/read?terms=${ask}`, { headers: headers(false), signal: ctl.signal });
      if (!res.ok) throw new Error(`the server answered ${res.status}`);
      data = await res.json();
    } catch {
      if (!ctl.signal.aborted) await sleep(1500); // the preview stopped or restarts
      continue;
    }
    for (const news of data.terminals) {
      const t = terms.get(news.id);
      if (!t || t.exited) continue;
      if (news.gone) { ended(t, null); continue; }
      if (news.dropped) t.term.write('\x1b[2m[older output was dropped]\x1b[0m\r\n');
      t.since = news.next;
      if (news.data) t.term.write(decodeBase64(news.data));
      if (news.exit_code !== null && news.exit_code !== undefined) ended(t, news.exit_code);
    }
  }
}

function ended(t, code) {
  t.exited = true;
  t.tab.classList.add('ended');
  const why = code === null ? 'this terminal is gone' : `the program ended with code ${code}`;
  t.term.write(`\r\n\x1b[2m[${why}; close the tab or open a new one]\x1b[0m\r\n`);
}

function activate(t) {
  active = t;
  for (const o of terms.values()) {
    o.pane.hidden = o !== t;
    o.tab.classList.toggle('active', o === t);
  }
  fitActive();
  t.term.focus();
}

function fitActive() {
  if (!active || active.pane.hidden) return;
  try { active.fit.fit(); } catch { /* not laid out yet */ }
}

async function newTerm() {
  message('');
  const view = createView();
  try { view.fit.fit(); } catch { /* not laid out yet */ }
  try {
    const r = await post('/api/term/new', { cols: view.term.cols, rows: view.term.rows });
    const info = r.terminals.find((x) => x.id === r.id) || { id: r.id };
    activate(attach(view, info));
  } catch (e) {
    view.term.dispose();
    view.pane.remove();
    message(`Could not open a terminal: ${e.message}`);
  }
}

async function closeTerm(t) {
  terms.delete(t.id);
  restartRead();
  if (!t.exited) await post('/api/term/close', { id: t.id }).catch(() => {});
  t.term.dispose();
  t.pane.remove();
  t.tab.remove();
  if (active === t) {
    const next = [...terms.values()].pop();
    active = null;
    if (next) activate(next);
    else message('No terminal open. Press + New to start one.');
  }
}

$('term-new').addEventListener('click', newTerm);
window.addEventListener('resize', fitActive);
readLoop();
new ResizeObserver(fitActive).observe($('term-panes'));
window.addEventListener('focus', () => { if (active) active.term.focus(); });

(async () => {
  const hint = $('term-hint');
  hint.textContent = 'AI tools started here find this preview through Locust\'s MCP server';
  let res;
  try {
    res = await fetch('/api/term/list', { headers: headers(false) });
  } catch (e) {
    message(`The preview server did not answer (${e.message}).`);
    return;
  }
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    message(data.error || `The preview server answered ${res.status}.`);
    $('term-new').disabled = true;
    return;
  }
  // Terminals opened earlier keep running while the page is closed: show them again, with the
  // output they kept.
  for (const info of data.terminals) {
    const view = createView();
    view.pane.hidden = true;
    attach(view, info);
  }
  const last = [...terms.values()].pop();
  if (last) {
    activate(last);
    post('/api/term/resize', { id: last.id, cols: last.term.cols, rows: last.term.rows }).catch(() => {});
  } else {
    newTerm();
  }
})();
