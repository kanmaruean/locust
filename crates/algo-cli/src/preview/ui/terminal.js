// Terminals of the Locust preview, shown with xterm.js. Each tab is a shell on this machine,
// started in the graph's folder with LOCUST_PREVIEW_URL and LOCUST_PREVIEW_TOKEN set, so an AI
// tool started here (Claude Code, Codex CLI, ...) can show its changes in the preview through
// Locust's MCP server. Keystrokes go to the server as POSTs; output comes back by long polls.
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

function message(text) {
  $('term-msg').textContent = text;
  $('term-msg').hidden = !text;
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
  readLoop(t);
  return t;
}

async function readLoop(t) {
  while (terms.has(t.id)) {
    let res;
    try {
      res = await fetch(`/api/term/read?id=${t.id}&since=${t.since}`, { headers: headers(false) });
    } catch {
      await sleep(1500); // the preview stopped or restarts
      continue;
    }
    if (res.status === 404) { ended(t, null); return; }
    if (!res.ok) { await sleep(1500); continue; }
    const bytes = new Uint8Array(await res.arrayBuffer());
    if (res.headers.get('X-Locust-Dropped')) t.term.write('\x1b[2m[older output was dropped]\x1b[0m\r\n');
    t.since = Number(res.headers.get('X-Locust-Offset') || t.since);
    if (bytes.length) t.term.write(bytes);
    const exit = res.headers.get('X-Locust-Exit');
    if (exit !== null) { ended(t, exit); return; }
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
