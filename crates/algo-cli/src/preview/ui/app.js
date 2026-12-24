// Locust preview window: look over a graph's model and edit its inputs with live re-evaluation.
// Plain JavaScript and WebGL2, nothing loaded from the internet. Served by `locust preview`.
'use strict';

// ---------------------------------------------------------------------------------------------
// JSON that keeps track of floats written as whole numbers (e.g. `2.0`), so saving does not turn
// them into integers: for `any`-typed ports (scripts, loops, lists) 2 and 2.0 run differently.
// ---------------------------------------------------------------------------------------------

function escapePointer(key) {
  return String(key).replace(/~/g, '~0').replace(/\//g, '~1');
}

// A JSON number at a position (sticky), with no length limit, as serde reads it.
const NUMBER = /-?(?:0|[1-9]\d*)(\.\d+)?([eE][+-]?\d+)?/y;

function parseJsonTracked(text) {
  const floats = new Set();
  let i = 0;
  const fail = (msg) => { throw new SyntaxError(`${msg} at character ${i}`); };
  const ws = () => { while (i < text.length && ' \t\n\r'.includes(text[i])) i++; };
  function value(ptr) {
    ws();
    const c = text[i];
    if (c === '{') {
      i++;
      const obj = {};
      ws();
      if (text[i] === '}') { i++; return obj; }
      for (;;) {
        ws();
        if (text[i] !== '"') fail('expected a key');
        const key = string();
        ws();
        if (text[i] !== ':') fail('expected ":"');
        i++;
        // defineProperty keeps a `__proto__` key as an own key instead of changing the prototype.
        Object.defineProperty(obj, key, {
          value: value(`${ptr}/${escapePointer(key)}`),
          enumerable: true,
          writable: true,
          configurable: true,
        });
        ws();
        if (text[i] === ',') { i++; continue; }
        if (text[i] === '}') { i++; return obj; }
        fail('expected "," or "}"');
      }
    }
    if (c === '[') {
      i++;
      const arr = [];
      ws();
      if (text[i] === ']') { i++; return arr; }
      for (;;) {
        arr.push(value(`${ptr}/${arr.length}`));
        ws();
        if (text[i] === ',') { i++; continue; }
        if (text[i] === ']') { i++; return arr; }
        fail('expected "," or "]"');
      }
    }
    if (c === '"') return string();
    if (text.startsWith('true', i)) { i += 4; return true; }
    if (text.startsWith('false', i)) { i += 5; return false; }
    if (text.startsWith('null', i)) { i += 4; return null; }
    NUMBER.lastIndex = i;
    const m = NUMBER.exec(text);
    if (!m) fail('unexpected token');
    i += m[0].length;
    const n = Number(m[0]);
    if ((m[1] || m[2]) && Number.isInteger(n)) floats.add(ptr);
    return n;
  }
  function string() {
    const start = i;
    i++;
    while (i < text.length && text[i] !== '"') {
      if (text[i] === '\\') i++;
      i++;
    }
    if (i >= text.length) fail('unterminated string');
    i++;
    return JSON.parse(text.slice(start, i));
  }
  const v = value('');
  ws();
  if (i < text.length) fail('unexpected text after the graph');
  return { value: v, floats };
}

// Write JSON with 2-space indents, short arrays and objects on one line.
function stringifyTracked(root, isFloat) {
  const INLINE_MAX = 96;
  function num(n, ptr) {
    if (!Number.isFinite(n)) return '0';
    if (Number.isInteger(n) && Math.abs(n) < 1e15 && isFloat(ptr)) return `${n}.0`;
    return String(n);
  }
  function compact(v, ptr) {
    if (v === null || typeof v === 'boolean') return String(v);
    if (typeof v === 'number') return num(v, ptr);
    if (typeof v === 'string') return JSON.stringify(v);
    if (Array.isArray(v)) return `[${v.map((x, k) => compact(x, `${ptr}/${k}`)).join(', ')}]`;
    const keys = Object.keys(v);
    if (!keys.length) return '{}';
    return `{ ${keys.map((k) => `${JSON.stringify(k)}: ${compact(v[k], `${ptr}/${escapePointer(k)}`)}`).join(', ')} }`;
  }
  function pretty(v, ptr, indent) {
    if (v === null || typeof v !== 'object') return compact(v, ptr);
    const c = compact(v, ptr);
    if (ptr !== '' && c.length + indent.length <= INLINE_MAX && !c.includes('\\n')) return c;
    const inner = `${indent}  `;
    if (Array.isArray(v)) {
      if (!v.length) return '[]';
      return `[\n${v.map((x, k) => inner + pretty(x, `${ptr}/${k}`, inner)).join(',\n')}\n${indent}]`;
    }
    const keys = Object.keys(v);
    if (!keys.length) return '{}';
    return `{\n${keys
      .map((k) => `${inner}${JSON.stringify(k)}: ${pretty(v[k], `${ptr}/${escapePointer(k)}`, inner)}`)
      .join(',\n')}\n${indent}}`;
  }
  return `${pretty(root, '', '')}\n`;
}

// ---------------------------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------------------------

const $ = (id) => document.getElementById(id);

function el(tag, attrs, ...children) {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') node.className = v;
    else if (k === 'text') node.textContent = v;
    else if (k === 'style') Object.assign(node.style, v); // the CSP drops style attributes
    else if (k.startsWith('on')) node.addEventListener(k.slice(2), v);
    else node.setAttribute(k, v === true ? '' : v);
  }
  for (const c of children.flat()) {
    if (c === null || c === undefined || c === false) continue;
    node.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
  return node;
}

function fmt(n, digits = 4) {
  if (typeof n !== 'number' || !Number.isFinite(n)) return String(n);
  if (Number.isInteger(n)) return String(n);
  const a = Math.abs(n);
  if (a !== 0 && (a >= 1e6 || a < 1e-3)) return n.toExponential(3);
  return String(Number(n.toFixed(digits)));
}

function niceStep(raw) {
  if (!(raw > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const f = raw / p;
  return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p;
}

function niceCeil(v) {
  if (v <= 0) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(v)));
  for (const f of [1, 2, 2.5, 5, 10]) if (f * p >= v) return f * p;
  return 10 * p;
}

// The access token `locust preview` printed with the address: it arrives once as ?token=..., is
// kept for this origin (the terminal frame reads it too) and is dropped from the address bar.
const TOKEN_KEY = 'locust-preview-token';
(() => {
  const params = new URLSearchParams(location.search);
  const token = params.get('token');
  if (token) {
    localStorage.setItem(TOKEN_KEY, token);
    params.delete('token');
    const rest = params.toString();
    history.replaceState(null, '', location.pathname + (rest ? `?${rest}` : '') + location.hash);
  }
})();

async function api(method, path, body) {
  const init = { method, headers: { 'X-Locust-Token': localStorage.getItem(TOKEN_KEY) || '' } };
  if (body !== undefined) {
    init.headers['Content-Type'] = 'application/json';
    init.body = JSON.stringify(body);
  }
  const res = await fetch(path, init);
  return res;
}

// ---------------------------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------------------------

const S = {
  path: '',
  root: null,           // the graph as plain JSON
  // What the node editor shows: the graph itself, or the inside of a group (see resolveScope).
  scope: [],            // ids of the group nodes opened, outermost first
  doc: null,            // the graph, or the definition of the innermost open group
  group: null,          // that group's name
  base: '',             // JSON pointer of S.doc in the graph
  prefix: '',           // path of the open group node, before the ids of nodes inside it
  saved: [],            // groups saved for any graph: { name, meta, file }
  floats: new Set(),    // JSON pointers of whole numbers written as floats
  catalog: new Map(),   // op -> meta
  textInputs: new Map(),// "node.port" -> bytes, loaded from files with --text / --file or opened here
  fileNames: new Map(), // "node.port" -> name of a file opened in this window
  stamp: null,          // file stamp the page loaded or last saved
  ignoredStamp: null,   // a newer stamp the user chose not to load
  savedText: '',
  saving: 0,            // saves in flight
  saveGen: 0,           // counts saves started, so a file check that overlapped one is ignored
  undo: [],
  redo: [],
  lastEditAt: -Infinity,
  ranges: new Map(),    // slider ranges by JSON pointer, kept while editing
  preview: new Set(),   // node outputs shown on top of the declared outputs
  rawJson: new Set(),   // input pointers edited as JSON instead of with controls
  fieldDown: null,      // the input control the pointer holds (a slider being dragged)
  pendingRender: false, // a rebuild that waits for that control to be let go
  hiddenLayers: new Set(),
  evalPhase: 'idle',    // 'idle', 'queued', 'running', or 'again': running, with another run to follow
  workingTimer: 0,
  toastTimer: 0,
  fittedOnce: false,
  lastResult: null,
  draftShown: false,    // the view shows a coarse model from a slider drag, to be redrawn in full
  sendAll: false,       // ask for every layer's arrays, not only those the viewer lacks
};

// Take a graph as the one being edited.
function setRoot(root, floats) {
  S.root = root;
  S.floats = floats;
  resolveScope();
  pullTool.cancel(); // a point is dragged in the graph it was pressed in
}

// Point S.doc at the group that S.scope opens. Groups that went away (undo, a reload, an AI's
// update) are closed.
function resolveScope() {
  const open = [];
  Object.assign(S, { doc: S.root, group: null, base: '' });
  for (const id of S.scope) {
    const node = S.doc.nodes.find((n) => n.id === id);
    const name = node ? Groups.nameOf(node.op) : null;
    if (name === null || !Groups.has(S.root.groups, name) || !Array.isArray(S.root.groups[name].nodes)) break;
    Object.assign(S, { doc: S.root.groups[name], group: name, base: `/groups/${escapePointer(name)}` });
    open.push(id);
  }
  S.scope = open;
  S.prefix = open.map((id) => `${id}/`).join('');
  metas.clear();
}

// Ports of an operator or of one of the graph's groups. A group's are worked out from the nodes
// inside it, and kept until the next edit.
const metas = new Map();
function opMeta(op) {
  if (Groups.nameOf(op) === null) return S.catalog.get(op);
  if (!metas.has(op)) metas.set(op, Groups.meta(S.root, S.catalog, op));
  return metas.get(op);
}

// The outputs of the level on show: the graph's, or those a group passes on.
function levelOutputs() {
  const outputs = S.doc.outputs || [];
  return S.group === null ? outputs : outputs.map((o) => o.from);
}

// Whether a file given with --text or --file, or opened here, fills an input. Files go to inputs of
// the graph's own nodes only.
function isFileInput(ep) {
  return !S.prefix && S.textInputs.has(ep);
}

function graphText() {
  return stringifyTracked(S.root, (ptr) => S.floats.has(ptr) || isNumberPortPointer(ptr));
}

// A pointer inside a literal input of a `number`-typed port: whole numbers there are written as
// floats, like the examples do.
function isNumberPortPointer(ptr) {
  const m = /^(?:\/groups\/([^/]+))?\/nodes\/(\d+)\/inputs\/([^/]+)/.exec(ptr);
  if (!m) return false;
  const plain = (k) => k.replace(/~1/g, '/').replace(/~0/g, '~');
  const level = m[1] === undefined ? S.root : S.root.groups[plain(m[1])];
  const port = portSpec(level.nodes[Number(m[2])], plain(m[3]));
  return !!port && port.value_type === 'number';
}

function portSpec(node, name) {
  const meta = node && opMeta(node.op);
  return meta ? meta.inputs.find((p) => p.name === name) : undefined;
}

function nodeIndex(id) {
  return S.doc.nodes.findIndex((n) => n.id === id);
}

function incomingWires() {
  const map = new Map();
  for (const w of S.doc.wires || []) map.set(w.to, w.from);
  return map;
}

// Slider ranges from the optimize block's genes: "pointer" -> {min, max, step}.
function geneRanges() {
  const out = new Map();
  const genes = (S.doc.optimize && S.doc.optimize.genes) || [];
  for (const g of genes) {
    const targets = [];
    if (g.input) targets.push({ input: g.input, pointer: g.pointer || '' });
    for (const t of g.targets || []) targets.push({ input: t.input, pointer: t.pointer || '' });
    for (const t of targets) {
      const dot = t.input.indexOf('.');
      if (dot < 0) continue;
      const idx = nodeIndex(t.input.slice(0, dot));
      if (idx < 0) continue;
      const base = `/nodes/${idx}/inputs/${escapePointer(t.input.slice(dot + 1))}${t.pointer}`;
      const range = { min: g.min, max: g.max, step: g.step, gene: g.name || g.input || t.input };
      if (g.count) for (let k = 0; k < g.count; k++) out.set(`${base}/${k}`, range);
      else out.set(base, range);
    }
  }
  return out;
}

// ---------------------------------------------------------------------------------------------
// Editing
// ---------------------------------------------------------------------------------------------

function snapshot() {
  return { doc: JSON.stringify(S.root), floats: [...S.floats] };
}

function restore(snap) {
  setRoot(JSON.parse(snap.doc), new Set(snap.floats));
}

// Record an undo step before a change; edits within half a second (a slider drag) are one step.
function beginEdit(force) {
  const now = performance.now();
  if (force || now - S.lastEditAt > 500) {
    S.undo.push(snapshot());
    if (S.undo.length > 200) S.undo.shift();
    S.redo = [];
  }
  S.lastEditAt = now;
  metas.clear();
}

// Make a change that involves groups as one edit: `change` gets a copy of the graph to change in
// place and may give { error } instead. Gives its result, or null after showing the error.
function editGroups(change, opts = {}) {
  const attempt = () => {
    const root = Groups.lift(S.root, S.floats);
    return { root, result: change(root) || {} };
  };
  const { error } = attempt().result;
  if (error) { toast(error); return null; }
  if (!opts.sameStep) beginEdit(true);
  if (typeof graphEditor !== 'undefined') graphEditor.pinPositions();
  const { root, result } = attempt();
  const floats = new Set();
  setRoot(Groups.lower(root, floats), floats);
  S.ranges = new Map();
  S.rawJson.clear();
  S.lastEditAt = -Infinity; // the next edit is a step of its own
  return result;
}

// After an edit: rerender rebuilds the node editor (a node or wire changed); edits made with an
// input's own control leave it, so a slider being dragged stays under the pointer.
function afterEdit(rerender) {
  metas.clear();
  if (rerender) {
    forgetGonePreviews();
    renderGraph(true);
  }
  updateDirty();
  updateUndoButtons();
  scheduleEval();
  reportWorking();
}

// Tell the server which graph this window shows, so an AI can read the user's unsaved edits
// through MCP (preview_get_graph).
function reportWorking() {
  clearTimeout(S.workingTimer);
  S.workingTimer = setTimeout(() => {
    if (!S.root) return;
    api('POST', '/api/working', { text: graphText(), unsaved: isDirty() }).catch(() => {});
  }, 300);
}

function setLiteral(nodeIdx, port, value) {
  const node = S.doc.nodes[nodeIdx];
  if (!node.inputs) node.inputs = {};
  node.inputs[port] = value;
}

function setAtPointer(root, ptr, value) {
  const parts = ptr.split('/').slice(1).map((p) => p.replace(/~1/g, '/').replace(/~0/g, '~'));
  let obj = root;
  for (let k = 0; k < parts.length - 1; k++) obj = obj[parts[k]];
  obj[parts[parts.length - 1]] = value;
}

// Keep float marks in line when a list item is added or removed at `index` in the list at `ptr`.
function shiftFloats(ptr, index, delta) {
  const next = new Set();
  const prefix = `${ptr}/`;
  for (const f of S.floats) {
    if (!f.startsWith(prefix)) { next.add(f); continue; }
    const rest = f.slice(prefix.length);
    const slash = rest.indexOf('/');
    const k = Number(slash < 0 ? rest : rest.slice(0, slash));
    const tail = slash < 0 ? '' : rest.slice(slash);
    if (k < index) next.add(f);
    else if (delta < 0 && k === index) continue;
    else next.add(`${prefix}${k + delta}${tail}`);
  }
  S.floats = next;
}

function undo() {
  if (pullTool.cancel() || !S.undo.length) return;
  S.redo.push(snapshot());
  restore(S.undo.pop());
  S.lastEditAt = -Infinity;
  afterEdit(true);
}

function redo() {
  if (!S.redo.length) return;
  S.undo.push(snapshot());
  restore(S.redo.pop());
  S.lastEditAt = -Infinity;
  afterEdit(true);
}

function updateUndoButtons() {
  $('undo').disabled = !S.undo.length;
  $('redo').disabled = !S.redo.length;
}

function isDirty() {
  return S.doc && graphText() !== S.savedText;
}

function updateDirty() {
  const unsaved = !!isDirty();
  $('dirty').hidden = !unsaved;
  if (unsaved !== S.toldUnsaved) {
    S.toldUnsaved = unsaved;
    tellWindow({ kind: 'edited', unsaved });
  }
}

// The desktop app (crates/algo-app) shows this page in a window of its own. There `window.ipc`
// reaches the app; in a browser there is nobody to tell.
function tellWindow(message) {
  if (window.ipc) window.ipc.postMessage(JSON.stringify(message));
}

// While a field is typed in, undo and redo are the field's own. While the terminal has the
// keyboard they do nothing, so the shortcut never changes a graph nobody is looking at.
function editCommand(name, onGraph) {
  const at = document.activeElement;
  if (at && at.tagName === 'IFRAME') return;
  if (isTyping({ target: at })) document.execCommand(name);
  else onGraph();
}

// What the desktop app's menus and its close button call.
window.locustWindow = {
  undo() { editCommand('undo', undo); },
  redo() { editCommand('redo', redo); },
  save() { save(false); },
  async saveAndClose() {
    // The app waits for this answer, so it comes even when saving throws.
    try {
      await save(false);
    } finally {
      tellWindow({ kind: 'save-finished', unsaved: !!isDirty() });
    }
  },
  exportAs(format) { exportAs(format); },
  run() { scheduleEval(true); },
  center(mode) { setCenter(mode); },
  view(name) { viewer.setView(name); },
  terminal() { if (!$('term-toggle').hidden) toggleTerminal(); },
};

// ---------------------------------------------------------------------------------------------
// Input fields: the controls that edit a node's typed-in inputs. The node editor (graph.js) puts
// them on the nodes; in Model view the Inputs card over the 3D view shows the same rows.
// ---------------------------------------------------------------------------------------------

const GEOMETRY_TYPES = new Set(['point', 'plane', 'curve', 'mesh', 'brep', 'drawing', 'building', 'any']);
const WIRE_ONLY_TYPES = new Set(['curve', 'mesh', 'brep', 'drawing', 'building', 'load_case']);

// A node's outputs that can be drawn, by their path in the graph.
function geometryOutputs(node) {
  const meta = opMeta(node.op);
  if (!meta) return [];
  return meta.outputs.filter((o) => GEOMETRY_TYPES.has(o.value_type)).map((o) => `${S.prefix}${node.id}.${o.name}`);
}

// The nodes a path like `group_node/inner_node` goes through, or null when there is none like it.
function nodesAt(path, level = S.root) {
  for (const n of level.nodes || []) {
    if (n.id === path) return [n];
    const name = Groups.nameOf(n.op);
    if (name === null || !path.startsWith(`${n.id}/`) || !Groups.has(S.root.groups, name)) continue;
    const rest = nodesAt(path.slice(n.id.length + 1), S.root.groups[name]);
    if (rest) return [n, ...rest];
  }
  return null;
}

// Drop shown outputs of nodes that are no longer there.
function forgetGonePreviews() {
  for (const ep of S.preview) {
    const [path, port] = Groups.split(ep);
    const nodes = nodesAt(path);
    const meta = nodes && opMeta(nodes[nodes.length - 1].op);
    if (!meta || !meta.outputs.some((o) => o.name === port && GEOMETRY_TYPES.has(o.value_type))) S.preview.delete(ep);
  }
}

function shortJson(v, max = 24) {
  const s = JSON.stringify(v);
  return s.length > max ? `${s.slice(0, max - 1)}…` : s;
}

// Rebuild what shows the graph: the node editor and the Inputs card. A rebuild that is not forced
// (a run that came back with problems) waits while a field is in use, a slider held or a box with
// the caret in it, so running the graph never takes a control away from under the pointer.
function renderGraph(force = true) {
  if (typeof graphEditor !== 'undefined') graphEditor.render(force);
  quickInputs.render(force);
  pullTool.update();
}

const TYPING_TYPES = new Set(['text', 'number', 'search']);

function fieldBusy(host) {
  if (S.fieldDown && host.contains(S.fieldDown)) return true;
  const ae = document.activeElement;
  return !!ae && host.contains(ae) && (ae.tagName === 'TEXTAREA' || (ae.tagName === 'INPUT' && TYPING_TYPES.has(ae.type)));
}

function isFieldControl(t) {
  return !!(t && t.closest && t.closest('[data-ctl], label.check, .list-tools'));
}

function flushRenders() {
  if (!S.pendingRender || S.fieldDown) return;
  S.pendingRender = false;
  renderGraph(false);
}

// A rebuild replaces the controls; these put the caret back in the one that had it.
function focusMark(host) {
  const ae = document.activeElement;
  if (!ae || !host.contains(ae) || !ae.dataset.ctl) return null;
  const m = { ctl: ae.dataset.ctl, scroll: ae.scrollTop, start: null, end: null };
  try { m.start = ae.selectionStart; m.end = ae.selectionEnd; } catch { /* not a text box */ }
  return m;
}

function focusRestore(host, m) {
  if (!m) return;
  const t = host.querySelector(`[data-ctl="${CSS.escape(m.ctl)}"]`);
  if (!t) return;
  t.focus({ preventScroll: true });
  try { if (m.start !== null) t.setSelectionRange(m.start, m.end); } catch { /* not a text box */ }
  t.scrollTop = m.scroll;
}

function nodeErrors() {
  const map = new Map();
  const add = (id, text) => map.set(id, [...(map.get(id) || []), text]);
  const r = S.lastResult;
  if (!r || r.ok) return map;
  for (const issue of r.issues || []) {
    if (!issue.node_id) continue;
    for (const id of nodesHere(issue.node_id)) add(id, issue.port ? `${issue.port}: ${issue.message}` : issue.message);
  }
  if (r.node_id) for (const id of nodesHere(r.node_id)) map.set(id, [r.message || r.error]);
  return map;
}

// The nodes on show that a problem's node id is about. Problems inside a group are named
// `group:NAME/node` when the definition is wrong and `group_node/node` when a run failed there; the
// group nodes that lead to them are marked too.
function nodesHere(id) {
  const name = Groups.nameOf(id);
  if (name !== null) {
    const group = name.split('/')[0];
    if (group === S.group) return name.length > group.length ? [name.slice(group.length + 1)] : [];
    return S.doc.nodes.filter((n) => {
      const g = Groups.nameOf(n.op);
      return g !== null && Groups.closure(S.root.groups || {}, g).has(group);
    }).map((n) => n.id);
  }
  if (!id.startsWith(S.prefix)) return [];
  const rest = id.slice(S.prefix.length);
  return S.doc.nodes.filter((n) => n.id === rest || rest.startsWith(`${n.id}/`)).map((n) => n.id);
}

// The path of group nodes to the first use of a group.
function pathToGroup(name, level = S.root, trail = []) {
  for (const n of level.nodes || []) {
    const g = Groups.nameOf(n.op);
    if (g === null || !Groups.has(S.root.groups, g) || trail.length > 32) continue;
    if (g === name) return [...trail, n.id];
    const found = pathToGroup(name, S.root.groups[g], [...trail, n.id]);
    if (found) return found;
  }
  return null;
}

// Bring a node into view, by a problem's node id: on the canvas when the node editor shows (opening
// the group it is in), else in the Inputs card.
function jumpToNode(id) {
  const group = Groups.nameOf(id);
  let scope;
  let node = null;
  if (group !== null) {
    scope = pathToGroup(group.split('/')[0]);
    node = group.includes('/') ? group.slice(group.indexOf('/') + 1) : null;
  } else {
    const nodes = nodesAt(id);
    if (nodes) [scope, node] = [nodes.slice(0, -1).map((n) => n.id), nodes[nodes.length - 1].id];
  }
  if (!scope) return;
  if ($('graph').hidden) quickInputs.reveal(scope.length ? scope[0] : node);
  else graphEditor.openAt(scope, node);
}

function dropLiteral(nodeIdx, port) {
  const node = S.doc.nodes[nodeIdx];
  if (!node.inputs || !Object.prototype.hasOwnProperty.call(node.inputs, port)) return false;
  delete node.inputs[port];
  const base = `${S.base}/nodes/${nodeIdx}/inputs/${escapePointer(port)}`;
  for (const f of [...S.floats]) if (f === base || f.startsWith(`${base}/`)) S.floats.delete(f);
  S.rawJson.delete(base);
  return true;
}

// One input of a node as a row: a line with its name and, for a typed-in value, the control that
// edits it; lists, text and JSON get a block under the line.
// ctx: { wires: Map(to -> from), genes: Map(pointer -> range), dot: draw the port marker }
function fieldRow(node, idx, port, ctx) {
  const ep = `${node.id}.${port.name}`;
  const ptr = `${S.base}/nodes/${idx}/inputs/${escapePointer(port.name)}`;
  const inputs = node.inputs || {};
  const has = Object.prototype.hasOwnProperty.call(inputs, port.name);
  const from = ctx.wires.get(ep);
  const fromFile = isFileInput(ep);
  // Inside a group: the group's input that this one gets its value from.
  const outer = ctx.exposed && ctx.exposed.get(ep);
  const state = from ? 'wired' : has || fromFile || outer ? 'set' : port.required && port.default === undefined ? 'needed' : 'default';
  const isGene = [...ctx.genes.keys()].some((k) => k === ptr || k.startsWith(`${ptr}/`));
  const tip = [`${port.name}: ${port.value_type}${port.access === 'item' ? '' : ` ${port.access}`}`, port.description];
  const row = el('div', { class: `gport in ${state}${isGene ? ' gene' : ''}`, 'data-port': port.name });
  const line = el('div', { class: 'gline' });
  const name = el('span', { class: 'gport-name', text: port.name });
  if (ctx.dot) line.append(el('span', { class: `dot t-${port.value_type}`, 'data-side': 'in', 'data-port': port.name }));
  line.append(name);
  if (outer) line.append(el('span', { class: 'gport-in-tag', text: outer === port.name ? 'in' : `in: ${outer}`, title: `Comes from the group's input ${outer}.${WIRE_ONLY_TYPES.has(port.value_type) ? '' : ' The value here is used where a node leaves that input alone.'}` }));
  row.append(line);
  const note = (text) => line.append(el('span', { class: 'gnote', text }));
  const filePort = isFilePort(node, port);
  if (fromFile) {
    note(`${S.fileNames.get(ep) || 'file'}, ${Math.max(1, Math.round(S.textInputs.get(ep) / 1024))} KB`);
    tip.push(S.fileNames.has(ep) ? 'Opened in this window; saving keeps the file out of the graph.' : 'Loaded from a file given with --text or --file.');
    if (filePort) line.append(openFileButton(ep, 'Change'));
  } else if (filePort && !from) {
    line.append(openFileButton(ep, 'Open file'));
    tip.push('Open a file from this computer; saving keeps it out of the graph.');
  } else if (from) {
    if (!ctx.dot) note(`← ${from}`); // on the canvas the wire shows it
    tip.push(`Comes from ${from}.`);
  } else if (!has) {
    const hasDefault = port.default !== undefined;
    const start = hasDefault ? port.default : blankValue(port);
    if (!WIRE_ONLY_TYPES.has(port.value_type) && start !== undefined) {
      line.append(el('button', {
        type: 'button',
        class: `gset${hasDefault ? '' : ' blank'}`,
        'data-ctl': `${ptr}#set`,
        title: hasDefault ? `Default: ${JSON.stringify(port.default)}. Click to set your own value.` : 'Click to give this input a value.',
        text: hasDefault ? shortJson(port.default) : 'Set',
        onclick: () => {
          beginEdit(true);
          setLiteral(idx, port.name, JSON.parse(JSON.stringify(start)));
          afterEdit(true);
        },
      }));
    }
    if (hasDefault) tip.push(`Default: ${shortJson(port.default, 60)}`);
    else if (port.required) tip.push('Required: wire it from another node or give it a value.');
  } else {
    valueEditor(idx, port, inputs[port.name], ptr, ctx.genes, line, row);
  }
  if (isGene) tip.push('An optimizer gene: its slider uses the gene range.');
  if (!from && !fromFile) tip.push('Right-click for more.');
  name.title = tip.filter(Boolean).join('\n');
  return row;
}

// The `file` input of an import node, or a group's input that feeds one, which takes a file's
// contents.
function isFilePort(node, port) {
  if (S.prefix) return false;
  return !!port.opens_file || port.name === 'file' && port.value_type === 'text' && /^(import_|drawing_image$)/.test(node.op);
}

// A button that opens a file from this computer into an import node's input: the window keeps it
// and loads it into every run (like --file), so it never goes into the saved graph.
function openFileButton(ep, label) {
  return el('button', {
    type: 'button',
    class: 'gset',
    'data-ctl': `${ep}#file`,
    title: 'Open a file from this computer',
    text: label,
    onclick: () => {
      const picker = el('input', { type: 'file', accept: '.obj,.stl,.step,.stp,.p21,.ifc,.rfa,.dxf,.png,.jpg,.jpeg' });
      picker.addEventListener('change', () => {
        const file = picker.files && picker.files[0];
        if (!file) return;
        const reader = new FileReader();
        reader.onerror = () => toast(`Could not read ${file.name}.`);
        reader.onload = async () => {
          const res = await api('POST', '/api/file', { endpoint: ep, data_url: reader.result });
          const body = await res.json().catch(() => ({}));
          if (!res.ok || !body.ok) { toast(body.error || `Could not open ${file.name}.`); return; }
          S.textInputs.set(ep, body.bytes);
          S.fileNames.set(ep, file.name);
          renderGraph(true);
          scheduleEval(true);
          toast(`Opened ${file.name}.`);
        };
        reader.readAsDataURL(file);
      });
      picker.click();
    },
  });
}

// A value in the graph whose key is not an input of the node's operator: shown as JSON to fix.
function extraRow(node, idx, key) {
  const row = el('div', { class: 'gport in extra', 'data-port': key });
  row.append(el('div', { class: 'gline' },
    el('span', { class: 'gport-name', text: key, title: `Not an input of ${node.op}. Right-click to remove it.` }),
    el('span', { class: 'gnote', text: `not an input of ${node.op}` })));
  row.append(jsonEditor(idx, key, node.inputs[key]));
  return row;
}

// The right-click menu of an input: switch to JSON, go back to the default, set a value.
function portMenuItems(nodeId, portName) {
  const idx = nodeIndex(nodeId);
  if (idx < 0) return [];
  const node = S.doc.nodes[idx];
  const port = portSpec(node, portName);
  const ep = `${nodeId}.${portName}`;
  const ptr = `${S.base}/nodes/${idx}/inputs/${escapePointer(portName)}`;
  const has = Object.prototype.hasOwnProperty.call(node.inputs || {}, portName);
  const clear = () => { beginEdit(true); dropLiteral(idx, portName); afterEdit(true); };
  if (!port) return has ? [['Remove this value', clear]] : [];
  if (incomingWires().has(ep) || isFileInput(ep)) return [];
  const items = [];
  if (has) {
    const raw = S.rawJson.has(ptr);
    items.push([raw ? 'Edit with controls' : 'Edit as JSON (lists, trees)', () => {
      raw ? S.rawJson.delete(ptr) : S.rawJson.add(ptr);
      renderGraph(true);
    }]);
    if (port.default !== undefined) items.push([`Back to the default (${shortJson(port.default)})`, clear]);
    else if (!port.required) items.push(['Clear the value', clear]);
  } else if (!WIRE_ONLY_TYPES.has(port.value_type)) {
    const start = port.default !== undefined ? port.default : blankValue(port);
    if (start !== undefined) {
      items.push([port.default !== undefined ? 'Set my own value' : 'Give it a value', () => {
        beginEdit(true);
        setLiteral(idx, portName, JSON.parse(JSON.stringify(start)));
        afterEdit(true);
      }]);
    }
  }
  return items;
}

function blankValue(port) {
  switch (port.value_type) {
    case 'number': return 0;
    case 'int': return 0;
    case 'bool': return false;
    case 'point': case 'vector': return [0, 0, 0];
    case 'plane': return 'XY';
    case 'text': return '';
    case 'any': return 0;
    default: return undefined;
  }
}

function isVec3(v) {
  return Array.isArray(v) && v.length === 3 && v.every((x) => typeof x === 'number');
}

// The control for a typed-in value, by port type and the value's shape: short ones go on the
// line after the name, the rest in a block under it.
function valueEditor(idx, port, value, ptr, genes, line, row) {
  const t = port.value_type;
  const asInt = (p, v) => t === 'int' || (t === 'any' && Number.isInteger(v) && !S.floats.has(p));
  if (S.rawJson.has(ptr)) {
    row.append(jsonEditor(idx, port.name, value));
    return;
  }
  if (typeof value === 'number' && ['number', 'int', 'any'].includes(t)) {
    line.append(...slider(ptr, value, asInt(ptr, value), port.name, genes.get(ptr)));
    return;
  }
  if (typeof value === 'boolean' && ['bool', 'any'].includes(t)) {
    const text = el('span', { text: value ? 'true' : 'false' });
    const box = el('input', { type: 'checkbox', checked: value, 'data-ctl': `${ptr}#bool` });
    box.addEventListener('change', () => {
      text.textContent = box.checked ? 'true' : 'false';
      beginEdit(true);
      setAtPointer(S.root, ptr, box.checked);
      afterEdit(false);
    });
    line.append(el('label', { class: 'check gbool' }, box, text));
    return;
  }
  if (typeof value === 'string' && ['text', 'any'].includes(t)) {
    const ta = el('textarea', { spellcheck: 'false', 'data-ctl': `${ptr}#text`, rows: Math.min(8, Math.max(2, value.split('\n').length + 1)) });
    ta.value = value;
    ta.addEventListener('input', () => { beginEdit(false); setAtPointer(S.root, ptr, ta.value); afterEdit(false); });
    ta.addEventListener('keydown', (e) => {
      if (e.key === 'Tab' && !e.shiftKey) {
        e.preventDefault();
        ta.setRangeText('  ', ta.selectionStart, ta.selectionEnd, 'end');
        ta.dispatchEvent(new Event('input'));
      }
    });
    row.append(ta);
    return;
  }
  if (isVec3(value) && ['point', 'vector', 'any'].includes(t)) {
    line.append(...xyzBoxes(ptr, value));
    return;
  }
  if (Array.isArray(value)) {
    const allNums = value.every((x) => typeof x === 'number') && ['number', 'int', 'any'].includes(t);
    const allVecs = value.every(isVec3) && ['point', 'vector', 'any'].includes(t);
    if ((allNums || allVecs) && value.length <= 200) {
      line.append(el('span', { class: 'gnote', text: `${value.length} item${value.length === 1 ? '' : 's'}` }));
      value.forEach((item, k) => {
        const p = `${ptr}/${k}`;
        row.append(el('div', { class: 'gitem' },
          el('span', { class: 'idx', text: `[${k}]` }),
          ...(allNums ? slider(p, item, asInt(p, item), port.name, genes.get(p)) : xyzBoxes(p, item))));
      });
      row.append(listTools(ptr, value, allNums ? 0 : [0, 0, 0]));
      return;
    }
  }
  row.append(jsonEditor(idx, port.name, value));
}

function listTools(ptr, list, blank) {
  return el('div', { class: 'list-tools' },
    el('button', {
      type: 'button', title: 'Add an item at the end (a copy of the last)', text: '+ item',
      onclick: () => {
        beginEdit(true);
        const last = list.length ? list[list.length - 1] : blank;
        list.push(JSON.parse(JSON.stringify(last)));
        for (const f of [...S.floats]) {
          const prefix = `${ptr}/${list.length - 2}`;
          if (list.length >= 2 && (f === prefix || f.startsWith(`${prefix}/`))) S.floats.add(`${ptr}/${list.length - 1}${f.slice(prefix.length)}`);
        }
        afterEdit(true);
      },
    }),
    list.length > 1
      ? el('button', {
          type: 'button', title: 'Remove the last item', text: '− item',
          onclick: () => {
            beginEdit(true);
            list.pop();
            shiftFloats(ptr, list.length, -1);
            afterEdit(true);
          },
        })
      : null);
}

function sliderRange(ptr, value, isInt, name, gene) {
  if (gene) {
    const step = gene.step || (isInt ? 1 : niceStep((gene.max - gene.min) / 1000));
    return { min: gene.min, max: gene.max, step, gene: true };
  }
  let r = S.ranges.get(ptr);
  if (!r) {
    let min;
    let max;
    if (/deg/.test(name)) { min = -360; max = 360; }
    else if (value > 0) { min = 0; max = niceCeil(value * 2); }
    else if (value < 0) { min = -niceCeil(-value * 2); max = 0; }
    else { min = isInt ? 0 : -10; max = 10; }
    if (isInt) { min = Math.floor(min); max = Math.max(Math.ceil(max), min + 10); }
    r = { min, max };
    S.ranges.set(ptr, r);
  }
  if (value < r.min) r.min = isInt ? Math.floor(value * 1.5 - 1) : -niceCeil(-value * 1.5);
  if (value > r.max) r.max = isInt ? Math.ceil(value * 1.5 + 1) : niceCeil(value * 1.5);
  return { min: r.min, max: r.max, step: isInt ? 1 : niceStep((r.max - r.min) / 1000) };
}

// A slider and a number box that edit the same number: [range, box].
function slider(ptr, value, isInt, name, gene) {
  const r = sliderRange(ptr, value, isInt, name, gene);
  const range = el('input', { type: 'range', min: r.min, max: r.max, step: r.step, 'data-ctl': `${ptr}#range`, title: `${fmt(r.min)} to ${fmt(r.max)}${gene ? ' (optimizer gene range)' : ''}` });
  const box = el('input', { type: 'number', step: isInt ? 1 : 'any', 'data-ctl': `${ptr}#box` });
  range.value = value;
  box.value = value;
  const apply = (raw, fromBox) => {
    let v = Number(raw);
    if (raw === '' || !Number.isFinite(v)) { box.classList.add('invalid'); return; }
    box.classList.remove('invalid');
    if (isInt) v = Math.round(v);
    beginEdit(false);
    setAtPointer(S.root, ptr, v);
    if (fromBox) {
      const nr = sliderRange(ptr, v, isInt, name, gene);
      range.min = nr.min;
      range.max = nr.max;
      range.step = nr.step;
      range.value = v;
      range.title = `${fmt(nr.min)} to ${fmt(nr.max)}${gene ? ' (optimizer gene range)' : ''}`;
    } else {
      box.value = v;
    }
    afterEdit(false);
  };
  range.addEventListener('input', () => apply(range.value, false));
  box.addEventListener('input', () => apply(box.value, true));
  return [range, box];
}

// Three number boxes for a point or vector: [x, y, z].
function xyzBoxes(ptr, vec) {
  return ['x', 'y', 'z'].map((axis, k) => {
    const box = el('input', { type: 'number', step: 'any', class: 'gxyz', title: axis, placeholder: axis, 'data-ctl': `${ptr}/${k}#box` });
    box.value = vec[k];
    box.addEventListener('input', () => {
      const v = Number(box.value);
      if (box.value === '' || !Number.isFinite(v)) { box.classList.add('invalid'); return; }
      box.classList.remove('invalid');
      beginEdit(false);
      setAtPointer(S.root, `${ptr}/${k}`, v);
      afterEdit(false);
    });
    return box;
  });
}

function jsonEditor(idx, port, value) {
  const base = `${S.base}/nodes/${idx}/inputs/${escapePointer(port)}`;
  const ta = el('textarea', { spellcheck: 'false', 'data-ctl': `${base}#json` });
  ta.value = JSON.stringify(value, null, value && typeof value === 'object' && JSON.stringify(value).length > 60 ? 2 : 0);
  ta.rows = Math.min(8, Math.max(2, ta.value.split('\n').length));
  ta.addEventListener('input', () => {
    let parsed;
    try {
      parsed = parseJsonTracked(ta.value);
    } catch {
      ta.classList.add('invalid');
      return;
    }
    ta.classList.remove('invalid');
    beginEdit(false);
    setLiteral(idx, port, parsed.value);
    for (const f of [...S.floats]) if (f === base || f.startsWith(`${base}/`)) S.floats.delete(f);
    for (const f of parsed.floats) S.floats.add(base + f);
    afterEdit(false);
  });
  return ta;
}

// ---------------------------------------------------------------------------------------------
// Inputs card: in Model view the node editor is hidden, so the inputs that take typed-in values
// float over the 3D view, with the same controls as on the nodes.
// ---------------------------------------------------------------------------------------------

const QUICK_KEY = 'locust-preview-inputs-card';

const quickInputs = (() => {
  const card = $('quick');
  const list = $('quick-list');
  const filter = $('quick-filter');
  const toggle = $('quick-toggle');

  const active = () => $('graph').hidden; // Model view
  const isOpen = () => localStorage.getItem(QUICK_KEY) !== 'closed';

  function sync() {
    const on = active();
    toggle.hidden = !on;
    toggle.classList.toggle('on', isOpen());
    card.hidden = !(on && isOpen());
  }

  function render(force) {
    sync();
    if (card.hidden || !S.doc) return;
    if (!force && fieldBusy(list)) { S.pendingRender = true; return; }
    const mark = focusMark(list);
    const scroll = list.scrollTop;
    list.replaceChildren();
    const wires = incomingWires();
    const ctx = { wires, genes: geneRanges(), dot: false };
    const q = filter.value.trim().toLowerCase();
    const errors = nodeErrors();
    S.doc.nodes.forEach((node, idx) => {
      const meta = opMeta(node.op);
      if (!meta) return;
      if (q && !node.id.toLowerCase().includes(q) && !String(node.op).toLowerCase().includes(q)) return;
      const ports = meta.inputs.filter((p) => {
        const ep = `${node.id}.${p.name}`;
        return !wires.has(ep) && !isFileInput(ep) && !WIRE_ONLY_TYPES.has(p.value_type);
      });
      if (!ports.length) return;
      const err = errors.get(node.id);
      const group = el('div', { class: `qnode${err ? ' error' : ''}`, 'data-id': node.id },
        el('div', { class: 'qnode-head', title: meta.description },
          el('span', { class: 'qnode-id', text: node.id }),
          el('span', { class: 'qnode-op', text: node.op })));
      for (const p of ports) group.append(fieldRow(node, idx, p, ctx));
      if (err) group.append(el('div', { class: 'qnode-error', text: err.join('\n') }));
      list.append(group);
    });
    if (!list.children.length) {
      list.append(el('p', { class: 'empty', text: q ? 'No node matches the filter.' : 'No inputs take a typed-in value: every input is wired.' }));
    }
    list.scrollTop = scroll;
    focusRestore(list, mark);
  }

  function reveal(id) {
    localStorage.setItem(QUICK_KEY, 'open');
    filter.value = '';
    render(true);
    const group = list.querySelector(`.qnode[data-id="${CSS.escape(id)}"]`);
    if (!group) { toast(`${id} has no inputs to type in here. Switch to Both or Graph to see it.`); return; }
    group.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    group.classList.add('flash');
    setTimeout(() => group.classList.remove('flash'), 900);
  }

  toggle.addEventListener('click', () => {
    localStorage.setItem(QUICK_KEY, isOpen() ? 'closed' : 'open');
    render(true);
  });
  $('quick-close').addEventListener('click', () => {
    localStorage.setItem(QUICK_KEY, 'closed');
    render(true);
  });
  filter.addEventListener('input', () => render(true));
  list.addEventListener('contextmenu', (e) => {
    const t = e.target;
    if (t.tagName === 'TEXTAREA' || (t.tagName === 'INPUT' && TYPING_TYPES.has(t.type))) return;
    const row = t.closest('.gport.in');
    const group = t.closest('.qnode');
    if (!row || !group) return;
    const items = portMenuItems(group.dataset.id, row.dataset.port);
    if (!items.length) return;
    e.preventDefault();
    showMenu(e, items);
  });

  return { render, reveal };
})();

// ---------------------------------------------------------------------------------------------
// Right-click menu, shared by the node editor and the Inputs card
// ---------------------------------------------------------------------------------------------

function showMenu(e, items) {
  const menu = $('menu');
  menu.replaceChildren(...items.map(([label, fn, key]) => el('button', {
    type: 'button',
    onclick: () => { hideMenu(); fn(); },
  }, el('span', { text: label }), key ? el('span', { class: 'key', text: key }) : null)));
  menu.style.left = '0px';
  menu.style.top = '0px';
  menu.hidden = false;
  const w = menu.offsetWidth;
  const h = menu.offsetHeight;
  menu.style.left = `${Math.max(4, Math.min(e.clientX, window.innerWidth - w - 4))}px`;
  menu.style.top = `${Math.max(4, Math.min(e.clientY, window.innerHeight - h - 4))}px`;
}

function hideMenu() {
  $('menu').hidden = true;
}

// Which control the pointer holds, so a rebuild waits for it to let go.
document.addEventListener('pointerdown', (e) => {
  if (!$('menu').contains(e.target)) hideMenu();
  S.fieldDown = isFieldControl(e.target) ? e.target : null;
}, true);
const releaseField = () => {
  if (!S.fieldDown) return;
  S.fieldDown = null;
  flushRenders();
  // A drag drew coarse solids: run again in full now that the slider is let go.
  if (S.draftShown) scheduleEval(true);
};
document.addEventListener('pointerup', releaseField, true);
document.addEventListener('pointercancel', releaseField, true);
document.addEventListener('focusout', () => setTimeout(flushRenders, 0));

// ---------------------------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------------------------

// One run at a time, always of the newest graph, and every answer is drawn. Edits made while a run
// is under way go into the next one together, so a slider that keeps moving redraws as often as
// the graph can run.
function scheduleEval(force) {
  if (!force && !$('auto').checked) return;
  if (S.evalPhase === 'idle') {
    S.evalPhase = 'queued';
    setTimeout(runEval, 0); // edits made in one go are one run
  } else if (S.evalPhase === 'running') {
    S.evalPhase = 'again';
  }
}

// A slider or a point of the shape is held: solids are drawn coarse until it is let go.
function dragging() {
  return !!(S.fieldDown && S.fieldDown.matches && S.fieldDown.matches('input[type=range]')) || pullTool.pulling();
}

async function runEval() {
  S.evalPhase = 'running';
  $('busy').hidden = false;
  let result;
  try {
    const draft = dragging();
    const have = S.sendAll ? [] : viewer.keys();
    const res = await api('POST', '/api/eval', { graph: S.root, preview: [...S.preview], format: 'binary', have, draft, ...pullTool.request() });
    result = (res.headers.get('Content-Type') || '').startsWith('application/octet-stream')
      ? decodeScene(await res.arrayBuffer())
      : await res.json();
  } catch (e) {
    result = { ok: false, error: `The preview server did not answer (${e.message}). Is \`locust preview\` still running?` };
  }
  // A layer sent as "you have it" that the viewer no longer holds: ask again for all of them.
  S.sendAll = result.ok && result.layers.some((l) => l.reuse && !viewer.has(l.key));
  const unfinished = result.ok && (dragging() ? !result.settled : result.draft);
  const again = S.evalPhase === 'again' || S.sendAll || unfinished;
  S.evalPhase = 'idle';
  if (again) scheduleEval(true);
  else $('busy').hidden = true;
  if (!S.sendAll) showResult(result);
}

// The binary answer of /api/eval: "LCS1", the JSON part's length (u32), the JSON, padding to 4
// bytes, then the arrays the JSON points into with { at, len }. Arrays become views, not copies.
function decodeScene(buf) {
  const bytes = new Uint8Array(buf);
  if (String.fromCharCode(...bytes.subarray(0, 4)) !== 'LCS1') throw new Error('unknown answer format');
  const len = new DataView(buf).getUint32(4, true);
  const r = JSON.parse(new TextDecoder().decode(bytes.subarray(8, 8 + len)));
  const bin = (8 + len + 3) & ~3;
  const view = (Type, ref) => (ref ? new Type(buf, bin + ref.at, ref.len) : undefined);
  for (const l of r.layers || []) {
    if (l.mesh) {
      l.mesh.positions = view(Float32Array, l.mesh.positions);
      l.mesh.indices = view(Uint32Array, l.mesh.indices);
      l.mesh.colors = view(Uint8Array, l.mesh.colors);
    }
    for (const flat of [l.lines, l.solids]) {
      if (!flat) continue;
      flat.positions = view(Float32Array, flat.positions);
      flat.indices = view(Uint32Array, flat.indices);
    }
    if (l.points) l.points.positions = view(Float32Array, l.points.positions);
  }
  // 8-byte numbers may start at any multiple of 4, so these are copies.
  const doubles = (ref) => new Float64Array(buf.slice(bin + ref.at, bin + ref.at + ref.len * 8));
  for (const p of r.particles || []) if (p.points) [p.start, p.points] = [doubles(p.start), doubles(p.points)];
  return r;
}

// Fit the model the first time there is one to see and the view is on screen.
function fitModelOnce() {
  const r = S.lastResult;
  if (S.fittedOnce || !r || !r.ok || !r.layers.some((l) => l.bbox)) return;
  if (viewer.fit()) S.fittedOnce = true;
}

function showResult(r) {
  const hadErrors = S.lastResult && !S.lastResult.ok;
  S.lastResult = r;
  S.draftShown = !!(r.ok && r.draft);
  if (r.ok) {
    viewer.setLayers(r.layers, r.origin);
    fitModelOnce();
    $('view').classList.remove('stale');
  } else {
    $('view').classList.add('stale');
  }
  pullTool.update();
  if (hadErrors || !r.ok) renderGraph(false);
  renderLayers(r.ok ? r.layers : null);
  renderOutputs(r);
  renderMessages(r);
  renderStatus(r);
  const msg = $('view-msg');
  if (r.ok && !r.layers.some((l) => l.bbox)) {
    msg.hidden = false;
    msg.textContent = 'The outputs hold no geometry to draw. Their values are listed under Outputs. To draw a node\'s geometry, click the circle (○) in its header in the graph, or right-click the node and choose Show or hide in the 3D view.';
  } else {
    msg.hidden = true;
  }
}

const LAYER_COLORS = ['#4fa3d9', '#d9824f', '#9b6fd9', '#d94f7c', '#4fd9b5', '#c9d94f'];

function layerColor(layer, k) {
  if (layer.source === 'output') return '#2b2f35';
  return LAYER_COLORS[k % LAYER_COLORS.length];
}

function renderLayers(layers) {
  const host = $('layers');
  host.replaceChildren();
  if (!layers) { host.append(el('p', { class: 'empty', text: 'Fix the problems below to see the model.' })); return; }
  const drawable = layers.filter((l) => l.mesh || l.lines || l.solids || l.points || (l.notes && l.notes.length));
  if (!drawable.length) { host.append(el('p', { class: 'empty', text: 'Nothing to draw.' })); return; }
  layers.forEach((layer, k) => {
    if (!drawable.includes(layer)) return;
    const parts = [];
    if (layer.mesh) parts.push(`${layer.mesh.triangles.toLocaleString()} triangles`);
    if (layer.lines) parts.push(`${layer.lines.segments.toLocaleString()} segments`);
    if (layer.points) parts.push(`${layer.points.count.toLocaleString()} points`);
    const box = el('input', {
      type: 'checkbox',
      checked: !S.hiddenLayers.has(layer.endpoint),
      onchange: (e) => {
        e.target.checked ? S.hiddenLayers.delete(layer.endpoint) : S.hiddenLayers.add(layer.endpoint);
        viewer.redraw();
      },
    });
    const swatchColor = layer.source === 'output' ? (layer.mesh ? '#c9ccc8' : '#2b2f35') : layerColor(layer, k);
    host.append(el('label', { class: 'layer' },
      box,
      el('span', { class: 'swatch', style: { background: swatchColor } }),
      el('span', {},
        el('div', { class: 'name', text: layer.endpoint }),
        el('div', { class: 'meta', text: `${layer.source === 'preview' ? 'shown node · ' : ''}${parts.join(', ')}` }),
        ...(layer.notes || []).map((n) => el('div', { class: 'note', text: n })))));
  });
}

function renderOutputs(r) {
  const host = $('outputs');
  host.replaceChildren();
  if (!r.ok) { host.append(el('p', { class: 'empty', text: 'No results while the graph has problems.' })); return; }
  const all = [
    ...r.report.outputs.map((o) => [o, false]),
    ...(r.preview_report || []).map((o) => [o, true]),
  ];
  if (!all.length) { host.append(el('p', { class: 'empty', text: 'The graph declares no outputs.' })); return; }
  for (const [o, shown] of all) {
    const dl = el('dl');
    const add = (k, v) => dl.append(el('dt', { text: k }), el('dd', { text: v }));
    add('items', `${o.items} in ${o.branches} branch${o.branches === 1 ? '' : 'es'}`);
    if (o.value_types.length) add('types', o.value_types.join(', '));
    const m = o.combined_mesh_stats;
    if (m) {
      add('mesh', `${m.vertex_count.toLocaleString()} vertices, ${m.face_count.toLocaleString()} triangles`);
      add('closed', m.is_watertight ? 'yes (watertight)' : 'no');
      if (m.size) add('size', m.size.map((x) => fmt(x, 3)).join(' × '));
      if (typeof m.surface_area === 'number') add('area', fmt(m.surface_area, 3));
    }
    const b = o.brep_stats;
    if (b) add('solid', `${b.shell_count} shell(s), ${b.face_count} faces, ${b.edge_count} edges`);
    if (o.number_range) add('range', `${fmt(o.number_range[0])} … ${fmt(o.number_range[1])}`);
    const card = el('div', { class: 'output' },
      el('div', { class: 'name' }, o.endpoint, shown ? el('span', { class: 'badge', text: 'shown node' }) : null),
      dl);
    if (o.values && o.values.length) {
      const texts = o.values.filter((v) => typeof v === 'string');
      if (texts.length === o.values.length) {
        card.append(el('pre', { text: texts.join('\n') }));
      } else {
        const show = (n) => o.values.slice(0, n).map((v) => (Array.isArray(v) ? `[${v.map((x) => fmt(x)).join(', ')}]` : typeof v === 'number' ? fmt(v) : String(v))).join('\n');
        const pre = el('pre', { text: show(12) });
        card.append(pre);
        if (o.values.length > 12) {
          const more = el('button', { type: 'button', class: 'more', text: `Show all ${o.values.length}` });
          more.addEventListener('click', () => { pre.textContent = show(o.values.length); more.remove(); });
          card.append(more);
        }
      }
    }
    host.append(card);
  }
}

function renderMessages(r) {
  const host = $('messages');
  host.replaceChildren();
  const msg = (cls, text, nodeId) => {
    const line = el('div', { class: `msg ${cls}` });
    if (nodeId) {
      line.append(el('a', { text: nodeId.replace(Groups.PREFIX, '').replaceAll('/', ' › '), onclick: () => jumpToNode(nodeId) }), ': ');
    }
    line.append(text);
    host.append(line);
  };
  if (r.ok) {
    msg('ok', `Ran in ${fmt(r.eval_ms, 1)} ms.`);
    if (r.report.skipped_nodes && r.report.skipped_nodes.length) {
      msg('ok', `Not run (no output needs them): ${r.report.skipped_nodes.join(', ')}.`);
    }
  } else {
    msg('error', r.error);
    for (const issue of r.issues || []) {
      const where = issue.port ? `${issue.port}: ` : '';
      msg('error', `${where}${issue.message}${issue.suggestion ? ` (${issue.suggestion})` : ''}`, issue.node_id);
    }
    if (r.node_id && r.message) msg('error', r.message, r.node_id);
  }
  for (const note of r.notes || []) msg('warn', note);
}

function renderStatus(r) {
  const host = $('status');
  host.replaceChildren();
  host.append(el('span', { text: S.path }));
  if (r && r.ok) {
    const t = r.timing;
    const reused = t && t.nodes_reused ? ` (${t.nodes_reused} of ${t.nodes_run + t.nodes_reused} nodes kept)` : '';
    host.append(el('span', { text: `${fmt(r.eval_ms, 1)} ms${reused}`, title: t ? `run ${fmt(t.eval_ms, 1)} ms, geometry ${fmt(t.layers_ms, 1)} ms; ${t.layers_reused} layer(s) kept` : '' }));
    if (r.draft) host.append(el('span', { text: 'coarse while dragging' }));
    host.append(el('span', { text: `${r.triangles.toLocaleString()} triangles` }));
  } else if (r) {
    host.append(el('span', { class: 'error', text: 'The graph has problems: see Messages.' }));
  }
}

// ---------------------------------------------------------------------------------------------
// Viewer (WebGL2, Z up like Rhino)
// ---------------------------------------------------------------------------------------------

const M4 = {
  perspective(fovy, aspect, near, far) {
    const f = 1 / Math.tan(fovy / 2);
    const nf = 1 / (near - far);
    return [f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0];
  },
  lookAt(eye, target, up) {
    let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
    let l = Math.hypot(zx, zy, zz) || 1;
    zx /= l; zy /= l; zz /= l;
    let xx = up[1] * zz - up[2] * zy, xy = up[2] * zx - up[0] * zz, xz = up[0] * zy - up[1] * zx;
    l = Math.hypot(xx, xy, xz) || 1;
    xx /= l; xy /= l; xz /= l;
    const yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
    return [
      xx, yx, zx, 0,
      xy, yy, zy, 0,
      xz, yz, zz, 0,
      -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
      -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
      -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
      1,
    ];
  },
  mul(a, b) {
    const o = new Array(16);
    for (let c = 0; c < 4; c++) {
      for (let r = 0; r < 4; r++) {
        o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
      }
    }
    return o;
  },
};

function hexToRgb(hex) {
  const n = parseInt(hex.slice(1), 16);
  return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255];
}

const viewer = (() => {
  const canvas = $('gl');
  const gl = canvas.getContext('webgl2', { antialias: true, preserveDrawingBuffer: false });
  const cam = { target: [0, 0, 0], dist: 30, yaw: -Math.PI / 3, pitch: 0.5 };
  let sceneBox = null;
  // World point the positions are measured from: zero, or the scene's center when f32 would
  // round a model far from the origin (survey coordinates) out of shape.
  let origin = [0, 0, 0];
  let objects = [];  // { endpoint, kind, vao, count, buffers, ... } of the layers on screen
  // Each layer's objects by the layer's key, so an unchanged layer keeps its GPU buffers.
  let kept = new Map();
  let grid = null;
  const dots = new Map(); // points drawn over the layers (see setDots), by name
  let frame = 0;

  if (!gl) {
    const msg = $('view-msg');
    msg.hidden = false;
    msg.textContent = 'This browser cannot draw the model: WebGL2 is not available. The node editor, inputs and outputs still work.';
    return { setLayers() {}, fit() { return false; }, redraw() {}, setView() {}, keys() { return []; }, has() { return false; }, camera() { return null; }, setDots() {} };
  }

  function shader(type, src) {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
  }
  function program(vs, fs) {
    const p = gl.createProgram();
    gl.attachShader(p, shader(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, shader(gl.FRAGMENT_SHADER, fs));
    gl.bindAttribLocation(p, 0, 'aPos');
    gl.bindAttribLocation(p, 1, 'aCol');
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    const u = {};
    const n = gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS);
    for (let k = 0; k < n; k++) {
      const name = gl.getActiveUniform(p, k).name;
      u[name] = gl.getUniformLocation(p, name);
    }
    return { p, u };
  }

  // Flat-shaded triangles: the face normal comes from screen-space derivatives of the position,
  // so triangles can share vertices. The colour is per triangle (an array) or one for the mesh
  // (a constant attribute). Edges are drawn as lines on top.
  const meshProg = program(`#version 300 es
    layout(location=0) in vec3 aPos;
    layout(location=1) in vec3 aCol;
    uniform mat4 uMvp;
    out vec3 vPos;
    out vec3 vCol;
    void main() {
      vPos = aPos;
      vCol = aCol;
      gl_Position = uMvp * vec4(aPos, 1.0);
    }`, `#version 300 es
    precision highp float;
    in vec3 vPos;
    in vec3 vCol;
    uniform vec3 uEye;
    uniform vec3 uLight;
    out vec4 outColor;
    void main() {
      vec3 n = normalize(cross(dFdx(vPos), dFdy(vPos)));
      if (dot(n, uEye - vPos) < 0.0) n = -n;
      float key = max(dot(n, normalize(uLight)), 0.0);
      float fill = max(dot(n, normalize(uEye - vPos)), 0.0);
      float sky = 0.5 + 0.5 * n.z;
      vec3 c = vCol * (0.28 + 0.18 * sky + 0.42 * key + 0.22 * fill);
      outColor = vec4(c, 1.0);
    }`);

  const lineProg = program(`#version 300 es
    layout(location=0) in vec3 aPos;
    uniform mat4 uMvp;
    uniform float uPointSize;
    uniform vec4 uToward; // a place, and how far of the way there the points are drawn
    void main() {
      gl_Position = uMvp * vec4(mix(aPos, uToward.xyz, uToward.w), 1.0);
      gl_PointSize = uPointSize;
    }`, `#version 300 es
    precision highp float;
    uniform vec4 uColor;
    uniform float uRound;
    out vec4 outColor;
    void main() {
      if (uRound > 0.5) {
        vec2 d = gl_PointCoord - vec2(0.5);
        if (dot(d, d) > 0.25) discard;
      }
      outColor = uColor;
    }`);

  function freeObjects(list) {
    for (const o of list) {
      if (o.vao) gl.deleteVertexArray(o.vao);
      for (const b of o.buffers) gl.deleteBuffer(b);
      if (o.edges) freeObjects([o.edges]);
    }
  }

  function buffer(target, data) {
    const b = gl.createBuffer();
    gl.bindBuffer(target, b);
    gl.bufferData(target, data, gl.STATIC_DRAW);
    return b;
  }

  // An uncoloured mesh is uploaded as sent: shared vertices and an index buffer. A mesh with a
  // colour per triangle gets its own copy of each corner, so each triangle can hold its colour.
  function meshObject(layer) {
    const pos = layer.mesh.positions;
    const idx = layer.mesh.indices;
    const cols = layer.mesh.colors;
    const tris = idx.length / 3;
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    let o;
    if (!cols) {
      const pb = buffer(gl.ARRAY_BUFFER, pos);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      const ib = buffer(gl.ELEMENT_ARRAY_BUFFER, idx);
      o = { endpoint: layer.endpoint, kind: 'mesh', vao, count: tris * 3, buffers: [pb, ib], indexed: true, edgeSource: { positions: pos, indices: idx } };
    } else {
      const p = new Float32Array(tris * 9);
      const c = new Uint8Array(tris * 9);
      for (let t = 0; t < tris; t++) {
        for (let k = 0; k < 3; k++) {
          const v = idx[t * 3 + k] * 3;
          const at = (t * 3 + k) * 3;
          p[at] = pos[v]; p[at + 1] = pos[v + 1]; p[at + 2] = pos[v + 2];
          c[at] = cols[t * 3]; c[at + 1] = cols[t * 3 + 1]; c[at + 2] = cols[t * 3 + 2];
        }
      }
      const pb = buffer(gl.ARRAY_BUFFER, p);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
      const cb = buffer(gl.ARRAY_BUFFER, c);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.UNSIGNED_BYTE, true, 0, 0);
      o = { endpoint: layer.endpoint, kind: 'mesh', vao, count: tris * 3, buffers: [pb, cb], indexed: false, colored: true, edgeSource: { positions: pos, indices: idx } };
    }
    gl.bindVertexArray(null);
    return o;
  }

  // The triangle edges of a mesh as lines, made the first time Edges is turned on. An edge two
  // triangles share is drawn twice, which looks the same and costs less than finding pairs.
  function edgeObject(o) {
    if (o.edges || !o.edgeSource) return o.edges;
    const { positions, indices } = o.edgeSource;
    const tris = indices.length / 3;
    const e = new Uint32Array(tris * 6);
    for (let t = 0; t < tris; t++) {
      const a = indices[t * 3], b = indices[t * 3 + 1], c = indices[t * 3 + 2];
      e.set([a, b, b, c, c, a], t * 6);
    }
    o.edges = lineObject(o.endpoint, positions, e, [0.12, 0.13, 0.15, 0.75], 'edges');
    o.edgeSource = null;
    return o.edges;
  }

  function lineObject(endpoint, positions, indices, rgba, kind) {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const pb = buffer(gl.ARRAY_BUFFER, positions instanceof Float32Array ? positions : new Float32Array(positions));
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
    const buffers = [pb];
    let count = positions.length / 3;
    if (indices) {
      buffers.push(buffer(gl.ELEMENT_ARRAY_BUFFER, indices instanceof Uint32Array ? indices : new Uint32Array(indices)));
      count = indices.length;
    }
    gl.bindVertexArray(null);
    return { endpoint, kind, vao, count, buffers, color: rgba, indexed: !!indices };
  }

  // Layers sent with arrays are uploaded; a layer sent as "reuse" keeps the buffers it had under
  // the same key. Buffers of layers no longer in the scene are freed.
  function setLayers(layers, sceneOrigin) {
    const o = sceneOrigin || [0, 0, 0];
    // Keep the camera on the same world spot when the origin moves.
    for (let k = 0; k < 3; k++) cam.target[k] += origin[k] - o[k];
    origin = o;
    const next = [];
    const nextKept = new Map();
    let box = null;
    layers.forEach((layer, k) => {
      if (layer.bbox) {
        const lo = layer.bbox[0].map((x, i) => x - origin[i]);
        const hi = layer.bbox[1].map((x, i) => x - origin[i]);
        box = box ? [box[0].map((x, i) => Math.min(x, lo[i])), box[1].map((x, i) => Math.max(x, hi[i]))] : [lo.slice(), hi.slice()];
      }
      const preview = layer.source === 'preview';
      const color = hexToRgb(layerColor(layer, k));
      let objs = layer.key ? (nextKept.get(layer.key) || kept.get(layer.key)) : null;
      if (!objs) {
        objs = [];
        if (layer.mesh && layer.mesh.positions) objs.push(meshObject(layer));
        if (layer.lines && layer.lines.positions) objs.push(lineObject(layer.endpoint, layer.lines.positions, layer.lines.indices, null, 'lines'));
        if (layer.solids && layer.solids.positions) objs.push(lineObject(layer.endpoint, layer.solids.positions, layer.solids.indices, null, 'solids'));
        if (layer.points && layer.points.positions) objs.push(lineObject(layer.endpoint, layer.points.positions, null, null, 'points'));
      }
      // Colours follow the layer's place in the list, so they are set on every run.
      for (const obj of objs) {
        if (obj.kind === 'mesh') obj.color = preview ? color.map((x) => 0.35 + 0.65 * x) : [0.84, 0.85, 0.83];
        else obj.color = [...color, 1];
      }
      if (layer.key) nextKept.set(layer.key, objs);
      next.push(...objs);
    });
    const live = new Set(next);
    freeObjects(objects.filter((obj) => !live.has(obj)));
    objects = next;
    kept = nextKept;
    sceneBox = box;
    buildGrid();
    redraw();
  }

  function keys() {
    return [...kept.keys()];
  }

  function has(key) {
    return kept.has(key);
  }

  function buildGrid() {
    if (grid) freeObjects([grid.minor, grid.xAxis, grid.yAxis]);
    const box = sceneBox || [[-10, -10, 0], [10, 10, 0]];
    const size = Math.max(box[1][0] - box[0][0], box[1][1] - box[0][1], 1e-6);
    const step = niceStep(size / 10);
    if (origin.some((x) => x !== 0)) { buildGridAround(box, step); return; }
    const reach = Math.max(Math.abs(box[0][0]), Math.abs(box[1][0]), Math.abs(box[0][1]), Math.abs(box[1][1])) + step * 2;
    const n = Math.min(200, Math.ceil(reach / step));
    const ext = n * step;
    const minor = [];
    for (let k = -n; k <= n; k++) {
      if (k === 0) continue;
      minor.push(k * step, -ext, 0, k * step, ext, 0, -ext, k * step, 0, ext, k * step, 0);
    }
    grid = {
      minor: lineObject('grid', minor, null, [0.45, 0.48, 0.52, 0.35], 'grid'),
      xAxis: lineObject('grid', [-ext, 0, 0, ext, 0, 0], null, [0.78, 0.3, 0.27, 0.9], 'grid'),
      yAxis: lineObject('grid', [0, -ext, 0, 0, ext, 0], null, [0.3, 0.62, 0.35, 0.9], 'grid'),
    };
  }

  // A scene far from the world origin: grid lines on world multiples of the step around the
  // model, in the viewer's coordinates, and the axes only where they pass through it.
  function buildGridAround(box, step) {
    const span = [0, 1].map((k) => {
      let i0 = Math.floor((box[0][k] + origin[k]) / step) - 2;
      let i1 = Math.ceil((box[1][k] + origin[k]) / step) + 2;
      if (i1 - i0 > 400) { const mid = Math.round((i0 + i1) / 2); i0 = mid - 200; i1 = mid + 200; }
      return [i0, i1];
    });
    const at = (k, i) => i * step - origin[k];
    const z = -origin[2];
    const [x0, x1] = span[0].map((i) => at(0, i));
    const [y0, y1] = span[1].map((i) => at(1, i));
    const minor = [];
    for (let i = span[0][0]; i <= span[0][1]; i++) if (i !== 0) minor.push(at(0, i), y0, z, at(0, i), y1, z);
    for (let j = span[1][0]; j <= span[1][1]; j++) if (j !== 0) minor.push(x0, at(1, j), z, x1, at(1, j), z);
    const inside = (k) => span[k][0] <= 0 && span[k][1] >= 0;
    grid = {
      minor: lineObject('grid', minor, null, [0.45, 0.48, 0.52, 0.35], 'grid'),
      xAxis: lineObject('grid', inside(1) ? [x0, -origin[1], z, x1, -origin[1], z] : [], null, [0.78, 0.3, 0.27, 0.9], 'grid'),
      yAxis: lineObject('grid', inside(0) ? [-origin[0], y0, z, -origin[0], y1, z] : [], null, [0.3, 0.62, 0.35, 0.9], 'grid'),
    };
  }

  function eye() {
    const cp = Math.cos(cam.pitch);
    return [
      cam.target[0] + cam.dist * cp * Math.cos(cam.yaw),
      cam.target[1] + cam.dist * cp * Math.sin(cam.yaw),
      cam.target[2] + cam.dist * Math.sin(cam.pitch),
    ];
  }

  // The camera's axes: right, up, and back from the model to the eye.
  function axes() {
    const sy = Math.sin(cam.yaw), cy = Math.cos(cam.yaw), sp = Math.sin(cam.pitch), cp = Math.cos(cam.pitch);
    return { right: [-sy, cy, 0], up: [-sp * cy, -sp * sy, cp], back: [cp * cy, cp * sy, sp] };
  }

  // The camera in world coordinates, as pull.js takes it.
  function camera() {
    return {
      eye: eye().map((x, k) => x + origin[k]), ...axes(), tan: Math.tan((20 * Math.PI) / 180),
      width: canvas.clientWidth, height: Math.max(1, canvas.clientHeight),
    };
  }

  // Points drawn over the layers: `points` is a flat list of world coordinates, null for none. With
  // `front` they show through the model.
  function setDots(name, points, { color, size, front } = {}) {
    if (dots.has(name)) freeObjects([dots.get(name)]);
    dots.delete(name);
    if (points && points.length) {
      const o = lineObject(name, Float32Array.from(points, (v, i) => v - origin[i % 3]), null, color, 'points');
      dots.set(name, Object.assign(o, { size, front }));
    }
    redraw();
  }

  function sceneRadius() {
    if (!sceneBox) return 10;
    return Math.max(Math.hypot(sceneBox[1][0] - sceneBox[0][0], sceneBox[1][1] - sceneBox[0][1], sceneBox[1][2] - sceneBox[0][2]) / 2, 1e-3);
  }

  function draw() {
    frame = 0;
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(canvas.clientWidth * dpr));
    const h = Math.max(1, Math.round(canvas.clientHeight * dpr));
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    gl.viewport(0, 0, w, h);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ONE, gl.ONE_MINUS_SRC_ALPHA);

    const e = eye();
    const up = Math.abs(Math.cos(cam.pitch)) < 1e-4 ? [-Math.cos(cam.yaw), -Math.sin(cam.yaw), 0] : [0, 0, 1];
    // Clip planes around the scene (and the grid), wherever the camera has been moved to.
    const radius = sceneRadius();
    const center = sceneBox ? [0, 1, 2].map((k) => (sceneBox[0][k] + sceneBox[1][k]) / 2) : [0, 0, 0];
    const toCenter = Math.hypot(e[0] - center[0], e[1] - center[1], e[2] - center[2]);
    const far = toCenter + radius * 6 + cam.dist;
    const near = Math.max(far / 5000, toCenter - radius * 3, 1e-4);
    const mvp = M4.mul(M4.perspective((40 * Math.PI) / 180, w / h, near, far), M4.lookAt(e, cam.target, up));

    const lineCall = (o, pointSize, color = o.color) => {
      gl.uniform4fv(lineProg.u.uColor, color);
      gl.uniform1f(lineProg.u.uRound, o.kind === 'points' ? 1 : 0);
      gl.uniform1f(lineProg.u.uPointSize, pointSize);
      gl.bindVertexArray(o.vao);
      const mode = { points: gl.POINTS, solids: gl.TRIANGLES }[o.kind] || gl.LINES;
      if (o.indexed) gl.drawElements(mode, o.count, gl.UNSIGNED_INT, 0);
      else gl.drawArrays(mode, 0, o.count);
    };

    gl.useProgram(lineProg.p);
    gl.uniform4f(lineProg.u.uToward, 0, 0, 0, 0);
    if ($('grid').checked && grid) {
      gl.uniformMatrix4fv(lineProg.u.uMvp, false, mvp);
      gl.depthMask(false);
      for (const o of [grid.minor, grid.xAxis, grid.yAxis]) lineCall(o, 1);
      gl.depthMask(true);
    }

    const visible = objects.filter((o) => !S.hiddenLayers.has(o.endpoint));
    gl.useProgram(meshProg.p);
    gl.uniformMatrix4fv(meshProg.u.uMvp, false, mvp);
    gl.uniform3fv(meshProg.u.uEye, e);
    const ld = [e[0] - cam.target[0], e[1] - cam.target[1], e[2] - cam.target[2] + cam.dist * 0.8];
    const ll = Math.hypot(...ld) || 1;
    // Key light from above and a little to the side of the camera.
    gl.uniform3fv(meshProg.u.uLight, [ld[0] / ll + 0.2, ld[1] / ll - 0.2, ld[2] / ll]);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1, 1);
    for (const o of visible) {
      if (o.kind !== 'mesh') continue;
      gl.bindVertexArray(o.vao);
      if (o.indexed) {
        // One colour for the whole mesh: attribute 1 has no array, so it reads this value.
        gl.vertexAttrib3f(1, o.color[0], o.color[1], o.color[2]);
        gl.drawElements(gl.TRIANGLES, o.count, gl.UNSIGNED_INT, 0);
      } else {
        gl.drawArrays(gl.TRIANGLES, 0, o.count);
      }
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);

    gl.useProgram(lineProg.p);
    gl.uniformMatrix4fv(lineProg.u.uMvp, false, mvp);
    if ($('edges').checked) {
      gl.depthMask(false);
      for (const o of visible) if (o.kind === 'mesh') { const e = edgeObject(o); if (e) lineCall(e, 1); }
      gl.depthMask(true);
    }
    // The letters and arrowheads of drawings are filled in the colour of their lines.
    for (const o of visible) if (o.kind === 'lines' || o.kind === 'solids') lineCall(o, 1);
    for (const o of visible) if (o.kind === 'points') lineCall(o, 7 * dpr);
    // Nearer than the surface they lie on, which would cover half of each on a slope, and than the
    // tubes they are inside of in a frame.
    gl.uniform4f(lineProg.u.uToward, ...e, 0.02);
    gl.depthMask(false);
    for (const o of dots.values()) {
      if (o.front) gl.disable(gl.DEPTH_TEST);
      // On a white rim, to stand out from a model of any colour.
      lineCall(o, (o.size + 3) * dpr, [1, 1, 1, 0.9]);
      lineCall(o, o.size * dpr);
      gl.enable(gl.DEPTH_TEST);
    }
    gl.depthMask(true);
    gl.bindVertexArray(null);
  }

  function redraw() {
    if (!frame) frame = requestAnimationFrame(draw);
  }

  // False while the view is hidden (graph only): a 0-pixel canvas has no aspect to fit to.
  function fit() {
    if (!canvas.clientWidth || !canvas.clientHeight) return false;
    if (!sceneBox) { cam.target = [0, 0, 0]; cam.dist = 30; redraw(); return true; }
    cam.target = [0, 1, 2].map((k) => (sceneBox[0][k] + sceneBox[1][k]) / 2);
    const aspect = canvas.clientWidth / Math.max(1, canvas.clientHeight);
    const fov = ((40 * Math.PI) / 180) * Math.min(1, aspect);
    cam.dist = (sceneRadius() / Math.sin(fov / 2)) * 1.05;
    redraw();
    return true;
  }

  function setView(name) {
    if (name === 'fit') { fit(); return; }
    const views = {
      persp: [-Math.PI / 3, 0.5],
      top: [-Math.PI / 2, Math.PI / 2],
      front: [-Math.PI / 2, 0],
      right: [0, 0],
    };
    [cam.yaw, cam.pitch] = views[name];
    fit();
  }

  // Mouse: drag to orbit, right/shift/middle drag to pan, wheel to zoom.
  let drag = null;
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('pointerdown', (e) => {
    canvas.setPointerCapture(e.pointerId);
    drag = { x: e.clientX, y: e.clientY, pan: e.button === 2 || e.button === 1 || e.shiftKey };
    canvas.classList.add('dragging');
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const dx = e.clientX - drag.x;
    const dy = e.clientY - drag.y;
    drag.x = e.clientX;
    drag.y = e.clientY;
    if (drag.pan) {
      const s = (2 * cam.dist * Math.tan((20 * Math.PI) / 180)) / Math.max(1, canvas.clientHeight);
      const { right, up } = axes();
      for (let k = 0; k < 3; k++) cam.target[k] += (-dx * right[k] + dy * up[k]) * s;
    } else {
      cam.yaw -= dx * 0.008;
      cam.pitch = Math.max(-Math.PI / 2, Math.min(Math.PI / 2, cam.pitch + dy * 0.008));
    }
    redraw();
  });
  const endDrag = () => { drag = null; canvas.classList.remove('dragging'); };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    cam.dist = Math.max(1e-3, cam.dist * Math.exp(e.deltaY * (e.deltaMode === 1 ? 0.05 : 0.0015)));
    redraw();
  }, { passive: false });
  canvas.addEventListener('dblclick', fit);
  new ResizeObserver(redraw).observe(canvas);

  buildGrid();
  redraw();
  return { setLayers, fit, redraw, setView, keys, has, camera, setDots };
})();

// ---------------------------------------------------------------------------------------------
// Pulling points of a form-found shape in the 3D view (pull.js has the maths)
// ---------------------------------------------------------------------------------------------

const pullTool = (() => {
  const canvas = $('gl');
  const button = $('pull');
  const label = $('pull-label');
  const help = $('view-help');
  const orbitHelp = help.textContent;
  const pullHelp = 'Drag a point to pull it · Shift keeps it to an axis · Esc cancels · Double-click a pulled point to let it go · Drag elsewhere to orbit';
  const CLICK_PX = 3;

  // What the mode is doing, as one value:
  //   { is: 'off' }
  //   { is: 'ready', over }             over: the point under the pointer, or null
  //   { is: 'held', point, pointer }    a point is pressed and has not moved yet
  //   { is: 'pulling', point, pointer, to, axis }    the point follows the pointer to `to`
  // A point is { node, start, index, from, grab }: the index-th of the points its node starts from,
  // where it was when it was pressed, and how far on screen that was from the pointer. The graph
  // changes only when the point is let go: until then runs get a copy of it with the pull.
  let state = { is: 'off' };

  const solvers = () => (S.root ? S.root.nodes.filter((n) => n.op === 'form_find') : []);
  const nodeOf = (id) => solvers().find((n) => n.id === id);
  // The points of the last run, one entry for each form_find node.
  const shown = () => (S.lastResult && S.lastResult.ok && S.lastResult.particles) || [];
  const pullable = () => shown().filter((p) => p.points && nodeOf(p.node));
  const pullsOf = ({ node, start }) => Pull.pulls(nodeOf(node), start);

  function set(next) {
    state = next;
    drawHeld();
    canvas.classList.toggle('over-point', !!state.point || !!state.over);
    canvas.classList.toggle('dragging', state.is === 'pulling');
  }

  // The dot under the pointer, and the coordinates next to it while it is dragged.
  function drawHeld() {
    const point = state.point || state.over;
    const place = state.is === 'pulling' ? state.to : point && point.from;
    viewer.setDots('held', place, { color: [0.13, 0.5, 0.86, 1], size: 10, front: true });
    label.hidden = state.is !== 'pulling';
    if (label.hidden) return;
    const view = viewer.camera();
    const s = Pull.project(view, state.to);
    label.textContent = `${['x', 'y', 'z'].map((k, i) => `${k} ${state.to[i]}`).join('  ')}${state.axis ? `  along ${state.axis}` : ''}`;
    if (!s) return;
    const right = s[0] + 14 + label.offsetWidth <= view.width;
    Object.assign(label.style, { left: `${right ? s[0] + 14 : s[0] - 14 - label.offsetWidth}px`, top: `${Math.max(0, s[1] - 30)}px` });
  }

  // After a run or an edit: the button, the dots and the help line.
  function update() {
    const nodes = solvers();
    button.hidden = !nodes.length || !viewer.camera();
    if (button.hidden) state = { is: 'off' };
    // The point under the pointer is looked for again when the pointer moves next.
    else if (state.is === 'ready' || (state.point && !nodeOf(state.point.node))) state = { is: 'ready', over: null };
    const on = state.is !== 'off';
    button.classList.toggle('on', on);
    const all = [];
    const pulled = [];
    for (const p of on ? pullable() : []) {
      for (const v of p.points) all.push(v);
      for (const { to } of pullsOf(p)) pulled.push(...to);
    }
    viewer.setDots('points', all, { color: [0.13, 0.33, 0.55, 0.9], size: 5 });
    viewer.setDots('pulled', pulled, { color: [0.9, 0.42, 0.1, 1], size: 9, front: true });
    set(state);
    const problems = on ? problemsText() : '';
    help.classList.toggle('warn', !!problems);
    if (!on) help.textContent = orbitHelp;
    else help.textContent = !problems ? pullHelp : pullable().length ? `${problems} ${pullHelp}` : problems;
  }

  // Why some of the points can't be pulled, for the help line.
  function problemsText() {
    if (S.lastResult && !S.lastResult.ok) return 'Points can be pulled once the problems under Messages are fixed.';
    return shown().filter((p) => p.problem).map((p) => `The points of ${p.node} can't be pulled: ${p.problem}.`).join(' ');
  }

  function pointAt(pointer) {
    const lists = pullable();
    const view = viewer.camera();
    const hit = Pull.pick(view, lists.map((p) => ({ points: p.points, onTop: new Set(pullsOf(p).map((q) => q.index)) })), pointer);
    if (!hit) return null;
    const { node, start, points } = lists[hit.list];
    const from = Pull.at(points, hit.index);
    const s = Pull.project(view, from);
    return { node, start, index: hit.index, from, grab: [s[0] - pointer[0], s[1] - pointer[1]] };
  }

  function follow(pointer, lock) {
    const { point } = state;
    const { to, axis } = Pull.follow(viewer.camera(), point.from, pointer.map((x, k) => x + point.grab[k]), lock);
    const moved = state.is !== 'pulling' || to.some((x, k) => x !== state.to[k]);
    set({ is: 'pulling', point, pointer, to, axis });
    if (moved) scheduleEval(true);
  }

  // One undo step: pull a point to `to`, or let it go when that is null.
  function edit({ node, start, index }, to) {
    if (!nodeOf(node)) return;
    beginEdit(true);
    const lists = `/nodes/${S.root.nodes.findIndex((n) => n.id === node)}/inputs/pull_`;
    setRoot(Pull.put(S.root, node, start, index, to), new Set([...S.floats].filter((f) => !f.startsWith(lists))));
    S.lastEditAt = -Infinity;
    afterEdit(true);
    scheduleEval(true); // also with Live update off, as the view shows a frame of the drag
  }

  // Drop a drag. Gives whether there was one.
  function cancel() {
    if (!state.point) return false;
    const drew = state.is === 'pulling';
    set({ is: 'ready', over: null });
    if (drew) scheduleEval(true);
    return true;
  }

  function toggle() {
    if (button.hidden) return;
    cancel();
    set(state.is === 'off' ? { is: 'ready', over: null } : { is: 'off' });
    update();
    if (state.is === 'ready') scheduleEval(true); // the points come with a run
  }

  const pointerOf = (e) => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  // These come before the viewer's own, which a point under the pointer keeps the event from.
  const on = (type, fn) => canvas.addEventListener(type, (e) => { if (state.is !== 'off' && fn(e)) e.stopImmediatePropagation(); }, true);
  on('pointerdown', (e) => {
    if (state.is !== 'ready' || e.button !== 0) return false;
    const pointer = pointerOf(e);
    const point = pointAt(pointer);
    if (!point) { set({ is: 'ready', over: null }); return false; }
    canvas.setPointerCapture(e.pointerId);
    set({ is: 'held', point, pointer });
    return true;
  });
  on('pointermove', (e) => {
    const pointer = pointerOf(e);
    if (state.is === 'ready') {
      const over = e.buttons ? null : pointAt(pointer);
      if (over || state.over) set({ is: 'ready', over });
      return false;
    }
    if (state.is === 'pulling' || Math.hypot(pointer[0] - state.pointer[0], pointer[1] - state.pointer[1]) > CLICK_PX) follow(pointer, e.shiftKey);
    return true;
  });
  on('pointerup', () => {
    if (!state.point) return false;
    const { is, point, to } = state;
    set({ is: 'ready', over: is === 'pulling' ? { ...point, from: to } : point });
    if (is === 'pulling') edit(point, to);
    return true;
  });
  on('pointercancel', cancel);
  on('pointerleave', () => { if (state.over) set({ is: 'ready', over: null }); });
  on('dblclick', (e) => {
    const point = pointAt(pointerOf(e));
    if (!point || !pullsOf(point).some((p) => p.index === point.index)) return false;
    edit(point, null);
    return true;
  });
  // Zooming, or pressing Shift, moves the held point too.
  canvas.addEventListener('wheel', () => { if (state.is === 'pulling') follow(state.pointer, state.axis !== null); });
  for (const type of ['keydown', 'keyup']) {
    document.addEventListener(type, (e) => { if (e.key === 'Shift' && state.is === 'pulling') follow(state.pointer, type === 'keydown'); });
  }
  button.addEventListener('click', toggle);

  return {
    update,
    cancel,
    toggle,
    pulling: () => state.is === 'pulling',
    // What a run is asked for on top of the graph.
    request() {
      if (state.is === 'off') return {};
      const points_of = solvers().map((n) => n.id);
      if (state.is !== 'pulling') return { points_of };
      const { point: { node, start, index }, to } = state;
      return { points_of, pulling: node, graph: Pull.put(S.root, node, start, index, to) };
    },
  };
})();

// ---------------------------------------------------------------------------------------------
// Loading, saving, exporting, watching the file
// ---------------------------------------------------------------------------------------------

function showBanner(text, actions) {
  const b = $('banner');
  b.replaceChildren(el('span', { text }), el('span', { class: 'spacer' }), ...actions.map(([label, fn, primary]) =>
    el('button', { type: 'button', class: primary ? 'primary' : '', text: label, onclick: () => { b.hidden = true; fn(); } })));
  b.hidden = false;
}

function loadText(text, stamp) {
  let parsed;
  try {
    parsed = parseJsonTracked(text);
  } catch (e) {
    showBanner(`The graph file is not valid JSON: ${e.message}. Fix it in your editor; this window reloads it.`, [['OK', () => {}]]);
    // Not S.stamp: this window still holds the graph it loaded before, and a save must not
    // overwrite the file on disk without asking. Remembered only so the poll doesn't re-banner.
    S.ignoredStamp = stamp;
    return false;
  }
  if (!Array.isArray(parsed.value.nodes)) parsed.value.nodes = [];
  setRoot(parsed.value, parsed.floats);
  S.stamp = stamp;
  forgetGonePreviews();
  S.savedText = graphText();
  S.ranges = new Map();
  S.rawJson.clear();
  $('graph-desc').textContent = [S.root.name, S.root.description].filter(Boolean).join(' — ');
  document.title = `${S.root.name || S.path} · Locust preview`;
  renderGraph(true);
  updateDirty();
  updateUndoButtons();
  reportWorking();
  return true;
}

async function loadState() {
  const res = await api('GET', '/api/state');
  const st = await res.json();
  if (!st.ok) throw new Error(st.error);
  $('term-toggle').hidden = !st.terminal;
  S.path = st.path;
  $('file-name').textContent = st.file_name;
  S.catalog = new Map(st.catalog.map((m) => [m.op, m]));
  S.textInputs = new Map(st.text_inputs.map((t) => [t.endpoint, t.bytes]));
  return st;
}

async function reloadFromDisk() {
  const st = await loadState();
  if (loadText(st.text, st.stamp)) {
    S.undo = [];
    S.redo = [];
    updateUndoButtons();
    scheduleEval(true);
  }
}

async function save(force) {
  // While a save is in flight the file's stamp changes before this window learns it, so the file
  // watcher skips its check (see watchFile).
  S.saving++;
  S.saveGen++;
  try {
    await saveNow(force);
  } finally {
    S.saving--;
  }
}

async function saveNow(force) {
  const text = graphText();
  let res;
  let body;
  try {
    res = await api('POST', '/api/save', { text, base_stamp: S.stamp, force: !!force });
    body = await res.json();
  } catch (e) {
    showBanner(`Not saved: the preview server did not answer (${e.message}).`, [['OK', () => {}]]);
    return;
  }
  if (res.status === 409) {
    showBanner('The graph file changed on disk since this window loaded it.', [
      ['Overwrite it with my edits', () => save(true), true],
      ['Load the file instead', () => reloadFromDisk()],
      ['Cancel', () => {}],
    ]);
    return;
  }
  if (!body.ok) {
    showBanner(body.error, [['OK', () => {}]]);
    return;
  }
  S.stamp = body.stamp;
  S.ignoredStamp = null;
  S.savedText = text;
  updateDirty();
  reportWorking();
  const btn = $('save');
  btn.textContent = 'Saved';
  setTimeout(() => { btn.textContent = 'Save'; }, 1200);
}

async function exportAs(format) {
  $('busy').hidden = false;
  try {
    const res = await api('POST', `/api/export?format=${format}`, { graph: S.root, preview: [] });
    if (!res.ok) {
      const body = await res.json().catch(() => ({ error: `export failed (${res.status})` }));
      showBanner(`Export failed: ${body.error}${body.message ? `: ${body.message}` : ''}`, [['OK', () => {}]]);
      return;
    }
    const blob = await res.blob();
    const name = (/filename="([^"]+)"/.exec(res.headers.get('Content-Disposition') || '') || [])[1] || `model.${format}`;
    tellWindow({ kind: 'export', name });
    const a = el('a', { href: URL.createObjectURL(blob), download: name });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
    reportStepMode(res.headers);
    const note = res.headers.get('X-Locust-Export-Note');
    if (note) showBanner(`Exported ${name}. Note: ${note}`, [['OK', () => {}]]);
  } catch (e) {
    showBanner(`Export failed: ${e.message}`, [['OK', () => {}]]);
  } finally {
    $('busy').hidden = true;
  }
}

// Say which kind of STEP file was downloaded: a faceted one (one flat face per triangle) looks
// like a CAD file but cannot be edited, and large ones are refused by CAD importers.
function reportStepMode(headers) {
  const mode = headers.get('X-Locust-Step-Mode');
  const faces = Number(headers.get('X-Locust-Step-Faces') || 0).toLocaleString();
  if (mode === 'faceted_brep') {
    showBanner(`Faceted STEP: the graph outputs meshes, so its ${faces} triangles were written as flat faces, not exact surfaces. ` +
      'CAD tools cannot edit it and may refuse a file this large. For an editable part, end the graph in B-Rep nodes such as brep_pipe.',
    [['OK', () => {}]]);
  } else if (mode === 'advanced_nurbs_brep') {
    toast(`Exact NURBS STEP: ${faces} faces`);
  }
}

async function watchFile() {
  try {
    const gen = S.saveGen;
    const res = await api('GET', '/api/stamp');
    const { stamp } = await res.json();
    const saveOverlapped = S.saving > 0 || S.saveGen !== gen;
    if (!saveOverlapped && stamp && stamp !== S.stamp && stamp !== S.ignoredStamp) {
      if (!isDirty()) {
        await reloadFromDisk();
      } else {
        S.ignoredStamp = stamp;
        showBanner('The graph file changed on disk, and this window has unsaved edits.', [
          ['Load the file', () => reloadFromDisk(), true],
          ['Keep my edits', () => {}],
        ]);
      }
    }
  } catch {
    // The server stopped; the next eval says so.
  }
  setTimeout(watchFile, 1500);
}

// ---------------------------------------------------------------------------------------------
// Live updates: graphs an AI sends through Locust's MCP server
// ---------------------------------------------------------------------------------------------

function toast(text) {
  const t = $('toast');
  t.textContent = text;
  t.hidden = false;
  clearTimeout(S.toastTimer);
  S.toastTimer = setTimeout(() => { t.hidden = true; }, 4000);
}

// Give nodes without a position the one that the node with the same id has in `old`.
function keepLayout(level, old) {
  if (!level || !Array.isArray(level.nodes) || !Array.isArray(old.nodes)) return;
  const at = new Map(old.nodes.filter((n) => Array.isArray(n.pos)).map((n) => [n.id, n.pos]));
  for (const n of level.nodes) if (n && typeof n === 'object' && n.pos === undefined && at.has(n.id)) n.pos = [...at.get(n.id)];
}

// Show a graph sent from outside as an edit: it can be undone, and reaches the file only on Save.
function applyPushed(u) {
  let parsed;
  try {
    parsed = parseJsonTracked(u.graph_text);
  } catch (e) {
    toast(`A graph from ${u.source} could not be read: ${e.message}`);
    return;
  }
  const doc = parsed.value;
  if (!doc || typeof doc !== 'object') return;
  // An AI that leaves out the nodes' positions (most do) keeps the layout the user made: a node
  // with the same id stays where it was.
  if (!Array.isArray(doc.nodes)) doc.nodes = [];
  keepLayout(doc, S.root);
  if (doc.groups && typeof doc.groups === 'object') {
    for (const name of Object.keys(doc.groups)) if (Groups.has(S.root.groups, name)) keepLayout(doc.groups[name], S.root.groups[name]);
  }
  if (JSON.stringify(doc) === JSON.stringify(S.root)) return;
  beginEdit(true);
  setRoot(doc, parsed.floats);
  forgetGonePreviews();
  S.ranges = new Map();
  S.rawJson.clear();
  S.lastEditAt = -Infinity;
  $('graph-desc').textContent = [S.root.name, S.root.description].filter(Boolean).join(' — ');
  afterEdit(true);
  // A change from outside always runs, even with Live update off, so the view shows it.
  scheduleEval(true);
  const who = u.source === 'mcp' ? 'the AI (MCP)' : u.source;
  toast(`Updated by ${who}${u.note ? `: ${u.note}` : ''}. Undo takes it back; Save keeps it.`);
}

async function watchUpdates() {
  let since = null;
  for (;;) {
    try {
      const res = await api('GET', since === null ? '/api/updates' : `/api/updates?since=${since}`);
      if (!res.ok) throw new Error(`status ${res.status}`);
      const u = await res.json();
      if (since !== null && u.update && S.doc) applyPushed(u.update);
      since = u.seq;
    } catch {
      await new Promise((r) => setTimeout(r, 2000));
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Groups saved for other graphs
// ---------------------------------------------------------------------------------------------

async function loadSavedGroups() {
  try {
    const body = await (await api('GET', '/api/groups')).json();
    if (!body.ok) return;
    S.saved = body.groups.map((g) => {
      const { value, floats } = parseJsonTracked(g.text);
      return { name: g.name, meta: g.meta, file: Groups.lift(value, floats) };
    });
  } catch {
    // The server stopped; the next run says so.
  }
}

async function saveGroup(name, replace = false) {
  const floats = new Set();
  const file = Groups.lower(Groups.extract(Groups.lift(S.root, S.floats), name), floats);
  let res;
  let body;
  try {
    // The definitions sit at the same pointers as in the graph.
    res = await api('POST', '/api/groups/save', { text: stringifyTracked(file, (ptr) => floats.has(ptr) || isNumberPortPointer(ptr)), replace });
    body = await res.json();
  } catch (e) {
    showBanner(`${name} was not saved: the preview server did not answer (${e.message}).`, [['OK', () => {}]]);
    return;
  }
  if (res.status === 409) {
    showBanner(`Another version of ${name} is in your saved groups. Graphs that already use it keep their own copy.`, [
      ['Replace it', () => saveGroup(name, true), true],
      ['Cancel', () => {}],
    ]);
    return;
  }
  if (!body.ok) { showBanner(`${name} was not saved: ${body.error}`, [['OK', () => {}]]); return; }
  toast(body.same ? `${name} is in your saved groups already.` : `Saved ${name}. Add it to any graph from the node list.`);
  await loadSavedGroups();
}

// ---------------------------------------------------------------------------------------------
// Terminal dock
// ---------------------------------------------------------------------------------------------

const DOCK_KEY = 'locust-preview-terminal-height';

function toggleTerminal(show) {
  const dock = $('term-dock');
  const frame = $('term-frame');
  const open = show === undefined ? dock.hidden : show;
  if (open) {
    const h = Number(localStorage.getItem(DOCK_KEY)) || Math.round(window.innerHeight * 0.38);
    dock.style.height = `${Math.max(120, Math.min(h, window.innerHeight - 160))}px`;
    dock.hidden = false;
    // The terminal page (and with it the first shell) loads only once the dock is first opened.
    if (!frame.getAttribute('src')) frame.setAttribute('src', '/terminal.html');
    frame.focus();
    if (frame.contentWindow) frame.contentWindow.focus();
  } else {
    dock.hidden = true;
  }
  $('term-toggle').classList.toggle('on', open);
  viewer.redraw();
}

(() => {
  const handle = $('term-resize');
  const dock = $('term-dock');
  handle.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    handle.setPointerCapture(e.pointerId);
    dock.classList.add('dragging');
    const startY = e.clientY;
    const startH = dock.getBoundingClientRect().height;
    const move = (ev) => {
      const h = Math.max(120, Math.min(startH + startY - ev.clientY, window.innerHeight - 160));
      dock.style.height = `${h}px`;
    };
    const up = () => {
      handle.removeEventListener('pointermove', move);
      handle.removeEventListener('pointerup', up);
      dock.classList.remove('dragging');
      localStorage.setItem(DOCK_KEY, String(Math.round(dock.getBoundingClientRect().height)));
      viewer.redraw();
    };
    handle.addEventListener('pointermove', move);
    handle.addEventListener('pointerup', up);
  });
})();

// ---------------------------------------------------------------------------------------------
// The middle: 3D model, node graph, or both
// ---------------------------------------------------------------------------------------------

const CENTER_KEY = 'locust-preview-center';
const SPLIT_KEY = 'locust-preview-split';

function setCenter(mode) {
  if (!['model', 'graph', 'split'].includes(mode)) mode = 'split';
  localStorage.setItem(CENTER_KEY, mode);
  $('view').hidden = mode === 'graph';
  $('graph').hidden = mode === 'model';
  // The Inputs card of Model view is about the graph's own nodes.
  if (mode === 'model' && S.root && S.scope.length) { S.scope = []; resolveScope(); }
  $('split-resize').hidden = mode !== 'split';
  const share = Number(localStorage.getItem(SPLIT_KEY)) || 0.5;
  $('view').style.flex = mode === 'split' ? `${share} 1 0` : '1 1 0';
  $('graph').style.flex = mode === 'split' ? `${1 - share} 1 0` : '1 1 0';
  for (const b of document.querySelectorAll('[data-center]')) b.classList.toggle('on', b.dataset.center === mode);
  viewer.redraw();
  fitModelOnce();
  renderGraph();
}

(() => {
  const handle = $('split-resize');
  handle.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    handle.setPointerCapture(e.pointerId);
    const box = $('center').getBoundingClientRect();
    const move = (ev) => {
      const share = Math.max(0.15, Math.min(0.85, (ev.clientY - box.top) / box.height));
      $('view').style.flex = `${share} 1 0`;
      $('graph').style.flex = `${1 - share} 1 0`;
      localStorage.setItem(SPLIT_KEY, share.toFixed(3));
    };
    const up = () => {
      handle.removeEventListener('pointermove', move);
      handle.removeEventListener('pointerup', up);
      viewer.redraw();
      renderGraph();
    };
    handle.addEventListener('pointermove', move);
    handle.addEventListener('pointerup', up);
  });
})();

for (const b of document.querySelectorAll('[data-center]')) b.addEventListener('click', () => setCenter(b.dataset.center));

// ---------------------------------------------------------------------------------------------
// Wiring up
// ---------------------------------------------------------------------------------------------

function isTyping(e) {
  const t = e.target;
  return t && (t.tagName === 'TEXTAREA' || (t.tagName === 'INPUT' && !['checkbox', 'range'].includes(t.type)));
}

// The key of a shortcut on every keyboard layout. On a Thai or Russian one `key` is a letter of that
// alphabet, so the place on the keyboard counts, and for digits and ` it always does: with Ctrl,
// the 2 of a Thai keyboard is a slash. The desktop app's shortcuts use this too.
function keyOf(e) {
  if (e.code === 'Backquote') return '`';
  if (/^Digit/.test(e.code)) return e.code.slice(5);
  if (/^Key/.test(e.code) && e.key.length === 1 && e.key > '\x7f') return e.code.slice(3).toLowerCase();
  return e.key.toLowerCase();
}

document.addEventListener('keydown', (e) => {
  const mod = e.ctrlKey || e.metaKey;
  const key = keyOf(e);
  if (mod && key === 's') { e.preventDefault(); save(false); return; }
  if (e.ctrlKey && key === '`' && !$('term-toggle').hidden) { e.preventDefault(); toggleTerminal(); return; }
  if (mod && key === 'z' && !isTyping(e)) { e.preventDefault(); e.shiftKey ? redo() : undo(); return; }
  if (mod && key === 'y' && !isTyping(e)) { e.preventDefault(); redo(); return; }
  if (e.key === 'Escape' && !$('menu').hidden) { hideMenu(); return; }
  if (e.key === 'Escape' && pullTool.cancel()) return;
  if (typeof graphEditor !== 'undefined' && graphEditor.onKey(e)) return;
  if (mod || e.altKey || isTyping(e)) return;
  if (key === 'f') viewer.fit();
  if (key === 'p') pullTool.toggle();
  if (key === 'e') { $('edges').checked = !$('edges').checked; viewer.redraw(); }
});

$('undo').addEventListener('click', undo);
$('redo').addEventListener('click', redo);
$('run').addEventListener('click', () => scheduleEval(true));
$('auto').addEventListener('change', () => { if ($('auto').checked) scheduleEval(true); });
$('save').addEventListener('click', () => save(false));
$('term-toggle').addEventListener('click', () => toggleTerminal());
$('export').addEventListener('change', (e) => {
  const f = e.target.value;
  e.target.value = '';
  if (f) exportAs(f);
});
$('edges').addEventListener('change', viewer.redraw);
$('grid').addEventListener('change', viewer.redraw);
for (const b of document.querySelectorAll('[data-view]')) b.addEventListener('click', () => viewer.setView(b.dataset.view));
window.addEventListener('beforeunload', (e) => {
  if (isDirty()) { e.preventDefault(); e.returnValue = ''; }
});

(async () => {
  try {
    const st = await loadState();
    if (loadText(st.text, st.stamp)) scheduleEval(true);
    loadSavedGroups();
  } catch (e) {
    showBanner(`Could not load the graph: ${e.message}`, [['Retry', () => location.reload(), true]]);
  }
  renderStatus(null);
  setCenter(localStorage.getItem(CENTER_KEY) || 'split');
  setTimeout(watchFile, 1500);
  watchUpdates();
})();
