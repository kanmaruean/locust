// Locust preview: the graph editor. Nodes as boxes on a canvas you can pan and zoom, wires drawn
// between their ports. Add, move, wire, rename, duplicate and delete nodes, and type inputs'
// values on the nodes themselves (sliders, boxes, checkboxes, text); every change is an ordinary
// edit of the graph (undo, live re-run, Save, the AI's view over MCP).
// Loaded after app.js and uses its state (S) and helpers.
'use strict';

const graphEditor = (() => {
  // Node geometry, in canvas units. A node is its head, its outputs, then its inputs, each input
  // with its control; port positions and heights are read back from the boxes once drawn (see
  // measure), and estimated before that.
  const NODE_W = 256;
  const HEAD_H = 40;
  const ROW_H = 20;
  const IN_ROW_H = 22;
  const FOOT_H = 8;
  const COL_GAP = 300;
  const ROW_GAP = 28;
  const SVG_NS = 'http://www.w3.org/2000/svg';

  const pane = $('graph');
  const world = $('graph-world');
  // Wires are drawn in a group shifted into a large SVG box, so they can be clicked anywhere on
  // the canvas, also left of and above the origin.
  const SVG_OFFSET = 20000;
  const svgRoot = $('graph-wires');
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'g');
  svg.setAttribute('transform', `translate(${SVG_OFFSET} ${SVG_OFFSET})`);
  svgRoot.append(svg);
  const nodesHost = $('graph-nodes');
  const marquee = $('graph-marquee');
  const palette = $('graph-palette');
  const paletteInput = $('graph-palette-input');
  const paletteList = $('graph-palette-list');
  const crumbs = $('graph-crumbs');
  const card = $('graph-group');

  const G = {
    pan: { x: 40, y: 40 },
    zoom: 1,
    fitted: false,
    sel: new Set(),        // selected node ids
    selWires: new Set(),   // selected wires as "from>to"
    autoPos: new Map(),    // node id -> [x, y] for nodes without a saved position
    drag: null,            // what the pointer is doing
    hover: false,          // pointer over the pane (keys go to the editor)
    palette: null,         // { at: [x, y], connect: {from|to, type} | null, items, active }
    renameOf: null,        // node id being renamed
    boxes: new Map(),      // node id -> { h, ins: port -> y, outs: port -> y } measured from the boxes
    flash: null,           // node id to light up briefly (reveal)
    frame: 0,
    force: false,
    at: '',                // path of the group on show (S.prefix), '' for the graph itself
    views: new Map(),      // path -> { pan, zoom } of the levels left, to come back to
  };

  // --------------------------------------------------------------------------------------------
  // Helpers
  // --------------------------------------------------------------------------------------------

  const visible = () => !pane.hidden && pane.clientWidth > 0;
  const meta = (node) => opMeta(node.op);
  const isGroup = (node) => !!node && Groups.nameOf(node.op) !== null && Groups.has(S.root.groups, Groups.nameOf(node.op));
  const nodeById = (id) => S.doc.nodes.find((n) => n.id === id);
  const wireKey = (w) => `${w.from}>${w.to}`;
  const splitEp = Groups.split;

  const compatible = Groups.fits;

  // How tall an input's row will be: a line, plus a block for text, lists and JSON.
  function estimateRow(node, p, wired) {
    const inputs = node.inputs || {};
    if (wired.has(`${node.id}.${p.name}`) || !Object.prototype.hasOwnProperty.call(inputs, p.name)) return IN_ROW_H;
    const v = inputs[p.name];
    const lines = (n) => IN_ROW_H + 15 * Math.min(8, Math.max(2, n)) + 10;
    if (typeof v === 'string') return lines(v.split('\n').length + 1);
    if (Array.isArray(v) && !isVec3(v) && v.length <= 200 && v.every((x) => typeof x === 'number' || isVec3(x))) return IN_ROW_H * (v.length + 1) + 26;
    if (v && typeof v === 'object') return lines(JSON.stringify(v, null, 2).split('\n').length);
    return IN_ROW_H;
  }

  function estimateHeight(node) {
    const m = meta(node);
    const keys = Object.keys(node.inputs || {});
    if (!m) return HEAD_H + 24 + keys.length * 60 + FOOT_H;
    const wired = new Set((S.doc.wires || []).map((w) => w.to));
    let h = HEAD_H + m.outputs.length * ROW_H + 6 + FOOT_H;
    for (const p of m.inputs) h += estimateRow(node, p, wired);
    return h + keys.filter((k) => !m.inputs.some((p) => p.name === k)).length * 60;
  }

  function nodeHeight(node) {
    const b = G.boxes.get(node.id);
    return b ? b.h : estimateHeight(node);
  }

  // A saved position is two finite numbers; anything else counts as none.
  function hasPos(node) {
    return Array.isArray(node.pos) && node.pos.length === 2 && node.pos.every(Number.isFinite);
  }

  function posOf(node) {
    if (hasPos(node)) return node.pos;
    return G.autoPos.get(node.id) || [0, 0];
  }

  function inAnchor(node, port) {
    const [x, y] = posOf(node);
    const b = G.boxes.get(node.id);
    if (b && b.ins.has(port)) return [x, y + b.ins.get(port)];
    const m = meta(node);
    const k = m ? m.inputs.findIndex((p) => p.name === port) : -1;
    return [x, y + HEAD_H + (m ? m.outputs.length * ROW_H + 4 : 0) + Math.max(0, k) * IN_ROW_H + IN_ROW_H / 2];
  }

  function outAnchor(node, port) {
    const [x, y] = posOf(node);
    const b = G.boxes.get(node.id);
    if (b && b.outs.has(port)) return [x + NODE_W, y + b.outs.get(port)];
    const m = meta(node);
    const k = m ? m.outputs.findIndex((p) => p.name === port) : -1;
    return [x + NODE_W, y + HEAD_H + Math.max(0, k) * ROW_H + ROW_H / 2];
  }

  // Read port positions and heights back from the drawn boxes (layout pixels, which the canvas
  // zoom does not change).
  function measure() {
    G.boxes = new Map();
    for (const box of nodesHost.children) {
      const ins = new Map();
      const outs = new Map();
      for (const row of box.querySelectorAll('.gport')) {
        const dot = row.querySelector('.dot');
        if (!dot) continue;
        const y = box.clientTop + row.offsetTop + dot.offsetTop + dot.offsetHeight / 2;
        (row.classList.contains('out') ? outs : ins).set(row.dataset.port, y);
      }
      G.boxes.set(box.dataset.id, { h: box.offsetHeight, ins, outs });
    }
  }

  function portType(ep, side) {
    const [id, port] = splitEp(ep);
    const node = nodeById(id);
    const m = node && meta(node);
    const p = m && (side === 'out' ? m.outputs : m.inputs).find((q) => q.name === port);
    return p ? p.value_type : 'any';
  }

  function toWorld(clientX, clientY) {
    const r = pane.getBoundingClientRect();
    return [(clientX - r.left - G.pan.x) / G.zoom, (clientY - r.top - G.pan.y) / G.zoom];
  }

  // A colour per category, from a hue wheel of our own.
  const CATEGORY_HUES = {
    math: 152, logic: 200, list: 182, tree: 168, point: 214, vector: 226, curve: 18, mesh: 260,
    brep: 42, boolean: 330, transform: 286, structure: 4, physics: 100, climate: 58, energy: 74,
    loop: 310, script: 128, random: 342, plane: 238, drawing: 30, group: 192,
  };
  function categoryClass(cat) {
    return `cat-${CATEGORY_HUES[cat] !== undefined ? cat : 'other'}`;
  }

  // --------------------------------------------------------------------------------------------
  // Layout for nodes without a saved position
  // --------------------------------------------------------------------------------------------

  function predecessors() {
    const map = new Map(S.doc.nodes.map((n) => [n.id, []]));
    for (const w of S.doc.wires || []) {
      const [a] = splitEp(w.from);
      const [b] = splitEp(w.to);
      if (map.has(a) && map.has(b) && a !== b && !map.get(b).includes(a)) map.get(b).push(a);
    }
    return map;
  }

  // Columns by longest path from the sources, rows ordered to follow their inputs.
  function autoLayout() {
    const nodes = S.doc.nodes;
    const preds = predecessors();
    const depth = new Map();
    const visiting = new Set();
    const depthOf = (id) => {
      if (depth.has(id)) return depth.get(id);
      if (visiting.has(id)) return 0; // a cycle: the validator reports it
      visiting.add(id);
      let d = 0;
      for (const p of preds.get(id) || []) d = Math.max(d, depthOf(p) + 1);
      visiting.delete(id);
      depth.set(id, d);
      return d;
    };
    nodes.forEach((n) => depthOf(n.id));
    const cols = [];
    nodes.forEach((n, i) => {
      const d = depth.get(n.id);
      (cols[d] = cols[d] || []).push({ n, i });
    });
    const y = new Map();
    const out = new Map();
    cols.forEach((col, d) => {
      if (!col) return;
      const key = (e) => {
        const ps = (preds.get(e.n.id) || []).filter((p) => y.has(p));
        return ps.length ? ps.reduce((s, p) => s + y.get(p), 0) / ps.length : e.i * 1e-3;
      };
      col.sort((a, b) => key(a) - key(b) || a.i - b.i);
      let cy = 0;
      for (const e of col) {
        out.set(e.n.id, [d * COL_GAP, cy]);
        y.set(e.n.id, cy + nodeHeight(e.n) / 2);
        cy += nodeHeight(e.n) + ROW_GAP;
      }
    });
    return out;
  }

  function overlaps(x, y, h, skip) {
    return S.doc.nodes.some((n) => {
      if (n.id === skip) return false;
      const [nx, ny] = posOf(n);
      return x < nx + NODE_W + 20 && x + NODE_W + 20 > nx && y < ny + nodeHeight(n) + 12 && y + h + 12 > ny;
    });
  }

  // Positions for nodes without one. With none saved, the whole graph is laid out; otherwise a new
  // node (one an AI added, say) goes to the right of what feeds it, below anything in the way.
  function placeMissing() {
    const nodes = S.doc.nodes;
    const placed = nodes.filter(hasPos);
    G.autoPos = new Map();
    if (!placed.length) {
      G.autoPos = autoLayout();
      return;
    }
    const preds = predecessors();
    const minX = Math.min(...placed.map((n) => n.pos[0]));
    const maxY = Math.max(...placed.map((n) => n.pos[1] + nodeHeight(n)));
    for (const n of nodes) {
      if (hasPos(n)) continue;
      const ps = (preds.get(n.id) || []).map(nodeById).filter(Boolean);
      let x;
      let y;
      if (ps.length) {
        x = Math.max(...ps.map((p) => posOf(p)[0])) + COL_GAP;
        y = ps.reduce((s, p) => s + posOf(p)[1], 0) / ps.length;
      } else {
        x = minX;
        y = maxY + ROW_GAP;
      }
      const h = nodeHeight(n);
      let guard = 0;
      while (overlaps(x, y, h, n.id) && guard++ < 200) y += ROW_H * 2;
      G.autoPos.set(n.id, [x, y]);
    }
  }

  // Before the first layout edit, write every node's current position into the graph, so nodes
  // the user did not touch stay where they are seen.
  function pinPositions() {
    for (const n of S.doc.nodes) {
      if (!hasPos(n)) n.pos = posOf(n).map((v) => Math.round(v));
    }
    G.autoPos = new Map();
  }

  // --------------------------------------------------------------------------------------------
  // Rendering
  // --------------------------------------------------------------------------------------------

  // force: rebuild even while an input control is in use (see renderGraph in app.js).
  function requestRender(force = true) {
    G.force = G.force || force;
    if (!G.frame) {
      G.frame = requestAnimationFrame(() => {
        G.frame = 0;
        const f = G.force;
        G.force = false;
        render(f);
      });
    }
  }

  function applyTransform() {
    world.style.transform = `translate(${G.pan.x}px, ${G.pan.y}px) scale(${G.zoom})`;
    const step = 24 * G.zoom;
    pane.style.backgroundSize = `${step}px ${step}px`;
    pane.style.backgroundPosition = `${G.pan.x}px ${G.pan.y}px`;
    $('graph-zoom').textContent = `${Math.round(G.zoom * 100)}%`;
  }

  function render(force) {
    if (!S.doc || !visible()) return;
    showLevel();
    // Rebuilding would drop the name box being typed in; its end renders again.
    if (G.renameOf) return;
    if (!force && fieldBusy(nodesHost)) { S.pendingRender = true; return; }
    const mark = focusMark(nodesHost);
    // Drop selections of things that went away (undo, a reload, an AI's update).
    const ids = new Set(S.doc.nodes.map((n) => n.id));
    for (const id of [...G.sel]) if (!ids.has(id)) G.sel.delete(id);
    const keys = new Set((S.doc.wires || []).map(wireKey));
    for (const k of [...G.selWires]) if (!keys.has(k)) G.selWires.delete(k);
    placeMissing();
    renderNodes_();
    measure();
    // Placed with estimated heights: place again with the real ones.
    if (G.autoPos.size) {
      placeMissing();
      for (const box of nodesHost.children) {
        const [x, y] = posOf(nodeById(box.dataset.id));
        box.style.left = `${x}px`;
        box.style.top = `${y}px`;
      }
    }
    renderCard();
    if (!G.fitted && S.doc.nodes.length) { G.fitted = true; fit(); }
    applyTransform();
    renderWires();
    if (G.drag && G.drag.kind === 'wire') markTargets(true);
    $('graph-empty').hidden = S.doc.nodes.length > 0;
    renderCrumbs();
    focusRestore(nodesHost, mark);
  }

  // On moving into or out of a group: put away the selection and go back to where this level was
  // left, or fit it in view the first time.
  function showLevel() {
    if (G.at === S.prefix) return;
    G.views.set(G.at, { pan: { ...G.pan }, zoom: G.zoom });
    G.at = S.prefix;
    G.sel.clear();
    G.selWires.clear();
    G.renameOf = null;
    G.drag = null;
    closePalette();
    const view = G.views.get(S.prefix);
    G.fitted = !!view;
    if (view) { G.pan = { ...view.pan }; G.zoom = view.zoom; }
  }

  function renderNodes_() {
    const errors = nodeErrors();
    const outputs = new Set(levelOutputs());
    const ctx = { wires: incomingWires(), genes: geneRanges(), dot: true, exposed: exposedInputs() };
    const outNote = S.group === null ? 'A graph output.' : 'An output of this group.';
    const outMenu = S.group === null ? 'the graph outputs' : "this group's outputs";
    nodesHost.replaceChildren();
    S.doc.nodes.forEach((node, idx) => {
      const m = meta(node);
      const [x, y] = posOf(node);
      const err = errors.get(node.id);
      const box = el('div', {
        class: `gnode ${m ? categoryClass(m.category) : 'cat-unknown'}${G.sel.has(node.id) ? ' sel' : ''}${err ? ' error' : ''}${G.flash === node.id ? ' flash' : ''}${isGroup(node) ? ' group' : ''}`,
        'data-id': node.id,
      });
      box.style.left = `${x}px`;
      box.style.top = `${y}px`;
      const shownOuts = geometryOutputs(node);
      const shown = shownOuts.length && shownOuts.some((ep) => S.preview.has(ep));
      const head = el('div', { class: 'gnode-head', title: err ? err.join('\n') : m ? m.description : noOperator(node.op) },
        el('div', { class: 'gnode-titles' },
          el('div', { class: 'gnode-id', text: node.id }),
          el('div', { class: 'gnode-op', text: isGroup(node) ? `group · ${Groups.nameOf(node.op)}` : m ? `${node.op} · ${m.category}` : node.op })),
        isGroup(node) ? el('button', { type: 'button', class: 'gnode-open', title: 'Open this group to see and edit the nodes inside (Enter)', text: 'Open', 'data-action': 'open' }) : null,
        shownOuts.length
          ? el('button', {
              type: 'button',
              class: `gnode-eye${shown ? ' on' : ''}`,
              title: shown ? 'Stop showing this node in the 3D view' : "Show this node's geometry in the 3D view",
              text: shown ? '◉' : '○',
              'data-action': 'eye',
            })
          : null);
      box.append(head);
      const outs = el('div', { class: 'gnode-outs' });
      const ins = el('div', { class: 'gnode-ins' });
      if (m) {
        for (const p of m.outputs) {
          const ep = `${node.id}.${p.name}`;
          const isOut = outputs.has(ep);
          outs.append(el('div', { class: `gport out${isOut ? ' declared' : ''}`, title: `${p.name}: ${p.value_type}\n${p.description}${isOut ? `\n${outNote}` : ''}\nRight-click to ${isOut ? 'remove it from' : 'add it to'} ${outMenu}.`, 'data-port': p.name },
            isOut ? el('span', { class: 'gport-out-tag', text: 'out' }) : null,
            el('span', { class: 'gport-name', text: p.name }),
            el('span', { class: `dot t-${p.value_type}`, 'data-side': 'out', 'data-port': p.name })));
        }
        for (const p of m.inputs) ins.append(fieldRow(node, idx, p, ctx));
        for (const key of Object.keys(node.inputs || {})) {
          if (!m.inputs.some((p) => p.name === key)) ins.append(extraRow(node, idx, key));
        }
      } else {
        ins.append(el('div', { class: 'gnote-block', text: `${noOperator(node.op)}.` }));
        for (const key of Object.keys(node.inputs || {})) ins.append(extraRow(node, idx, key));
      }
      if (outs.children.length) box.append(outs);
      if (ins.children.length) box.append(ins);
      nodesHost.append(box);
    });
  }

  function noOperator(op) {
    const name = Groups.nameOf(op);
    return name === null ? `Locust has no operator '${op}'` : `This graph has no group '${name}'`;
  }

  function curve(a, b) {
    const dx = Math.max(40, Math.abs(b[0] - a[0]) * 0.45);
    return `M ${a[0]} ${a[1]} C ${a[0] + dx} ${a[1]}, ${b[0] - dx} ${b[1]}, ${b[0]} ${b[1]}`;
  }

  function renderWires() {
    svg.replaceChildren();
    for (const w of S.doc.wires || []) {
      const [a, ap] = splitEp(w.from);
      const [b, bp] = splitEp(w.to);
      const na = nodeById(a);
      const nb = nodeById(b);
      if (!na || !nb) continue;
      const d = curve(outAnchor(na, ap), inAnchor(nb, bp));
      const key = wireKey(w);
      const type = portType(w.from, 'out');
      const g = document.createElementNS(SVG_NS, 'g');
      g.setAttribute('class', `gwire t-${type}${G.selWires.has(key) ? ' sel' : ''}${G.sel.has(a) || G.sel.has(b) ? ' near' : ''}`);
      g.setAttribute('data-wire', key);
      const hit = document.createElementNS(SVG_NS, 'path');
      hit.setAttribute('d', d);
      hit.setAttribute('class', 'hit');
      const line = document.createElementNS(SVG_NS, 'path');
      line.setAttribute('d', d);
      line.setAttribute('class', 'line');
      const title = document.createElementNS(SVG_NS, 'title');
      title.textContent = `${w.from} → ${w.to}\nClick to select, Delete to remove.`;
      g.append(hit, line, title);
      svg.append(g);
    }
    if (G.drag && G.drag.kind === 'wire') {
      const t = document.createElementNS(SVG_NS, 'path');
      t.setAttribute('d', G.drag.fromSide === 'out' ? curve(G.drag.anchor, G.drag.at) : curve(G.drag.at, G.drag.anchor));
      t.setAttribute('class', `gwire-temp t-${G.drag.type}`);
      svg.append(t);
    }
  }

  // Show the selection without rebuilding the boxes (a rebuild between the two clicks of a
  // double-click would lose it).
  function refreshSelection() {
    for (const box of nodesHost.children) box.classList.toggle('sel', G.sel.has(box.dataset.id));
    for (const g of svg.children) {
      const key = g.getAttribute('data-wire');
      if (!key) continue;
      const [from, to] = key.split('>');
      g.classList.toggle('sel', G.selWires.has(key));
      g.classList.toggle('near', G.sel.has(splitEp(from)[0]) || G.sel.has(splitEp(to)[0]));
    }
  }

  // Move node boxes and wires without rebuilding (during a drag).
  function updatePositions() {
    for (const box of nodesHost.children) {
      const node = nodeById(box.dataset.id);
      if (!node) continue;
      const [x, y] = posOf(node);
      box.style.left = `${x}px`;
      box.style.top = `${y}px`;
    }
    renderWires();
  }

  function fit() {
    if (!S.doc || !S.doc.nodes.length || !visible()) return;
    placeMissing();
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const n of S.doc.nodes) {
      const [x, y] = posOf(n);
      x0 = Math.min(x0, x); y0 = Math.min(y0, y);
      x1 = Math.max(x1, x + NODE_W); y1 = Math.max(y1, y + nodeHeight(n));
    }
    const w = pane.clientWidth - (card.hidden ? 0 : card.offsetWidth + 8);
    const h = pane.clientHeight;
    const pad = 40;
    G.zoom = Math.max(0.15, Math.min(1.25, Math.min((w - 2 * pad) / (x1 - x0 || 1), (h - 2 * pad - 30) / (y1 - y0 || 1))));
    G.pan.x = (w - (x1 - x0) * G.zoom) / 2 - x0 * G.zoom;
    G.pan.y = (h - (y1 - y0) * G.zoom) / 2 - y0 * G.zoom + 14;
    applyTransform();
  }

  function zoomAt(factor, clientX, clientY) {
    const r = pane.getBoundingClientRect();
    const sx = clientX - r.left;
    const sy = clientY - r.top;
    const z = Math.max(0.15, Math.min(2.5, G.zoom * factor));
    G.pan.x = sx - ((sx - G.pan.x) * z) / G.zoom;
    G.pan.y = sy - ((sy - G.pan.y) * z) / G.zoom;
    G.zoom = z;
    applyTransform();
  }

  // --------------------------------------------------------------------------------------------
  // Edits. Each one is an undo step and runs the graph again when it changes what runs.
  // --------------------------------------------------------------------------------------------

  // Layout changes (moving nodes) are saved with the graph but do not need a re-run.
  function afterLayoutEdit() {
    updateDirty();
    updateUndoButtons();
    reportWorking();
    requestRender();
  }

  // Would a wire from node a to node b close a loop?
  function makesCycle(a, b) {
    if (a === b) return true;
    const next = new Map();
    for (const w of S.doc.wires || []) {
      const [x] = splitEp(w.from);
      const [y] = splitEp(w.to);
      if (!next.has(x)) next.set(x, []);
      next.get(x).push(y);
    }
    const seen = new Set();
    const stack = [b];
    while (stack.length) {
      const id = stack.pop();
      if (id === a) return true;
      if (seen.has(id)) continue;
      seen.add(id);
      for (const y of next.get(id) || []) stack.push(y);
    }
    return false;
  }

  // Why from -> to cannot be a wire, or null.
  function wireProblem(from, to) {
    const [a] = splitEp(from);
    const [b] = splitEp(to);
    const st = portType(from, 'out');
    const dt = portType(to, 'in');
    if (a === b) return 'A node cannot feed itself.';
    if (exposedInputs().has(to)) return `${to} gets its value from the group's input ${exposedInputs().get(to)}. Right-click it to take that off first.`;
    if (isFileInput(to)) return `${to} is loaded from a file given with --text, so it cannot take a wire.`;
    if (!compatible(st, dt)) return `Cannot connect ${from} (${st}) to ${to} (${dt}).`;
    if (makesCycle(a, b)) return `Wiring ${from} to ${to} would make a loop; use a loop_start and loop_end pair to repeat steps.`;
    return null;
  }

  function connect(from, to, opts = {}) {
    const problem = wireProblem(from, to);
    if (problem) { toast(problem); return false; }
    if (!opts.noUndo) beginEdit(true);
    if (!S.doc.wires) S.doc.wires = [];
    // An input takes one wire, and a wire replaces a typed-in value.
    S.doc.wires = S.doc.wires.filter((w) => w.to !== to && !(opts.replacing && wireKey(w) === opts.replacing));
    S.doc.wires.push({ from, to });
    const [b, port] = splitEp(to);
    const dropped = dropLiteral(nodeIndex(b), port);
    G.selWires = new Set([wireKey({ from, to })]);
    afterEdit(true);
    if (dropped) toast(`${to} now comes from ${from}; its typed-in value was removed (Undo brings it back).`);
    return true;
  }

  function removeWires(keys) {
    if (!keys.size) return;
    beginEdit(true);
    S.doc.wires = (S.doc.wires || []).filter((w) => !keys.has(wireKey(w)));
    G.selWires.clear();
    afterEdit(true);
  }

  function uniqueId(base) {
    const clean = String(base).replace(/[^A-Za-z0-9_-]+/g, '_').replace(/^_+|_+$/g, '') || 'node';
    const ids = new Set(S.doc.nodes.map((n) => n.id));
    if (!ids.has(clean)) return clean;
    for (let k = 2; ; k++) if (!ids.has(`${clean}${k}`)) return `${clean}${k}`;
  }

  // saved: the saved group to copy into the graph first, for an `op` that is one.
  function addNode(op, at, connectTo, saved) {
    if (saved) {
      const name = editGroups((root) => ({ name: Groups.bring(root, saved.file) })).name;
      if (name !== saved.name) toast(`This graph has another group named ${saved.name}, so the saved one came in as ${name}.`);
      op = Groups.PREFIX + name;
    } else {
      if (!opMeta(op)) return;
      beginEdit(true);
      pinPositions();
    }
    const m = opMeta(op);
    const id = uniqueId(Groups.nameOf(op) === null ? op : Groups.nameOf(op));
    S.doc.nodes.push({ id, op, inputs: {}, pos: [Math.round(at[0]), Math.round(at[1])] });
    let wired = null;
    if (connectTo) {
      if (connectTo.side === 'out') {
        // Dragged from an output: feed the new node's first matching input.
        const p = m.inputs.find((q) => compatible(connectTo.type, q.value_type) && q.value_type === connectTo.type)
          || m.inputs.find((q) => compatible(connectTo.type, q.value_type));
        if (p) {
          S.doc.wires = (S.doc.wires || []).filter((w) => !(connectTo.replacing && wireKey(w) === connectTo.replacing));
          S.doc.wires.push({ from: connectTo.ep, to: `${id}.${p.name}` });
          wired = `${id}.${p.name}`;
        }
      } else {
        const p = m.outputs.find((q) => q.value_type === connectTo.type) || m.outputs.find((q) => compatible(q.value_type, connectTo.type));
        if (p) {
          const [b, port] = splitEp(connectTo.ep);
          S.doc.wires = (S.doc.wires || []).filter((w) => w.to !== connectTo.ep);
          S.doc.wires.push({ from: `${id}.${p.name}`, to: connectTo.ep });
          dropLiteral(nodeIndex(b), port);
          wired = `${id}.${p.name}`;
        }
      }
    }
    G.sel = new Set([id]);
    G.selWires.clear();
    afterEdit(true);
    return wired;
  }

  function deleteSelection() {
    if (!G.sel.size && !G.selWires.size) return;
    if (!G.sel.size) { removeWires(new Set(G.selWires)); return; }
    const fed = [...G.sel].filter(hasTextInput);
    if (fed.length) { toast(`${fed.join(', ')} gets a file given with --text, so it stays.`); return; }
    const gone = new Set(G.sel);
    if (S.group !== null) {
      // The group's own inputs and outputs that stood for these nodes go with them, everywhere it
      // is used.
      const group = S.group;
      const ports = () => [...(S.doc.inputs || []), ...(S.doc.outputs || [])].length;
      const had = ports();
      const wires = new Set(G.selWires);
      editGroups((root) => {
        const g = root.groups[group];
        const keep = (ep) => !gone.has(splitEp(ep)[0]);
        g.nodes = g.nodes.filter((n) => !gone.has(n.id));
        g.wires = (g.wires || []).filter((w) => keep(w.from) && keep(w.to) && !wires.has(wireKey(w)));
        Groups.prune(root, group, 'inputs', keep);
        Groups.prune(root, group, 'outputs', keep);
      });
      G.sel.clear();
      G.selWires.clear();
      afterEdit(true);
      if (ports() < had) toast(`Inputs or outputs of ${group} that belonged to the deleted nodes are gone too, with their wires (Undo brings them back).`);
      return;
    }
    beginEdit(true);
    pinPositions();
    // Node indexes shift; move float marks along, highest index first.
    const idxs = S.doc.nodes.map((n, i) => (gone.has(n.id) ? i : -1)).filter((i) => i >= 0).sort((a, b) => b - a);
    for (const i of idxs) {
      S.doc.nodes.splice(i, 1);
      shiftFloats(`${S.base}/nodes`, i, -1);
    }
    const touches = (ep) => gone.has(splitEp(ep)[0]);
    S.doc.wires = (S.doc.wires || []).filter((w) => !touches(w.from) && !touches(w.to) && !G.selWires.has(wireKey(w)));
    if (Array.isArray(S.doc.outputs)) S.doc.outputs = S.doc.outputs.filter((ep) => !touches(ep));
    S.ranges = new Map();
    S.rawJson.clear();
    const inOptimize = [...gone].filter((id) => optimizeMentions(id));
    G.sel.clear();
    G.selWires.clear();
    afterEdit(true);
    if (inOptimize.length) toast(`The optimize block still names ${inOptimize.join(', ')}; update it in the graph file.`);
  }

  function duplicateSelection() {
    if (!G.sel.size) return;
    beginEdit(true);
    pinPositions();
    const map = new Map();
    const fresh = [];
    for (const node of S.doc.nodes.filter((n) => G.sel.has(n.id))) {
      const id = uniqueId(node.id.replace(/\d+$/, '') || node.op);
      map.set(node.id, id);
      const srcIdx = nodeIndex(node.id);
      const copy = JSON.parse(JSON.stringify(node));
      copy.id = id;
      copy.pos = [posOf(node)[0] + 40, posOf(node)[1] + 40];
      S.doc.nodes.push(copy);
      const newIdx = S.doc.nodes.length - 1;
      const prefix = `${S.base}/nodes/${srcIdx}/`;
      for (const f of [...S.floats]) if (f.startsWith(prefix)) S.floats.add(`${S.base}/nodes/${newIdx}/${f.slice(prefix.length)}`);
      fresh.push(id);
    }
    // Wires between the copied nodes are copied too.
    for (const w of [...(S.doc.wires || [])]) {
      const [a, ap] = splitEp(w.from);
      const [b, bp] = splitEp(w.to);
      if (map.has(a) && map.has(b)) S.doc.wires.push({ from: `${map.get(a)}.${ap}`, to: `${map.get(b)}.${bp}` });
    }
    G.sel = new Set(fresh);
    G.selWires.clear();
    afterEdit(true);
  }

  function hasTextInput(id) {
    return !S.prefix && [...S.textInputs.keys()].some((ep) => ep.startsWith(`${id}.`));
  }

  function optimizeMentions(id) {
    let found = false;
    const walk = (v, key) => {
      if (found || v === null) return;
      if (typeof v === 'string') { if ((key === 'input' || key === 'output') && v.startsWith(`${id}.`)) found = true; return; }
      if (typeof v !== 'object') return;
      for (const [k, x] of Object.entries(v)) walk(x, Array.isArray(v) ? key : k);
    };
    walk(S.doc.optimize, '');
    return found;
  }

  function renameNode(oldId, raw) {
    const id = String(raw).trim();
    if (!id || id === oldId) return true;
    if (id.includes('.')) { toast('A node name cannot contain a dot.'); return false; }
    if (S.doc.nodes.some((n) => n.id === id)) { toast(`There is already a node named ${id}.`); return false; }
    if (hasTextInput(oldId)) { toast(`${oldId} gets a file given with --text by that name, so it keeps its name.`); return false; }
    beginEdit(true);
    const node = nodeById(oldId);
    node.id = id;
    const swap = (ep) => (ep.startsWith(`${oldId}.`) ? `${id}${ep.slice(oldId.length)}` : ep);
    for (const w of S.doc.wires || []) { w.from = swap(w.from); w.to = swap(w.to); }
    if (S.group !== null) {
      for (const i of S.doc.inputs || []) i.to = i.to.map(swap);
      for (const o of S.doc.outputs || []) o.from = swap(o.from);
    } else if (Array.isArray(S.doc.outputs)) S.doc.outputs = S.doc.outputs.map(swap);
    // The optimizer names inputs and outputs as node.port too.
    const walk = (v) => {
      if (!v || typeof v !== 'object') return;
      for (const [k, x] of Object.entries(v)) {
        if (typeof x === 'string' && (k === 'input' || k === 'output')) v[k] = swap(x);
        else walk(x);
      }
    };
    walk(S.doc.optimize);
    movePaths((path) => (path === oldId ? id : path.startsWith(`${oldId}/`) ? `${id}${path.slice(oldId.length)}` : path));
    if (G.sel.delete(oldId)) G.sel.add(id);
    G.selWires.clear();
    afterEdit(true);
    return true;
  }

  // Change the paths, from this level on, of what the 3D view shows and hides.
  function movePaths(f) {
    const move = (ep) => {
      if (!ep.startsWith(S.prefix)) return ep;
      const [path, port] = splitEp(ep.slice(S.prefix.length));
      return `${S.prefix}${f(path)}.${port}`;
    };
    S.preview = new Set([...S.preview].map(move));
    S.hiddenLayers = new Set([...S.hiddenLayers].map(move));
  }

  function toggleOutput(ep) {
    if (S.group !== null) { toggleGroupOutput(ep); return; }
    beginEdit(true);
    if (!Array.isArray(S.doc.outputs)) S.doc.outputs = [];
    const i = S.doc.outputs.indexOf(ep);
    if (i >= 0) S.doc.outputs.splice(i, 1);
    else S.doc.outputs.push(ep);
    afterEdit(true);
    toast(i >= 0 ? `${ep} is no longer a graph output.` : `${ep} is now a graph output.`);
  }

  function toggleShown(node) {
    const outs = geometryOutputs(node);
    const shown = outs.some((ep) => S.preview.has(ep));
    for (const ep of outs) shown ? S.preview.delete(ep) : S.preview.add(ep);
    renderGraph(true);
    scheduleEval(true);
  }

  // --------------------------------------------------------------------------------------------
  // Groups
  // --------------------------------------------------------------------------------------------

  // Inner inputs that the open group's own inputs feed: endpoint -> input name.
  function exposedInputs() {
    const map = new Map();
    if (S.group !== null) for (const i of S.doc.inputs || []) for (const ep of i.to || []) map.set(ep, i.name);
    return map;
  }

  // Show a level, by the ids of the group nodes that lead to it, and maybe one of its nodes.
  function openAt(scope, id) {
    S.scope = [...scope];
    resolveScope();
    renderGraph(true);
    if (id) requestAnimationFrame(() => reveal(id));
  }

  const openGroup = (id) => openAt([...S.scope, id], null);
  const leaveGroup = () => openAt(S.scope.slice(0, -1), S.scope[S.scope.length - 1]);

  const single = () => (G.sel.size === 1 ? nodeById([...G.sel][0]) : null);

  function groupSelection() {
    if (!G.sel.size) { toast('Select the nodes to group first (Shift-drag, or Ctrl+A for all).'); return; }
    const fed = [...G.sel].filter(hasTextInput);
    if (fed.length) { toast(`${fed.join(', ')} gets a file by that name, so it stays outside groups. Group the nodes after it.`); return; }
    const ids = [...G.sel];
    const key = S.group;
    const name = Groups.freeName(S.root, 'group');
    const made = editGroups((root) => Groups.make(root, S.catalog, key, ids, name));
    if (!made) return;
    const inside = new Set(ids);
    movePaths((path) => (inside.has(path.split('/')[0]) ? `${made.id}/${path}` : path));
    G.sel = new Set([made.id]);
    G.selWires.clear();
    afterEdit(true);
    requestAnimationFrame(() => startRename(made.id, (raw) => nameNewGroup(made.id, name, raw)));
  }

  // The name typed right after making a group names the group and its node, in the same undo step.
  function nameNewGroup(id, old, raw) {
    const name = Groups.cleanName(raw);
    if (!name || name === old) return false;
    const key = S.group;
    const next = uniqueId(name);
    const done = editGroups((root) => {
      const r = Groups.rename(root, old, name);
      if (r.error) return r;
      const l = key === null ? root : root.groups[key];
      const swap = (ep) => (splitEp(ep)[0] === id ? `${next}.${splitEp(ep)[1]}` : ep);
      l.nodes.find((n) => n.id === id).id = next;
      for (const w of l.wires || []) { w.from = swap(w.from); w.to = swap(w.to); }
      if (key !== null) {
        for (const i of l.inputs || []) i.to = i.to.map(swap);
        for (const o of l.outputs || []) o.from = swap(o.from);
      } else {
        if (Array.isArray(l.outputs)) l.outputs = l.outputs.map(swap);
        Groups.eachRef(root, swap);
      }
    }, { sameStep: true });
    if (!done) return false;
    movePaths((path) => (path.split('/')[0] === id ? `${next}${path.slice(id.length)}` : path));
    G.sel = new Set([next]);
    afterEdit(true);
    return true;
  }

  function ungroupNode(id) {
    if (hasTextInput(id)) { toast(`${id} gets a file by that name, so it stays a group.`); return; }
    const key = S.group;
    const inner = new Map();
    const done = editGroups((root) => {
      const l = key === null ? root : root.groups[key];
      const before = root.groups[Groups.nameOf(l.nodes.find((n) => n.id === id).op)].nodes.map((n) => n.id);
      const r = Groups.ungroup(root, key, id);
      if (r.ids) r.ids.forEach((to, k) => inner.set(before[k], to));
      return r;
    });
    if (!done) return;
    const move = (ep) => {
      if (!ep.startsWith(S.prefix)) return ep;
      const local = ep.slice(S.prefix.length);
      if (done.moved.has(local)) return S.prefix + done.moved.get(local);
      if (!local.startsWith(`${id}/`)) return ep;
      const [first, ...rest] = local.slice(id.length + 1).split(/(?=[/.])/);
      return S.prefix + (inner.get(first) || first) + rest.join('');
    };
    S.preview = new Set([...S.preview].map(move));
    S.hiddenLayers = new Set([...S.hiddenLayers].map(move));
    G.sel = new Set(done.ids);
    G.selWires.clear();
    afterEdit(true);
  }

  function separateNode(id) {
    const key = S.group;
    const done = editGroups((root) => ({ name: Groups.separate(root, key, id) }));
    afterEdit(true);
    toast(`${id} now has a group of its own, ${done.name}.`);
  }

  function updateFromSaved(name) {
    const saved = S.saved.find((s) => s.name === name);
    if (!saved || !editGroups((root) => { Groups.update(root, saved.file); })) return;
    afterEdit(true);
    toast(`${name} is now the saved version, everywhere this graph uses it.`);
  }

  function removeUnusedGroups() {
    const names = Groups.unused(S.root);
    editGroups((root) => { Groups.dropGroups(root, names); });
    afterEdit(true);
    toast(`Removed ${names.join(', ')} from this graph.`);
  }

  // Let the open group pass an inner output on, or stop it.
  function toggleGroupOutput(ep) {
    const group = S.group;
    const found = (S.doc.outputs || []).filter((o) => o.from === ep).map((o) => o.name);
    if (found.length) removeGroupPorts('outputs', found);
    else {
      const name = freePort('outputs', ep);
      editGroups((root) => { (root.groups[group].outputs = root.groups[group].outputs || []).push({ name, from: ep }); });
      afterEdit(true);
      toast(`${group} now has an output ${name}.`);
    }
  }

  function freePort(side, ep) {
    const [id, port] = splitEp(ep);
    const taken = new Set((S.doc[side] || []).map((p) => p.name));
    if (!taken.has(port)) return port;
    let name = `${id}_${port}`;
    for (let k = 2; taken.has(name); k++) name = `${id}_${port}${k}`;
    return name;
  }

  // Let an input of the open group feed an inner input: a new one, or `name`.
  function exposeInput(ep, name) {
    const group = S.group;
    const to = name || freePort('inputs', ep);
    editGroups((root) => {
      const g = root.groups[group];
      const found = (g.inputs = g.inputs || []).find((i) => i.name === to);
      if (found) found.to.push(ep);
      else g.inputs.push({ name: to, to: [ep] });
    });
    afterEdit(true);
    toast(name ? `${ep} now comes from the group's input ${to}.` : `${group} now has an input ${to}; the value here is its default.`);
  }

  function unexposeInput(ep) {
    const group = S.group;
    editGroups((root) => { Groups.prune(root, group, 'inputs', (t) => t !== ep); });
    afterEdit(true);
  }

  function removeGroupPorts(side, names) {
    const group = S.group;
    editGroups((root) => { Groups.removePorts(root, group, side, names); });
    afterEdit(true);
  }

  function inputPortItems(ep) {
    if (S.group === null) return [];
    const outer = exposedInputs().get(ep);
    if (outer !== undefined) return [[`Stop feeding it from the group's input ${outer}`, () => unexposeInput(ep)]];
    if (incomingWires().has(ep)) return [];
    const type = portType(ep, 'in');
    const fit = opMeta(Groups.PREFIX + S.group).inputs.filter((i) => compatible(i.value_type, type) || compatible(type, i.value_type));
    return [
      ['Make it an input of the group', () => exposeInput(ep)],
      ...fit.slice(0, 8).map((i) => [`Feed it from the group's input ${i.name}`, () => exposeInput(ep, i.name)]),
    ];
  }

  function groupMenuItems(node) {
    const name = Groups.nameOf(node.op);
    const saved = S.saved.find((s) => s.name === name);
    return [
      ['Open the group', () => openGroup(node.id), 'Enter'],
      ['Ungroup', () => ungroupNode(node.id), 'Ctrl+Shift+G'],
      Groups.uses(S.root, name) > 1 ? ['Make this one a separate group', () => separateNode(node.id)] : null,
      ['Save the group for other graphs', () => saveGroup(name)],
      saved && !Groups.hasSame(S.root, saved.file) ? [`Change ${name} to the saved version`, () => updateFromSaved(name)] : null,
    ];
  }

  // Where the editor is: the graph, then each group opened.
  function renderCrumbs() {
    crumbs.hidden = S.group === null;
    if (S.group === null) return;
    const step = (text, depth) => el('button', { type: 'button', text, onclick: () => openAt(S.scope.slice(0, depth), S.scope[depth]) });
    crumbs.replaceChildren(step(S.root.name || 'Graph', 0));
    S.scope.forEach((id, k) => {
      const last = k === S.scope.length - 1;
      crumbs.append(el('span', { class: 'sep', text: '›' }), last ? el('span', { class: 'here', text: id }) : step(id, k + 1));
    });
  }

  // The open group's name, description and ports, to edit.
  function renderCard() {
    card.hidden = S.group === null;
    // Not while it is typed in, nor between the press and the click on one of its buttons.
    if (S.group === null || G.cardDown || (card.contains(document.activeElement) && document.activeElement.matches('input, textarea'))) return;
    const group = S.group;
    const n = Groups.uses(S.root, group);
    const m = opMeta(Groups.PREFIX + group);
    // A box that hands over its text when it is done with; Escape puts the old text back.
    const field = (tag, value, title, done) => {
      const box = el(tag, { ...(tag === 'input' ? { type: 'text' } : { rows: 2 }), spellcheck: 'false', title });
      box.value = value;
      box.addEventListener('change', () => { if (box.value.trim() === value || done(box.value.trim()) === false) box.value = value; });
      box.addEventListener('keydown', (e) => {
        e.stopPropagation();
        if (e.key === 'Escape') box.value = value;
        if (e.key === 'Escape' || (e.key === 'Enter' && tag === 'input')) { e.preventDefault(); box.blur(); requestRender(); }
      });
      box.addEventListener('blur', () => requestRender());
      return box;
    };
    const change = (f) => {
      if (!editGroups(f)) return false;
      afterEdit(true);
      return true;
    };
    const ports = (side) => (S.doc[side] || []).map((p, k) => {
      const spec = m && m[side][k];
      const where = side === 'inputs' ? `Feeds ${(p.to || []).join(', ')}` : `Comes from ${p.from}`;
      return el('div', { class: 'port' },
        el('span', { class: `dot t-${spec ? spec.value_type : 'any'}` }),
        field('input', p.name, `${where}\n${spec ? `${spec.value_type}. ${spec.description}` : ''}`, (to) => change((root) => Groups.renamePort(root, group, side, p.name, to))),
        el('button', {
          type: 'button', title: 'Move up', text: '↑', disabled: k === 0,
          onclick: () => change((root) => { const list = root.groups[group][side]; [list[k - 1], list[k]] = [list[k], list[k - 1]]; }),
        }),
        el('button', { type: 'button', title: `Take this ${side === 'inputs' ? 'input' : 'output'} off the group, with its wires where the group is used`, text: '×', onclick: () => removeGroupPorts(side, [p.name]) }));
    });
    const list = (title, side, hint) => [
      el('h3', { text: title }),
      ...((S.doc[side] || []).length ? ports(side) : [el('p', { class: 'empty', text: hint })]),
    ];
    card.replaceChildren(
      field('input', group, 'The group\'s name', (raw) => change((root) => Groups.rename(root, group, Groups.cleanName(raw)))),
      el('p', { class: 'uses', text: n === 1 ? 'Used by 1 node.' : `Used by ${n} nodes. An edit here changes all of them.` }),
      field('textarea', S.doc.description || '', 'What the group does, shown with its node', (text) => change((root) => {
        const g = root.groups[group];
        if (text) root.groups[group] = { description: text, ...g, ...{ description: text } };
        else delete g.description;
      })),
      ...list('Inputs', 'inputs', 'None yet. Right-click an input on a node to make it one.'),
      ...list('Outputs', 'outputs', 'None yet. Right-click an output on a node to make it one.'),
      el('button', { type: 'button', class: 'save', text: 'Save for other graphs', title: 'Keep this group in your saved groups, to add to any graph', onclick: () => saveGroup(group) }));
    card.children[2].placeholder = 'What does this group do?';
  }

  // --------------------------------------------------------------------------------------------
  // Pointer handling
  // --------------------------------------------------------------------------------------------

  function hitWire(target) {
    const g = target.closest && target.closest('.gwire');
    return g ? g.getAttribute('data-wire') : null;
  }

  // Type a new name in the node's header; `rename` takes it and says whether it was used.
  function startRename(id, rename = (raw) => renameNode(id, raw)) {
    const box = nodesHost.querySelector(`.gnode[data-id="${CSS.escape(id)}"] .gnode-id`);
    if (!box) return;
    G.renameOf = id;
    const input = el('input', { type: 'text', class: 'gnode-rename', spellcheck: 'false', value: id });
    box.replaceChildren(input);
    input.focus();
    input.select();
    let done = false;
    const finish = (commit) => {
      if (done) return;
      done = true;
      G.renameOf = null;
      if (!commit || !rename(input.value)) requestRender();
    };
    input.addEventListener('keydown', (e) => {
      e.stopPropagation();
      if (e.key === 'Enter') finish(true);
      if (e.key === 'Escape') finish(false);
    });
    input.addEventListener('blur', () => finish(true));
    input.addEventListener('pointerdown', (e) => e.stopPropagation());
  }

  pane.addEventListener('pointerdown', (e) => {
    if (G.palette && !palette.contains(e.target)) closePalette();
    if (palette.contains(e.target) || e.target.closest('.graph-tools, .graph-crumbs, .graph-card')) return;
    if (e.target.classList.contains('gnode-rename')) return;
    // An input's own control (slider, box, checkbox, text) takes the pointer; the node it sits on
    // is selected but not dragged.
    if (isFieldControl(e.target)) {
      const box = e.target.closest('.gnode');
      if (box && !(e.shiftKey || e.ctrlKey || e.metaKey) && !(G.sel.size === 1 && G.sel.has(box.dataset.id))) {
        G.sel = new Set([box.dataset.id]);
        G.selWires.clear();
        refreshSelection();
      }
      G.lastDown = null;
      return;
    }
    pane.focus({ preventScroll: true });
    const [wx, wy] = toWorld(e.clientX, e.clientY);

    // Double-clicks are told from two presses here: the pointer is captured during a press, so
    // the browser's own dblclick lands on the pane and not on the node.
    const boxDown = e.target.closest('.gnode');
    const spot = { id: boxDown ? boxDown.dataset.id : null, head: !!e.target.closest('.gnode-head'), t: performance.now(), x: e.clientX, y: e.clientY };
    const prev = G.lastDown;
    G.lastDown = spot;
    const isDouble = e.button === 0 && prev && prev.id === spot.id && spot.t - prev.t < 450 && Math.hypot(spot.x - prev.x, spot.y - prev.y) < 6
      && !e.target.classList.contains('dot') && !hitWire(e.target) && !e.target.closest('[data-action]');
    if (isDouble) {
      G.lastDown = null;
      e.preventDefault();
      if (spot.id && spot.head) startRename(spot.id);
      else if (spot.id && isGroup(nodeById(spot.id))) openGroup(spot.id);
      else if (!spot.id) openPalette([wx, wy], e, null);
      return;
    }

    // Middle button, or Space held: pan.
    if (e.button === 1 || (e.button === 0 && G.spaceDown)) {
      G.drag = { kind: 'pan', sx: e.clientX, sy: e.clientY, px: G.pan.x, py: G.pan.y };
    } else if (e.button !== 0) {
      return;
    } else if (e.target.classList.contains('dot')) {
      const box = e.target.closest('.gnode');
      const node = nodeById(box.dataset.id);
      const port = e.target.dataset.port;
      const side = e.target.dataset.side;
      const ep = `${node.id}.${port}`;
      if (side === 'out') {
        G.drag = { kind: 'wire', fromSide: 'out', ep, type: portType(ep, 'out'), anchor: outAnchor(node, port), at: [wx, wy] };
      } else {
        const existing = (S.doc.wires || []).find((w) => w.to === ep && nodeById(splitEp(w.from)[0]));
        if (existing) {
          // Pick up the wire from its input end to move it to another input, or drop it.
          const [a, ap] = splitEp(existing.from);
          G.drag = { kind: 'wire', fromSide: 'out', ep: existing.from, type: portType(existing.from, 'out'), anchor: outAnchor(nodeById(a), ap), at: [wx, wy], replacing: wireKey(existing) };
        } else {
          G.drag = { kind: 'wire', fromSide: 'in', ep, type: portType(ep, 'in'), anchor: inAnchor(node, port), at: [wx, wy] };
        }
      }
      markTargets(true);
    } else if (e.target.closest('[data-action="eye"]')) {
      toggleShown(nodeById(e.target.closest('.gnode').dataset.id));
      return;
    } else if (e.target.closest('[data-action="open"]')) {
      e.preventDefault();
      openGroup(e.target.closest('.gnode').dataset.id);
      return;
    } else if (e.target.closest('.gnode')) {
      const id = e.target.closest('.gnode').dataset.id;
      if (e.shiftKey || e.ctrlKey || e.metaKey) {
        G.sel.has(id) ? G.sel.delete(id) : G.sel.add(id);
      } else if (!G.sel.has(id)) {
        G.sel = new Set([id]);
      }
      G.selWires.clear();
      G.drag = { kind: 'move', sx: wx, sy: wy, moved: false, clickId: id, shift: e.shiftKey || e.ctrlKey || e.metaKey };
      refreshSelection();
    } else if (hitWire(e.target)) {
      const key = hitWire(e.target);
      if (e.shiftKey) G.selWires.has(key) ? G.selWires.delete(key) : G.selWires.add(key);
      else { G.selWires = new Set([key]); G.sel.clear(); }
      refreshSelection();
      return;
    } else if (e.shiftKey) {
      G.drag = { kind: 'box', sx: wx, sy: wy, base: new Set(G.sel) };
    } else {
      G.drag = { kind: 'pan', sx: e.clientX, sy: e.clientY, px: G.pan.x, py: G.pan.y, click: true };
    }
    pane.setPointerCapture(e.pointerId);
    e.preventDefault();
  });

  pane.addEventListener('pointermove', (e) => {
    const d = G.drag;
    if (!d) return;
    const [wx, wy] = toWorld(e.clientX, e.clientY);
    if (d.kind === 'pan') {
      if (Math.abs(e.clientX - d.sx) + Math.abs(e.clientY - d.sy) > 3) d.click = false;
      G.pan.x = d.px + e.clientX - d.sx;
      G.pan.y = d.py + e.clientY - d.sy;
      applyTransform();
    } else if (d.kind === 'move') {
      const dx = wx - d.sx;
      const dy = wy - d.sy;
      if (!d.moved) {
        if (Math.hypot(dx, dy) * G.zoom < 3) return;
        d.moved = true;
        beginEdit(true);
        pinPositions();
        d.start = new Map([...G.sel].map((id) => [id, [...nodeById(id).pos]]));
      }
      for (const [id, [x, y]] of d.start) nodeById(id).pos = [Math.round(x + dx), Math.round(y + dy)];
      updatePositions();
    } else if (d.kind === 'wire') {
      d.at = [wx, wy];
      renderWires();
    } else if (d.kind === 'box') {
      const x0 = Math.min(d.sx, wx), y0 = Math.min(d.sy, wy), x1 = Math.max(d.sx, wx), y1 = Math.max(d.sy, wy);
      marquee.hidden = false;
      marquee.style.left = `${x0 * G.zoom + G.pan.x}px`;
      marquee.style.top = `${y0 * G.zoom + G.pan.y}px`;
      marquee.style.width = `${(x1 - x0) * G.zoom}px`;
      marquee.style.height = `${(y1 - y0) * G.zoom}px`;
      G.sel = new Set(d.base);
      for (const n of S.doc.nodes) {
        const [x, y] = posOf(n);
        if (x < x1 && x + NODE_W > x0 && y < y1 && y + nodeHeight(n) > y0) G.sel.add(n.id);
      }
      for (const box of nodesHost.children) box.classList.toggle('sel', G.sel.has(box.dataset.id));
    }
  });

  function endDrag(e) {
    const d = G.drag;
    if (!d) return;
    G.drag = null;
    if (d.kind === 'move') {
      if (d.moved) afterLayoutEdit();
      else if (!d.shift) {
        G.sel = new Set([d.clickId]);
        refreshSelection();
      }
    } else if (d.kind === 'pan' && d.click) {
      if (G.sel.size || G.selWires.size) { G.sel.clear(); G.selWires.clear(); refreshSelection(); }
    } else if (d.kind === 'box') {
      marquee.hidden = true;
      requestRender();
    } else if (d.kind === 'wire') {
      markTargets(false);
      finishWire(d, e);
    }
  }

  function finishWire(d, e) {
    const under = e && document.elementFromPoint(e.clientX, e.clientY);
    const dot = under && under.closest && (under.closest('.gport') || under.closest('.dot'));
    const box = under && under.closest && under.closest('.gnode');
    let target = null;
    if (dot && box) {
      const side = dot.classList.contains('out') || dot.dataset.side === 'out' ? 'out' : 'in';
      target = { side, ep: `${box.dataset.id}.${dot.dataset.port}` };
    } else if (box) {
      // Dropped on a node but not on a port: the first free matching port on the other side.
      const node = nodeById(box.dataset.id);
      const m = node && meta(node);
      if (m && d.fromSide === 'out') {
        const wired = new Set((S.doc.wires || []).map((w) => w.to));
        const p = m.inputs.find((q) => !wired.has(`${node.id}.${q.name}`) && q.value_type === d.type)
          || m.inputs.find((q) => !wired.has(`${node.id}.${q.name}`) && compatible(d.type, q.value_type));
        if (p) target = { side: 'in', ep: `${node.id}.${p.name}` };
      } else if (m) {
        const p = m.outputs.find((q) => q.value_type === d.type) || m.outputs.find((q) => compatible(q.value_type, d.type));
        if (p) target = { side: 'out', ep: `${node.id}.${p.name}` };
      }
      if (!target) { toast(`${box.dataset.id} has no free port that fits ${d.ep} (${d.type}).`); renderWires(); return; }
    }
    if (target && target.side !== d.fromSide) {
      const from = d.fromSide === 'out' ? d.ep : target.ep;
      const to = d.fromSide === 'out' ? target.ep : d.ep;
      if (d.replacing && d.replacing === `${from}>${to}`) { renderWires(); return; }
      if (!connect(from, to, { replacing: d.replacing })) renderWires();
      return;
    }
    if (target) { renderWires(); return; }
    // Dropped on the empty canvas.
    if (d.replacing) {
      removeWires(new Set([d.replacing]));
      return;
    }
    openPalette(e ? toWorld(e.clientX, e.clientY) : d.at, e, { side: d.fromSide, ep: d.ep, type: d.type });
    renderWires();
  }

  pane.addEventListener('pointerup', endDrag);
  pane.addEventListener('pointercancel', () => {
    const d = G.drag;
    G.drag = null;
    marquee.hidden = true;
    markTargets(false);
    if (d && d.kind === 'move' && d.moved) afterLayoutEdit();
    requestRender();
  });

  // While dragging a wire, light up the ports it can go to and dim the rest.
  function markTargets(on) {
    pane.classList.toggle('wiring', on);
    if (!on) {
      for (const p of nodesHost.querySelectorAll('.gport.fits')) p.classList.remove('fits');
      return;
    }
    const d = G.drag;
    const wantSide = d.fromSide === 'out' ? 'in' : 'out';
    for (const box of nodesHost.children) {
      for (const p of box.querySelectorAll(`.gport.${wantSide}`)) {
        const ep = `${box.dataset.id}.${p.dataset.port}`;
        const from = d.fromSide === 'out' ? d.ep : ep;
        const to = d.fromSide === 'out' ? ep : d.ep;
        if (!wireProblem(from, to)) p.classList.add('fits');
      }
    }
  }

  pane.addEventListener('wheel', (e) => {
    if (palette.contains(e.target) || card.contains(e.target)) return;
    // A text box that can scroll scrolls.
    if (e.target.tagName === 'TEXTAREA' && e.target.scrollHeight > e.target.clientHeight) return;
    e.preventDefault();
    if (e.ctrlKey || !e.deltaX) zoomAt(Math.exp(-e.deltaY * (e.deltaMode === 1 ? 0.05 : 0.0015)), e.clientX, e.clientY);
    else { G.pan.x -= e.deltaX; G.pan.y -= e.deltaY; applyTransform(); }
  }, { passive: false });

  pane.addEventListener('contextmenu', (e) => {
    const t = e.target;
    // Text boxes keep the browser's own menu (copy, paste).
    if (t.tagName === 'TEXTAREA' || (t.tagName === 'INPUT' && TYPING_TYPES.has(t.type))) return;
    e.preventDefault();
    if (card.contains(t)) return;
    closePalette();
    const box = t.closest('.gnode');
    const at = toWorld(e.clientX, e.clientY);
    if (box) {
      const id = box.dataset.id;
      const node = nodeById(id);
      const inPort = t.closest('.gport.in');
      if (inPort) {
        const items = [...inputPortItems(`${id}.${inPort.dataset.port}`), ...portMenuItems(id, inPort.dataset.port)];
        if (items.length) { openMenu(e, items); return; }
      }
      const port = t.closest('.gport.out');
      if (port) {
        const ep = `${id}.${port.dataset.port}`;
        const isOut = levelOutputs().includes(ep);
        const [take, make] = S.group === null
          ? [`Remove ${ep} from the graph outputs`, `Make ${ep} a graph output`]
          : [`Take ${ep} off the group's outputs`, `Make ${ep} an output of the group`];
        openMenu(e, [[isOut ? take : make, () => toggleOutput(ep)]]);
        return;
      }
      if (!G.sel.has(id)) { G.sel = new Set([id]); G.selWires.clear(); requestRender(); }
      const many = G.sel.size > 1;
      const items = [
        ...(many || !isGroup(node) ? [] : groupMenuItems(node)),
        [many ? `Group ${G.sel.size} nodes` : 'Group this node', groupSelection, 'Ctrl+G'],
        ['Rename', () => startRename(id), 'F2'],
        geometryOutputs(node).length ? ['Show or hide in the 3D view', () => toggleShown(node)] : null,
        [many ? `Duplicate ${G.sel.size} nodes` : 'Duplicate', duplicateSelection, 'Ctrl+D'],
        [many ? `Delete ${G.sel.size} nodes` : 'Delete', deleteSelection, 'Del'],
      ];
      openMenu(e, items.filter(Boolean));
      return;
    }
    const wire = hitWire(e.target);
    if (wire) {
      openMenu(e, [['Delete wire', () => removeWires(new Set([wire])), 'Del']]);
      return;
    }
    openMenu(e, [
      ['Add a node here', () => openPalette(at, e, null), 'A'],
      ['Fit the graph in view', fit, 'F'],
      ['Arrange all nodes', arrange],
      ...(S.group === null ? [] : [['Leave the group', leaveGroup, 'Esc']]),
      ...(Groups.unused(S.root).length ? [[`Remove unused groups (${Groups.unused(S.root).join(', ')})`, removeUnusedGroups]] : []),
    ]);
  });

  function arrange() {
    beginEdit(true);
    for (const n of S.doc.nodes) delete n.pos;
    G.autoPos = autoLayout();
    pinPositions();
    afterLayoutEdit();
    requestAnimationFrame(fit);
  }

  // --------------------------------------------------------------------------------------------
  // Context menu
  // --------------------------------------------------------------------------------------------

  function placeFloating(elm, e) {
    const r = pane.getBoundingClientRect();
    elm.style.left = '0px';
    elm.style.top = '0px';
    elm.hidden = false;
    const w = elm.offsetWidth;
    const h = elm.offsetHeight;
    elm.style.left = `${Math.max(4, Math.min(e.clientX - r.left, r.width - w - 4))}px`;
    elm.style.top = `${Math.max(4, Math.min(e.clientY - r.top, r.height - h - 4))}px`;
  }

  const openMenu = (e, items) => showMenu(e, items);
  const closeMenu = hideMenu;

  // --------------------------------------------------------------------------------------------
  // Add-node palette
  // --------------------------------------------------------------------------------------------

  function openPalette(at, e, connectTo) {
    closeMenu();
    G.palette = { at, connect: connectTo, items: [], active: 0 };
    paletteInput.value = '';
    $('graph-palette-hint').textContent = connectTo
      ? `Nodes that can take ${connectTo.side === 'out' ? 'in' : 'out'} ${connectTo.ep} (${connectTo.type})`
      : 'Type to find a node; Enter adds it.';
    fillPalette();
    const r = pane.getBoundingClientRect();
    const ev = e && e.clientX !== undefined ? e : { clientX: r.left + at[0] * G.zoom + G.pan.x, clientY: r.top + at[1] * G.zoom + G.pan.y };
    placeFloating(palette, ev);
    paletteInput.focus();
    // Groups may have been saved from another window or the command line since.
    const showing = G.palette;
    loadSavedGroups().then(() => { if (G.palette === showing && !paletteInput.value && !G.palette.active) fillPalette(); });
  }

  function closePalette() {
    if (!G.palette) return;
    G.palette = null;
    palette.hidden = true;
  }

  function fillPalette() {
    const P = G.palette;
    const q = paletteInput.value.trim().toLowerCase();
    const words = q.split(/\s+/).filter(Boolean);
    const fits = (m) => {
      if (!P.connect) return true;
      return P.connect.side === 'out'
        ? m.inputs.some((p) => compatible(P.connect.type, p.value_type))
        : m.outputs.some((p) => compatible(p.value_type, P.connect.type));
    };
    const score = (m) => {
      const hay = `${m.op} ${m.category} ${m.description}`.toLowerCase();
      if (!words.every((w) => hay.includes(w))) return -1;
      let s = 0;
      const op = Groups.nameOf(m.op) === null ? m.op : Groups.nameOf(m.op).toLowerCase();
      if (q && op === q) s += 100;
      if (q && op.startsWith(q)) s += 50;
      if (words.every((w) => m.op.includes(w))) s += 20;
      if (P.connect) {
        const exact = P.connect.side === 'out'
          ? m.inputs.some((p) => p.value_type === P.connect.type)
          : m.outputs.some((p) => p.value_type === P.connect.type);
        if (exact) s += 5;
      }
      return s;
    };
    // Operators, this graph's groups, and saved ones it does not have. A group cannot go inside
    // itself.
    const root = Groups.lift(S.root, S.floats);
    const inItself = (groups, name) => S.group !== null && Groups.closure(groups, name).has(S.group);
    const own = Object.keys(S.root.groups || {}).filter((name) => !inItself(S.root.groups, name)).map((name) => opMeta(Groups.PREFIX + name));
    const saved = S.saved.filter((g) => !Groups.hasSame(root, g.file) && !inItself(g.file.groups, g.name)).map((g) => ({ ...g.meta, category: 'saved groups', saved: g }));
    const items = [...own.filter(Boolean), ...saved, ...S.catalog.values()]
      .filter(fits)
      .map((m) => ({ m, s: score(m) }))
      .filter((x) => x.s >= 0)
      .sort((a, b) => b.s - a.s || (Groups.nameOf(a.m.op) === null) - (Groups.nameOf(b.m.op) === null) || a.m.category.localeCompare(b.m.category) || a.m.op.localeCompare(b.m.op));
    P.items = items.map((x) => x.m);
    P.active = 0;
    paletteList.replaceChildren();
    let lastCat = null;
    P.items.forEach((m, k) => {
      if (!q && m.category !== lastCat) {
        paletteList.append(el('div', { class: 'pal-cat', text: m.category === 'group' ? 'groups in this graph' : m.category }));
        lastCat = m.category;
      }
      paletteList.append(el('div', {
        class: `pal-item ${categoryClass(m.saved ? 'group' : m.category)}${k === 0 ? ' active' : ''}`,
        'data-k': k,
        title: m.description,
        onpointerdown: (ev) => { ev.preventDefault(); choose(k); },
      }, el('span', { class: 'pal-op', text: Groups.nameOf(m.op) === null ? m.op : Groups.nameOf(m.op) }), el('span', { class: 'pal-desc', text: m.description })));
    });
    if (!P.items.length) paletteList.append(el('p', { class: 'empty', text: 'No node matches.' }));
  }

  function setActive(k) {
    const P = G.palette;
    if (!P || !P.items.length) return;
    P.active = (k + P.items.length) % P.items.length;
    for (const it of paletteList.querySelectorAll('.pal-item')) it.classList.toggle('active', Number(it.dataset.k) === P.active);
    const act = paletteList.querySelector('.pal-item.active');
    if (act) act.scrollIntoView({ block: 'nearest' });
  }

  function choose(k) {
    const P = G.palette;
    if (!P || !P.items[k]) return;
    const { at, connect: c } = P;
    const { op, saved } = P.items[k];
    closePalette();
    // Put the node so the wire meets it: to the right of an output, to the left of an input.
    const pos = c ? (c.side === 'out' ? [at[0] + 10, at[1] - HEAD_H] : [at[0] - NODE_W - 10, at[1] - HEAD_H]) : [at[0] - 20, at[1] - 14];
    addNode(op, pos, c && { ...c, replacing: null }, saved);
    pane.focus({ preventScroll: true });
  }

  paletteInput.addEventListener('input', fillPalette);
  paletteInput.addEventListener('keydown', (e) => {
    e.stopPropagation();
    if (e.key === 'ArrowDown') { e.preventDefault(); setActive(G.palette.active + 1); }
    else if (e.key === 'ArrowUp') { e.preventDefault(); setActive(G.palette.active - 1); }
    else if (e.key === 'Enter') { e.preventDefault(); choose(G.palette.active); }
    else if (e.key === 'Escape') { e.preventDefault(); closePalette(); pane.focus({ preventScroll: true }); }
  });

  // --------------------------------------------------------------------------------------------
  // Keys (called from app.js's key handler while the pointer is over the graph)
  // --------------------------------------------------------------------------------------------

  function onKey(e) {
    // Keys belong to the graph when it has focus, or when the pointer is over it and no other
    // control (a slider or a box on a node, the terminal) has focus.
    const ae = document.activeElement;
    const mine = ae === pane || (pane.contains(ae) && ae.tagName === 'BUTTON') || ((!ae || ae === document.body) && G.hover);
    if (!visible() || !mine) return false;
    if (isTyping(e) || G.renameOf) return false;
    const mod = e.ctrlKey || e.metaKey;
    const k = e.key.toLowerCase();
    if (mod && k === 'd') { e.preventDefault(); duplicateSelection(); return true; }
    if (mod && k === 'g') {
      e.preventDefault();
      if (!e.shiftKey) groupSelection();
      else if (isGroup(single())) ungroupNode(single().id);
      else toast('Select one group node to ungroup it.');
      return true;
    }
    if (mod && k === 'a') { e.preventDefault(); G.sel = new Set(S.doc.nodes.map((n) => n.id)); requestRender(); return true; }
    if (mod || e.altKey) return false;
    if (e.key === 'Delete' || e.key === 'Backspace') { e.preventDefault(); deleteSelection(); return true; }
    if (e.key === 'Escape') {
      // First the selection, then the group.
      if (!G.sel.size && !G.selWires.size && !G.palette && S.group !== null) { leaveGroup(); return true; }
      closePalette(); closeMenu(); G.sel.clear(); G.selWires.clear(); requestRender(); return true;
    }
    if (e.key === 'Enter' && isGroup(single())) { e.preventDefault(); openGroup(single().id); return true; }
    if (k === 'f') { fit(); return true; }
    if (k === 'a') {
      e.preventDefault();
      const r = pane.getBoundingClientRect();
      const cx = G.lastPointer ? G.lastPointer[0] : r.left + r.width / 2;
      const cy = G.lastPointer ? G.lastPointer[1] : r.top + r.height / 2;
      openPalette(toWorld(cx, cy), { clientX: cx, clientY: cy }, null);
      return true;
    }
    if (e.key === 'F2' && G.sel.size === 1) { e.preventDefault(); startRename([...G.sel][0]); return true; }
    if (e.key === ' ') { e.preventDefault(); G.spaceDown = true; return true; }
    return false;
  }

  document.addEventListener('keyup', (e) => { if (e.key === ' ') G.spaceDown = false; });
  pane.addEventListener('pointerenter', () => { G.hover = true; });
  pane.addEventListener('pointerleave', () => { G.hover = false; });
  pane.addEventListener('pointermove', (e) => { G.lastPointer = [e.clientX, e.clientY]; });
  new ResizeObserver(() => { if (!G.fitted) requestRender(); }).observe(pane);

  card.addEventListener('pointerdown', () => { G.cardDown = true; });
  document.addEventListener('pointerup', () => {
    if (!G.cardDown) return;
    setTimeout(() => { G.cardDown = false; requestRender(false); }, 0);
  });

  $('graph-add').addEventListener('click', (e) => {
    const r = pane.getBoundingClientRect();
    openPalette(toWorld(r.left + r.width / 2, r.top + r.height / 2), { clientX: r.left + r.width / 2 - 160, clientY: r.top + 60 }, null);
    e.stopPropagation();
  });
  $('graph-fit').addEventListener('click', fit);
  $('graph-arrange').addEventListener('click', arrange);

  // Select a node and bring it to the middle of the canvas, lit up for a moment.
  function reveal(id) {
    const node = nodeById(id);
    if (!node || !visible()) return;
    G.sel = new Set([id]);
    G.selWires.clear();
    const [x, y] = posOf(node);
    const h = Math.min(nodeHeight(node), pane.clientHeight / G.zoom - 60);
    G.pan.x = pane.clientWidth / 2 - (x + NODE_W / 2) * G.zoom;
    G.pan.y = pane.clientHeight / 2 - (y + h / 2) * G.zoom;
    applyTransform();
    G.flash = id;
    requestRender();
    setTimeout(() => {
      if (G.flash !== id) return;
      G.flash = null;
      const box = nodesHost.querySelector(`.gnode[data-id="${CSS.escape(id)}"]`);
      if (box) box.classList.remove('flash');
    }, 900);
  }

  return {
    render: requestRender,
    reveal,
    openAt,
    pinPositions,
    fit,
    onKey,
    // For tests and the console.
    _state: G,
    _connect: connect,
    _addNode: addNode,
    _wireProblem: wireProblem,
  };
})();
