// Locust preview: node groups. Changes to a graph that involve groups (making one from nodes,
// taking one apart, renaming its ports, copying one in), and the ports a group node has. Everything
// here works on plain graph objects: no page and no state, so it can be checked on its own.
// Functions that change a graph do so in place, and those that give { error } may leave it half
// changed, so callers hand in a copy (see editGroups in app.js). Loaded before app.js.
'use strict';

const Groups = (() => {
  const PREFIX = 'group:';
  const MAX_NAME = 64;

  const has = (o, k) => !!o && Object.prototype.hasOwnProperty.call(o, k);
  const nameOf = (op) => (typeof op === 'string' && op.startsWith(PREFIX) ? op.slice(PREFIX.length) : null);
  const split = (ep) => { const s = String(ep); const i = s.indexOf('.'); return i < 0 ? [s, ''] : [s.slice(0, i), s.slice(i + 1)]; };
  const def = (root, name) => (has(root.groups, name) ? root.groups[name] : null);
  const clone = (v) => (v === undefined ? undefined : JSON.parse(JSON.stringify(v)));

  // An own key even when it is called __proto__.
  function put(obj, key, value) {
    Object.defineProperty(obj, key, { value, enumerable: true, writable: true, configurable: true });
  }

  // -------------------------------------------------------------------------------------------
  // Whole numbers written as floats (2.0) are marked by JSON pointer in the page. Changes that move
  // nodes about would lose the marks, so `lift` puts them into the values and `lower` takes them
  // back out as pointers.
  // -------------------------------------------------------------------------------------------

  const FLOAT = '\u0000float';
  const isFloat = (v) => !!v && typeof v === 'object' && has(v, FLOAT);
  const escape = (k) => String(k).replace(/~/g, '~0').replace(/\//g, '~1');

  function mapTree(value, ptr, leaf) {
    const found = leaf(value, ptr);
    if (found !== undefined) return found;
    if (Array.isArray(value)) return value.map((x, k) => mapTree(x, `${ptr}/${k}`, leaf));
    const out = {};
    for (const k of Object.keys(value)) put(out, k, mapTree(value[k], `${ptr}/${escape(k)}`, leaf));
    return out;
  }

  function lift(value, floats) {
    return mapTree(value, '', (v, ptr) => {
      if (typeof v === 'number' && floats.has(ptr)) return { [FLOAT]: v };
      return v === null || typeof v !== 'object' ? v : undefined;
    });
  }

  // Adds the pointers to `floats` and gives the plain value.
  function lower(value, floats) {
    return mapTree(value, '', (v, ptr) => {
      if (isFloat(v)) { floats.add(ptr); return v[FLOAT]; }
      return v === null || typeof v !== 'object' ? v : undefined;
    });
  }

  // The same text for the same value, whatever the order of its keys.
  function canonical(v) {
    if (isFloat(v)) return String(v[FLOAT]);
    if (Array.isArray(v)) return `[${v.map(canonical).join(',')}]`;
    if (v && typeof v === 'object') return `{${Object.keys(v).sort().map((k) => `${JSON.stringify(k)}:${canonical(v[k])}`).join(',')}}`;
    return JSON.stringify(v);
  }

  // -------------------------------------------------------------------------------------------
  // Ports of a group node, as the engine works them out (groups.rs in algo-graph)
  // -------------------------------------------------------------------------------------------

  function fits(src, dst) {
    return src === dst || src === 'any' || dst === 'any' || (src === 'int' && dst === 'number');
  }

  // The type of a port that feeds inputs of all of `types`, or null when no value fits them all.
  function commonType(types) {
    const specific = types.filter((t) => t !== 'any');
    if (!specific.length) return types.length ? 'any' : null;
    return specific.find((t) => types.every((to) => fits(t, to))) || null;
  }

  function widest(accesses) {
    return accesses.includes('tree') ? 'tree' : accesses.includes('list') ? 'list' : 'item';
  }

  // Ports of an operator or group; undefined when there is no such one. `open` guards against
  // groups that contain themselves.
  function meta(root, catalog, op, open = []) {
    const name = nameOf(op);
    if (name === null) return catalog.get(op);
    const g = def(root, name);
    if (!g || open.includes(name)) return undefined;
    const inside = [...open, name];
    const nodes = new Map((g.nodes || []).map((n) => [n.id, n]));
    const metas = new Map();
    const portOf = (ep, side) => {
      const [id, port] = split(ep);
      const node = nodes.get(id);
      if (!node) return {};
      if (!metas.has(node.op)) metas.set(node.op, meta(root, catalog, node.op, inside));
      const m = metas.get(node.op);
      return { node, port, spec: m && m[side].find((p) => p.name === port) };
    };
    const inputs = (g.inputs || []).map((input) => {
      const to = (input.to || []).map((ep) => portOf(ep, 'inputs')).filter((t) => t.spec);
      const own = to.map(({ node, port, spec }) => (has(node.inputs, port) ? node.inputs[port] : undefined));
      const fallback = to.map(({ spec }, k) => (own[k] !== undefined ? own[k] : spec.default));
      const out = {
        name: input.name,
        value_type: commonType(to.map((t) => t.spec.value_type)) || 'any',
        access: to.length ? widest(to.map((t) => t.spec.access)) : 'tree',
        required: to.some(({ spec }, k) => spec.required && own[k] === undefined),
        description: input.description || (to.length ? to[0].spec.description : ''),
      };
      if (fallback.length && fallback.every((f) => f !== undefined && canonical(f) === canonical(fallback[0]))) out.default = fallback[0];
      // The page offers to open a file where an import node's file comes in.
      if (to.some(({ node, spec }) => spec.opens_file || (spec.name === 'file' && spec.value_type === 'text' && /^(import_|drawing_image$)/.test(node.op)))) out.opens_file = true;
      return out;
    });
    const outputs = (g.outputs || []).map((output) => {
      const { spec } = portOf(output.from, 'outputs');
      return {
        name: output.name,
        value_type: spec ? spec.value_type : 'any',
        description: output.description || (spec ? spec.description : ''),
      };
    });
    const count = (g.nodes || []).length;
    return { op, category: 'group', description: g.description || `A group of ${count} node${count === 1 ? '' : 's'}.`, inputs, outputs };
  }

  // -------------------------------------------------------------------------------------------
  // Looking around
  // -------------------------------------------------------------------------------------------

  // The graph itself (key null) and the inside of each group.
  function levels(root) {
    return [[null, root], ...Object.keys(root.groups || {}).map((name) => [name, root.groups[name]])];
  }

  const level = (root, key) => (key === null ? root : def(root, key));

  // Names of the groups inside a group, however deep, itself included.
  function closure(groups, name) {
    const seen = new Set();
    const stack = [name];
    while (stack.length) {
      const n = stack.pop();
      if (seen.has(n) || !has(groups, n)) continue;
      seen.add(n);
      for (const node of groups[n].nodes || []) if (nameOf(node.op) !== null) stack.push(nameOf(node.op));
    }
    return seen;
  }

  // How many nodes use a group, in the graph and inside groups.
  function uses(root, name) {
    let n = 0;
    for (const [, l] of levels(root)) for (const node of l.nodes || []) if (nameOf(node.op) === name) n++;
    return n;
  }

  // Groups that no node of the graph reaches.
  function unused(root) {
    const used = new Set();
    for (const node of root.nodes || []) {
      const name = nameOf(node.op);
      if (name !== null) for (const n of closure(root.groups || {}, name)) used.add(n);
    }
    return Object.keys(root.groups || {}).filter((n) => !used.has(n));
  }

  // Letters, digits, _ and - in any script, as the engine takes them.
  function validName(name) {
    return name.length > 0 && [...name].length <= MAX_NAME && /^(?:[A-Za-z0-9_-]|[^\x00-\x7f\s\p{Cc}])+$/u.test(name);
  }

  // A name to use, made from what was typed.
  function cleanName(raw) {
    const s = String(raw).trim().replace(/\s+/g, '_').replace(/[\x00-\x7f\p{Cc}]/gu, (c) => (/[A-Za-z0-9_-]/.test(c) ? c : ''));
    return [...s].slice(0, MAX_NAME).join('');
  }

  function unique(base, taken) {
    if (!taken.has(base)) return base;
    for (let k = 2; ; k++) if (!taken.has(`${base}${k}`)) return `${base}${k}`;
  }

  const freeName = (root, base) => unique(base, new Set(Object.keys(root.groups || {})));

  // Change every input and output the optimize block names with `f(endpoint, 'input' | 'output')`.
  function eachRef(root, f) {
    const walk = (v) => {
      if (!v || typeof v !== 'object') return;
      for (const k of Object.keys(v)) {
        if (typeof v[k] === 'string' && (k === 'input' || k === 'output')) v[k] = f(v[k], k);
        else walk(v[k]);
      }
    };
    walk(root.optimize);
  }

  // -------------------------------------------------------------------------------------------
  // Making a group from nodes
  // -------------------------------------------------------------------------------------------

  function reach(edges, from) {
    const seen = new Set();
    const stack = [...from];
    while (stack.length) {
      for (const next of edges.get(stack.pop()) || []) if (!seen.has(next)) { seen.add(next); stack.push(next); }
    }
    return seen;
  }

  function edgesOf(wires, skipFrom) {
    const fwd = new Map();
    const back = new Map();
    const add = (m, a, b) => { if (!m.has(a)) m.set(a, new Set()); m.get(a).add(b); };
    for (const w of wires || []) {
      const [a] = split(w.from);
      const [b] = split(w.to);
      if (a === skipFrom) continue;
      add(fwd, a, b);
      add(back, b, a);
    }
    return { fwd, back };
  }

  // The nodes that get data from inside a loop without feeding it back (the engine refuses those).
  function loopLeaks(l) {
    const op = new Map((l.nodes || []).map((n) => [n.id, n.op]));
    const out = new Set();
    for (const w of l.wires || []) {
      const [start, port] = split(w.from);
      const [end] = split(w.to);
      if (op.get(start) !== 'loop_start' || port !== 'loop' || op.get(end) !== 'loop_end') continue;
      const feeds = reach(edgesOf(l.wires).back, [end]);
      for (const id of reach(edgesOf(l.wires, end).fwd, [start])) if (id !== end && !feeds.has(id)) out.add(id);
    }
    return out;
  }

  // Turn the nodes `ids` of a level into one group node. What fed them from outside becomes the
  // group's inputs, and what was used outside (by wires, the graph's outputs, the optimize block)
  // its outputs, so the graph gives the same results.
  // Gives { id, moved } (moved: output endpoint before -> after), or { error }.
  function make(root, catalog, key, ids, name) {
    const l = level(root, key);
    const sel = new Set(ids);
    const chosen = l.nodes.filter((n) => sel.has(n.id));
    if (!chosen.length) return { error: 'Select the nodes to group first.' };
    if (!validName(name)) return { error: 'A group name has letters, digits, _ and - only.' };
    if (def(root, name)) return { error: `There is already a group named ${name}.` };
    const wires = l.wires || [];
    const inSel = (ep) => sel.has(split(ep)[0]);
    const byId = new Map(l.nodes.map((n) => [n.id, n]));

    for (const w of wires) {
      const [a, port] = split(w.from);
      if (port === 'loop' && byId.has(a) && byId.get(a).op === 'loop_start' && inSel(w.from) !== inSel(w.to)) {
        return { error: `A loop is grouped whole: select ${a}, ${split(w.to)[0]} and the nodes between them.` };
      }
    }
    // A node on a path from the selection back into it would have to run in the middle of the group.
    const { fwd, back } = edgesOf(wires);
    const after = reach(fwd, sel);
    const before = reach(back, sel);
    const between = l.nodes.filter((n) => !sel.has(n.id) && after.has(n.id) && before.has(n.id)).map((n) => n.id);
    if (between.length) {
      const one = between.length === 1;
      return { error: `${between.join(', ')} ${one ? 'sits' : 'sit'} between the selected nodes. Select ${one ? 'it' : 'them'} too.` };
    }

    const typeOf = (ep) => {
      const [id, port] = split(ep);
      const m = byId.has(id) && meta(root, catalog, byId.get(id).op);
      const p = m && m.inputs.find((q) => q.name === port);
      return p ? p.value_type : 'any';
    };
    // A port is called what it is on the node inside, with the node's name when two would clash.
    const portName = (ep, taken) => {
      const [id, port] = split(ep);
      const free = taken.has(port) ? unique(`${id}_${port}`, taken) : port;
      taken.add(free);
      return free;
    };

    // Inputs. One source that feeds several of the nodes becomes one input.
    const inputs = [];
    const inNames = new Set();
    const bySource = new Map();
    const inputFor = (source, ep) => {
      if (!bySource.has(source)) bySource.set(source, []);
      const list = bySource.get(source);
      let found = list.find((i) => i.to.includes(ep)) || list.find((i) => commonType([...i.to, ep].map(typeOf)));
      if (!found) {
        found = { name: portName(ep, inNames), to: [] };
        inputs.push(found);
        list.push(found);
      }
      if (!found.to.includes(ep)) found.to.push(ep);
      return found.name;
    };
    const id = unique(name, new Set(l.nodes.filter((n) => !sel.has(n.id)).map((n) => n.id)));
    const instance = { id, op: PREFIX + name, inputs: {} };
    const outerWires = [];
    const innerWires = [];
    for (const w of wires) {
      if (inSel(w.from) && inSel(w.to)) innerWires.push(w);
      else if (inSel(w.to)) {
        const to = `${id}.${inputFor(`wire ${w.from}`, w.to)}`;
        if (!outerWires.some((o) => o.to === to)) outerWires.push({ from: w.from, to });
      } else outerWires.push(w);
    }
    if (key !== null) {
      // Inside another group: its inputs that fed the nodes now feed the new group.
      for (const input of l.inputs || []) {
        input.to = [...new Set((input.to || []).map((ep) => (inSel(ep) ? `${id}.${inputFor(`input ${input.name}`, ep)}` : ep)))];
      }
    } else {
      // Genes write into inputs of the graph's own nodes, so those stay within reach.
      eachRef(root, (ep, kind) => {
        if (kind !== 'input' || !inSel(ep)) return ep;
        const [node, port] = split(ep);
        const to = inputFor(`gene ${ep}`, ep);
        if (has(byId.get(node).inputs, port)) put(instance.inputs, to, clone(byId.get(node).inputs[port]));
        return `${id}.${to}`;
      });
    }

    // Outputs.
    const outputs = [];
    const outNames = new Set();
    const moved = new Map();
    const reroute = (ep) => {
      if (!inSel(ep)) return ep;
      if (!moved.has(ep)) {
        const port = portName(ep, outNames);
        outputs.push({ name: port, from: ep });
        moved.set(ep, `${id}.${port}`);
      }
      return moved.get(ep);
    };
    for (const w of outerWires) w.from = reroute(w.from);
    // The results that no wire takes further.
    const ends = () => {
      const used = new Set(wires.map((w) => split(w.from)[0]));
      for (const n of chosen) {
        const m = !used.has(n.id) && meta(root, catalog, n.op);
        if (m) for (const p of m.outputs) if (!(n.op === 'loop_end' && p.name.startsWith('history_'))) reroute(`${n.id}.${p.name}`);
      }
    };
    if (key === null) {
      eachRef(root, (ep, kind) => (kind === 'output' ? reroute(ep) : ep));
      if ((root.outputs || []).length) root.outputs = root.outputs.map(reroute);
      else ends(); // a graph without declared outputs shows what its last nodes give
    } else {
      for (const o of l.outputs || []) o.from = reroute(o.from);
    }
    if (!outputs.length) ends();
    if (!outputs.length) return { error: 'These nodes give no result a group could pass on.' };

    // The new node takes the place of the first one, in the middle of where they all were.
    const placed = chosen.filter((n) => Array.isArray(n.pos));
    if (placed.length) instance.pos = [0, 1].map((k) => Math.round(placed.reduce((s, n) => s + n.pos[k], 0) / placed.length));
    const at = l.nodes.indexOf(chosen[0]);
    l.nodes = l.nodes.flatMap((n, k) => (k === at ? [instance] : sel.has(n.id) ? [] : [n]));
    l.wires = outerWires;
    if (loopLeaks(l).has(id)) return { error: 'Some of these nodes run inside a loop and some outside it. Group nodes from one side of the loop.' };
    if (!root.groups) root.groups = {};
    put(root.groups, name, { inputs, outputs, nodes: chosen, wires: innerWires });
    return { id, moved };
  }

  // -------------------------------------------------------------------------------------------
  // Taking a group node apart
  // -------------------------------------------------------------------------------------------

  // Put the nodes inside a group node back in its place. The definition goes too when no other node
  // uses it. Gives { ids, moved } or { error }.
  function ungroup(root, key, id) {
    const l = level(root, key);
    const at = l.nodes.findIndex((n) => n.id === id);
    const node = l.nodes[at];
    const name = node ? nameOf(node.op) : null;
    const g = name !== null && def(root, name);
    if (!g) return { error: `${id} is not a group of this graph.` };
    const taken = new Set(l.nodes.filter((n) => n.id !== id).map((n) => n.id));
    const ids = new Map();
    for (const n of g.nodes) {
      const free = taken.has(n.id) ? unique(`${id}_${n.id}`, taken) : n.id;
      taken.add(free);
      ids.set(n.id, free);
    }
    const map = (ep) => { const [n, p] = split(ep); return `${ids.has(n) ? ids.get(n) : n}.${p}`; };
    const nodes = clone(g.nodes);
    for (const n of nodes) n.id = ids.get(n.id);
    // Around where the group node was, or placed anew when some have no position.
    if (Array.isArray(node.pos) && nodes.every((n) => Array.isArray(n.pos))) {
      const mid = [0, 1].map((k) => nodes.reduce((s, n) => s + n.pos[k], 0) / nodes.length);
      for (const n of nodes) n.pos = n.pos.map((v, k) => Math.round(v - mid[k] + node.pos[k]));
    } else for (const n of nodes) delete n.pos;

    const byId = new Map(nodes.map((n) => [n.id, n]));
    const targets = new Map((g.inputs || []).map((i) => [`${id}.${i.name}`, (i.to || []).map(map)]));
    const inner = (ep) => { const [n, p] = split(ep); return [byId.get(n), p]; };
    for (const i of g.inputs || []) {
      if (!has(node.inputs, i.name)) continue;
      for (const ep of targets.get(`${id}.${i.name}`)) {
        const [n, p] = inner(ep);
        if (!n) continue;
        if (!n.inputs) n.inputs = {};
        put(n.inputs, p, clone(node.inputs[i.name]));
      }
    }
    const moved = new Map((g.outputs || []).map((o) => [`${id}.${o.name}`, map(o.from)]));
    const from = (ep) => (moved.has(ep) ? moved.get(ep) : ep);
    const wires = [];
    for (const w of l.wires || []) {
      for (const to of targets.has(w.to) ? targets.get(w.to) : [w.to]) {
        // The wire's value takes the place of the one inside.
        const [n, p] = targets.has(w.to) ? inner(to) : [];
        if (n && n.inputs) delete n.inputs[p];
        wires.push({ ...w, from: from(w.from), to });
      }
    }
    for (const w of g.wires || []) wires.push({ ...clone(w), from: map(w.from), to: map(w.to) });
    l.wires = wires;
    l.nodes.splice(at, 1, ...nodes);

    if (key === null) {
      if (Array.isArray(l.outputs)) l.outputs = [...new Set(l.outputs.map(from))];
      for (const gene of (root.optimize && root.optimize.genes) || []) {
        // One group input can stand for several inner ones, which a gene lists as targets.
        const list = gene.input ? [{ input: gene.input, ...(gene.pointer ? { pointer: gene.pointer } : {}) }] : gene.targets || [];
        if (!list.some((t) => targets.has(t.input))) continue;
        const next = list.flatMap((t) => (targets.has(t.input) ? targets.get(t.input).map((input) => ({ ...t, input })) : [t]));
        for (const k of ['input', 'pointer', 'targets']) delete gene[k];
        if (next.length === 1) Object.assign(gene, next[0]);
        else gene.targets = next;
      }
      eachRef(root, (ep, kind) => (kind === 'output' ? from(ep) : ep));
    } else {
      for (const i of l.inputs || []) {
        i.to = i.to.flatMap((ep) => (targets.has(ep) ? targets.get(ep) : [ep]));
      }
      for (const o of l.outputs || []) o.from = from(o.from);
    }
    if (!uses(root, name)) dropGroups(root, [name]);
    return { ids: nodes.map((n) => n.id), moved };
  }

  function dropGroups(root, names) {
    for (const n of names) delete root.groups[n];
    if (root.groups && !Object.keys(root.groups).length) delete root.groups;
  }

  // -------------------------------------------------------------------------------------------
  // Changing a group and every node that uses it
  // -------------------------------------------------------------------------------------------

  function rename(root, old, name) {
    if (!validName(name)) return { error: 'A group name has letters, digits, _ and - only.' };
    if (name !== old && def(root, name)) return { error: `There is already a group named ${name}.` };
    const next = {};
    for (const k of Object.keys(root.groups)) put(next, k === old ? name : k, root.groups[k]);
    root.groups = next;
    for (const [, l] of levels(root)) for (const n of l.nodes || []) if (nameOf(n.op) === old) n.op = PREFIX + name;
    return {};
  }

  // Run `f(key, level, ids)` on each level that has nodes using a group, with those nodes' ids.
  function eachUse(root, name, f) {
    for (const [key, l] of levels(root)) {
      const ids = new Set((l.nodes || []).filter((n) => nameOf(n.op) === name).map((n) => n.id));
      if (ids.size) f(key, l, ids);
    }
  }

  // side: 'inputs' or 'outputs'.
  function renamePort(root, name, side, old, to) {
    const g = def(root, name);
    if (!to || to.includes('.')) return { error: 'A port name cannot be empty or contain a dot.' };
    if (to === old) return {};
    if (g[side].some((p) => p.name === to)) return { error: `${name} already has an ${side === 'inputs' ? 'input' : 'output'} named ${to}.` };
    g[side].find((p) => p.name === old).name = to;
    eachUse(root, name, (key, l, ids) => {
      const swap = (ep) => { const [n, p] = split(ep); return ids.has(n) && p === old ? `${n}.${to}` : ep; };
      if (side === 'inputs') {
        for (const w of l.wires || []) w.to = swap(w.to);
        for (const n of l.nodes) {
          if (!ids.has(n.id) || !has(n.inputs, old)) continue;
          const next = {};
          for (const k of Object.keys(n.inputs)) put(next, k === old ? to : k, n.inputs[k]);
          n.inputs = next;
        }
        if (key === null) eachRef(root, (ep, kind) => (kind === 'input' ? swap(ep) : ep));
        else for (const i of l.inputs || []) i.to = i.to.map(swap);
      } else {
        for (const w of l.wires || []) w.from = swap(w.from);
        if (key !== null) for (const o of l.outputs || []) o.from = swap(o.from);
        else {
          if (Array.isArray(l.outputs)) l.outputs = l.outputs.map(swap);
          eachRef(root, (ep, kind) => (kind === 'output' ? swap(ep) : ep));
        }
      }
    });
    return {};
  }

  // Take ports off a group, with the wires and values at every node that uses it. A port of an
  // outer group that stood for one of them alone goes too.
  function removePorts(root, name, side, names) {
    const g = def(root, name);
    const gone = new Set(names);
    if (!gone.size) return;
    g[side] = (g[side] || []).filter((p) => !gone.has(p.name));
    eachUse(root, name, (key, l, ids) => {
      const keep = (ep) => { const [n, p] = split(ep); return !(ids.has(n) && gone.has(p)); };
      if (side === 'inputs') {
        l.wires = (l.wires || []).filter((w) => keep(w.to));
        for (const n of l.nodes) if (ids.has(n.id) && n.inputs) for (const p of gone) delete n.inputs[p];
      } else {
        l.wires = (l.wires || []).filter((w) => keep(w.from));
        if (key === null && Array.isArray(l.outputs)) l.outputs = l.outputs.filter(keep);
      }
      if (key !== null) prune(root, key, side, keep);
    });
  }

  // Drop the inner ports that `keep` says are gone from a group's own ports on one side, and the
  // ports left with none.
  function prune(root, name, side, keep) {
    const g = def(root, name);
    if (side === 'inputs') {
      for (const i of g.inputs || []) i.to = i.to.filter(keep);
      removePorts(root, name, side, (g.inputs || []).filter((i) => !i.to.length).map((i) => i.name));
    } else {
      removePorts(root, name, side, (g.outputs || []).filter((o) => !keep(o.from)).map((o) => o.name));
    }
  }

  // -------------------------------------------------------------------------------------------
  // Copies: between graphs, and one node's own
  // -------------------------------------------------------------------------------------------

  // A group with those inside it, as a file for the saved groups.
  function extract(root, name) {
    const groups = {};
    for (const n of [...closure(root.groups, name)].sort()) put(groups, n, clone(root.groups[n]));
    return { version: '0.1', group: name, groups };
  }

  // Whether the graph has exactly this saved group.
  function hasSame(root, file) {
    return Object.keys(file.groups).every((n) => def(root, n) && canonical(def(root, n)) === canonical(file.groups[n]));
  }

  // Copy a saved group into the graph; gives the name it has there. A definition the graph already
  // has is used as it is; one that differs from the graph's under the same name comes in under a
  // new name, so nothing in the graph changes.
  function bring(root, file) {
    const names = new Map();
    const taken = new Set(Object.keys(root.groups || {}));
    // Those inside first: a definition that holds a renamed one is a different one too.
    const order = [];
    const visit = (n, open) => {
      if (order.includes(n) || open.includes(n) || !has(file.groups, n)) return;
      for (const node of file.groups[n].nodes || []) if (nameOf(node.op) !== null) visit(nameOf(node.op), [...open, n]);
      order.push(n);
    };
    for (const n of Object.keys(file.groups)) visit(n, []);
    for (const n of order) {
      const d = clone(file.groups[n]);
      for (const node of d.nodes || []) if (names.has(nameOf(node.op))) node.op = PREFIX + names.get(nameOf(node.op));
      if (def(root, n) && canonical(def(root, n)) === canonical(d)) { names.set(n, n); continue; }
      const name = unique(n, taken);
      taken.add(name);
      names.set(n, name);
      if (!root.groups) root.groups = {};
      put(root.groups, name, d);
    }
    return names.get(file.group);
  }

  // Change the graph's version of a group, and of those inside it, to the saved one.
  function update(root, file) {
    for (const n of Object.keys(file.groups)) put(root.groups, n, clone(file.groups[n]));
  }

  // Give one node a definition of its own, so edits to it leave the other uses alone.
  function separate(root, key, id) {
    const node = level(root, key).nodes.find((n) => n.id === id);
    const old = nameOf(node.op);
    const name = freeName(root, old);
    put(root.groups, name, clone(def(root, old)));
    node.op = PREFIX + name;
    return name;
  }

  return {
    PREFIX, nameOf, split, has, put, lift, lower, fits, meta, closure, uses, unused, validName, cleanName, freeName,
    make, ungroup, dropGroups, rename, renamePort, removePorts, prune, extract, hasSame, bring, update, separate, eachRef,
  };
})();

// For checking these functions outside a browser.
if (typeof module !== 'undefined') module.exports = Groups;
