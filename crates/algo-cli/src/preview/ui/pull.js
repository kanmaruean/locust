// Locust preview: pulling points of a form-found shape. Finding the point under the pointer, moving
// it with the pointer, and the edit that keeps it there. Everything here works on plain values: no
// page and no state, so it can be checked on its own. Loaded before app.js.
//
// A view is the camera in world coordinates: { eye, right, up, back, tan, width, height }, with unit
// axes (`back` points from the model to the viewer), the tangent of half the view's angle from top
// to bottom, and the size in pixels. Points are [x, y, z]; lists of them are flat arrays of xyz.
'use strict';

const Pull = (() => {
  const REACH_PX = 12;
  const AXES = ['x', 'y', 'z'];

  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const at = (points, i) => [points[i * 3], points[i * 3 + 1], points[i * 3 + 2]];

  // -------------------------------------------------------------------------------------------
  // The view
  // -------------------------------------------------------------------------------------------

  // World units in a pixel, at a distance in front of the viewer.
  const pixelSize = (view, depth) => (2 * depth * view.tan) / view.height;

  // Where a point is on screen: [x, y, distance in front of the viewer], or null behind the viewer.
  function project(view, p) {
    const d = sub(p, view.eye);
    const depth = -dot(d, view.back);
    if (depth <= 0) return null;
    const px = pixelSize(view, depth);
    return [view.width / 2 + dot(d, view.right) / px, view.height / 2 - dot(d, view.up) / px, depth];
  }

  // The direction from the eye through a pixel, one unit in front of the viewer.
  function ray(view, [x, y]) {
    const px = pixelSize(view, 1);
    const [r, u] = [(x - view.width / 2) * px, (view.height / 2 - y) * px];
    return [0, 1, 2].map((k) => view.right[k] * r + view.up[k] * u - view.back[k]);
  }

  // The point under the pointer in several lists: { list, index }, or null. A list is
  // { points, onTop }, with the indices of the points that show through the model in `onTop`. Other
  // points further back than the slope of a surface around the nearest one explains are on its far
  // side and are left out. The rest go by their distance on screen.
  function pick(view, lists, [x, y]) {
    const near = [];
    lists.forEach(({ points, onTop }, list) => {
      for (let index = 0; index * 3 < points.length; index++) {
        const s = project(view, at(points, index));
        const off = s ? Math.hypot(s[0] - x, s[1] - y) : Infinity;
        if (off <= REACH_PX) near.push({ list, index, off, depth: s[2], onTop: onTop.has(index) });
      }
    });
    if (!near.length) return null;
    const front = Math.min(...near.map((n) => n.depth));
    const reach = front + 4 * REACH_PX * pixelSize(view, front);
    const best = near.filter((n) => n.onTop || n.depth <= reach).reduce((a, b) => (b.off < a.off ? b : a));
    return { list: best.list, index: best.index };
  }

  // -------------------------------------------------------------------------------------------
  // Moving a point
  // -------------------------------------------------------------------------------------------

  // The largest 1, 2 or 5 times a power of ten that is at most `size`, with its decimals.
  function cleanStep(size) {
    const e = Math.floor(Math.log10(size));
    const f = [5, 2, 1].find((m) => m * 10 ** e <= size) || 1;
    return { step: f * 10 ** e, decimals: Math.min(100, Math.max(0, -e)) };
  }

  // A number in steps, without the tail that floating point leaves (0.30000000000000004), nor -0.
  const inSteps = (v, { step, decimals }) => Number((Math.round(v / step) * step).toFixed(decimals)) + 0;

  // The world axis that a drag on screen fits best: 0, 1 or 2. An axis seen nearly end on moves the
  // point far for a few pixels, so it is left out: from the top, z is.
  function fittingAxis(view, [x, y], screen) {
    const px = pixelSize(view, 1);
    const [offX, offY] = [(x - view.width / 2) * px, (view.height / 2 - y) * px];
    const fit = [0, 1, 2].map((k) => {
      if (Math.hypot(view.right[k], view.up[k]) < 0.1) return -1;
      // How the point moves on screen when it moves along the axis.
      const [dx, dy] = [view.right[k] + offX * view.back[k], -view.up[k] - offY * view.back[k]];
      return Math.abs((screen[0] - x) * dx + (screen[1] - y) * dy) / Math.hypot(dx, dy);
    });
    return fit.indexOf(Math.max(...fit));
  }

  // Where a point goes when it is dragged from `from` to a place on screen: { to, axis }. It moves in
  // the plane through `from` that faces the viewer, or with `lock` along the world axis that fits
  // best. Coordinates that move are kept to steps of a pixel or two; the others stay as they are, to
  // four more digits.
  function follow(view, from, screen, lock) {
    const seen = project(view, from);
    if (!seen) return { to: from, axis: null };
    const depth = seen[2];
    const d = ray(view, screen);
    let to;
    let axis = null;
    if (lock) {
      // The place on the axis nearest to the line of sight.
      axis = fittingAxis(view, seen, screen);
      const r = sub(from, view.eye);
      const dd = dot(d, d);
      to = [...from];
      to[axis] += (d[axis] * dot(d, r) - dd * r[axis]) / (dd - d[axis] * d[axis]);
    } else {
      to = [0, 1, 2].map((k) => view.eye[k] + d[k] * depth);
    }
    const clean = cleanStep(2 * pixelSize(view, depth));
    const fine = { step: clean.step / 1e4, decimals: Math.min(100, clean.decimals + 4) };
    return { to: to.map((v, k) => inSteps(v, Math.abs(v - from[k]) > fine.step ? clean : fine)), axis: axis === null ? null : AXES[axis] };
  }

  // -------------------------------------------------------------------------------------------
  // The pulls in the graph: form_find's `pull_points` and `pull_targets`
  // -------------------------------------------------------------------------------------------

  const isPoint = (p) => Array.isArray(p) && p.length === 3 && p.every((x) => typeof x === 'number');
  // A list of points as typed in: one point may stand alone.
  const list = (v) => (!Array.isArray(v) ? [] : typeof v[0] === 'number' ? [v] : v);

  function nearest(points, p) {
    let best = -1;
    let least = Infinity;
    for (let i = 0; i * 3 < points.length; i++) {
      const d = (points[i * 3] - p[0]) ** 2 + (points[i * 3 + 1] - p[1]) ** 2 + (points[i * 3 + 2] - p[2]) ** 2;
      if (d < least) [best, least] = [i, d];
    }
    return best;
  }

  // The pulls of a node: [{ index, to }], with the index of the pulled point in `start`.
  function pulls(node, start) {
    const inputs = node.inputs || {};
    const targets = list(inputs.pull_targets);
    return list(inputs.pull_points).flatMap((p, k) => (isPoint(p) && isPoint(targets[k]) ? [{ index: nearest(start, p), to: targets[k] }] : []));
  }

  // The graph with one point of a node pulled to `to`, or let go when that is null. The graph given
  // stays as it is.
  function put(root, id, start, index, to) {
    const nodes = root.nodes.map((node) => {
      if (node.id !== id) return node;
      const inputs = { ...node.inputs };
      const points = [];
      const targets = [];
      const add = (p, t) => { points.push(p); targets.push(t); };
      const old = list(inputs.pull_targets);
      let placed = to === null;
      list(inputs.pull_points).forEach((p, k) => {
        if (nearest(start, p) !== index) { add(p, old[k]); return; }
        if (!placed) add(p, to);
        placed = true;
      });
      if (!placed) add(at(start, index), to);
      if (points.length) Object.assign(inputs, { pull_points: points, pull_targets: targets });
      else { delete inputs.pull_points; delete inputs.pull_targets; }
      return { ...node, inputs };
    });
    return { ...root, nodes };
  }

  return { at, project, pick, cleanStep, follow, pulls, put };
})();

// For checking these functions outside a browser.
if (typeof module !== 'undefined') module.exports = Pull;
