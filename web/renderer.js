/* CPU Canvas2D renderer for frames from worker.js (docs/core-schema.md §8).
 *
 * Built for 10,000 robots without a GPU. Measured in headless Chrome with the
 * GPU off (10k robots): one path of rectangles 14.9 ms/frame, fillRect per
 * robot 5.9 ms; 2,000 outlined circles at 2× pixel density: one path of arcs
 * 48 ms, stamping a pre-drawn sprite 14.7 ms. So tiny robots are fillRects,
 * larger ones and light rings are sprites (cached per colour, size and pixel
 * density) stamped at whole-pixel positions. Detail that stops being
 * readable at large counts (outlines, target lines, visibility and SEC
 * circles) is dropped automatically; see LOD. The selected robot is always
 * drawn in full.
 *
 * Drawing is coalesced: `requestDraw()` schedules at most one draw per
 * animation frame however many frames, zooms or hovers arrive.
 */

import { readTokens } from "./kit/shell.js";

const SUPERSCRIPT = { "-": "⁻", 0: "⁰", 1: "¹", 2: "²", 3: "³", 4: "⁴", 5: "⁵", 6: "⁶", 7: "⁷", 8: "⁸", 9: "⁹" };
/** The gap between neighbouring doubles near `m` (a size): what positions that big cannot be told apart below. */
export function ulpOf(m) {
  m = Math.abs(m);
  return m > 1e-300 ? 2 ** (Math.floor(Math.log2(m)) - 52) : 5e-324;
}

/** A distance in the simulation's units, to three significant digits: 37.5, 0.0179, 1.79×10⁻⁵. */
export function fmtDistance(v) {
  if (v === 0 || !isFinite(v)) return v === 0 ? "0" : "—";
  if (v >= 1e-3 && v < 1e7) return String(+v.toPrecision(3));
  const [m, e] = v.toExponential(2).split("e");
  return `${m}×10${[...String(Number(e))].map((c) => SUPERSCRIPT[c]).join("")}`;
}

// Colours by robot state, fault and task. Each names a semantic token of web/kit/tokens.css; `fill` is
// that token's value in the theme on screen, filled in by readPalette(). A fault is never told by colour
// alone: `mark` is the glyph it also gets (a cross through the disc, a second outline).
export const COLORS = [
  { key: "active", label: "Active", token: "--s-idle", fill: "" },
  { key: "move", label: "Moving", token: "--s-moving", fill: "" },
  { key: "frozen", label: "Frozen", token: "--s-held", fill: "" },
  { key: "terminated", label: "Terminated", token: "--s-done", fill: "" },
  { key: "crash", label: "Crashed", token: "--f-crash", fill: "", mark: "cross" },
  { key: "byzantine", label: "Byzantine", token: "--f-byzantine", fill: "", mark: "double" },
  { key: "omission", label: "Omission fault", token: "--f-omission", fill: "" },
  { key: "mobility", label: "Mobility fault", token: "--f-omission", fill: "", mark: "bar" },
  { key: "delay", label: "Delay fault", token: "--f-delay", fill: "" },
  { key: "task-red", label: "SEC task", token: "--m-task-red", fill: "" },
  { key: "task-blue", label: "Gathering task", token: "--m-task-blue", fill: "" },
];
// Motion trails and decision pulses are drawn up to these swarm sizes (they cost a path per robot).
const TRAIL_MAX = 1500, TRAIL_LEN = 28, PULSE_MAX = 200, PULSE_MS = 650, HALO_MS = 1800;
// Swarms up to this size glide between frames; bigger ones move in steps too small to notice, so they skip it.
const GLIDE_MAX = 4000;
const C = Object.fromEntries(COLORS.map((c, i) => [c.key, i]));
// Pattern Formation overlay (shown in the legend while it is drawn).
const PATTERN_TOKENS = {
  line: "--m-pattern-line",       // dark yellow: the pattern, its points joined in order
  reached: "--m-pattern-reached", // bright yellow halo: a robot sitting on a pattern point
  omitted: "--m-pattern-omitted", // pink: robots the pattern leaves out (more robots than points), and their parking spots
};
export const PATTERN_COLORS = { line: "", reached: "", omitted: "" };
// Luminous-robot lights: light k is drawn as a ring in --light-k (0: no light).
export const LIGHTS = [null, ...Array(8).fill("")];
// Everything else the canvas draws, by what it means.
const MARK_TOKENS = {
  bg: "--canvas", bounds: "--bounds", accent: "--accent", text: "--text", outline: "--c-outline", grid: "--c-grid",
  viewDisc: "--m-view-disc", view: "--m-view", viewLimit: "--m-view-limit", viewDecide: "--m-view-decide",
  circle: "--m-circle", circleDim: "--m-circle-dim", circleStrong: "--m-circle-strong",
  multiplicity: "--m-multiplicity", measure: "--m-measure", adversary: "--m-adversary", halo: "--m-halo",
  allowed: "--m-allowed", allowedFill: "--m-allowed-fill",
  compassRing: "--m-compass-ring", compassTick: "--m-compass-tick", compassWedge: "--m-compass-wedge",
  compassNeedle: "--m-compass-needle", compassNeedleDim: "--m-compass-needle-dim",
  shadow: "--surface-2", textMuted: "--text-2",
  viewport: "--m-viewport", viewportFill: "--m-viewport-fill", ghost: "--m-ghost",
};

/** Reads the state, pattern and light colours of the theme on screen into COLORS, PATTERN_COLORS and LIGHTS
 *  (the legend, the inspector and the tooltip share them), and returns the marks' colours. */
export function readPalette() {
  const fills = readTokens(Object.fromEntries(COLORS.map((c) => [c.key, c.token])));
  for (const c of COLORS) c.fill = fills[c.key];
  Object.assign(PATTERN_COLORS, readTokens(PATTERN_TOKENS));
  for (let l = 1; l < LIGHTS.length; l++) LIGHTS[l] = readTokens({ v: `--light-${l}` }).v;
  return readTokens(MARK_TOKENS);
}

/** The legend's (and a chip's) colour dot for COLORS entry `c`, with the same fault mark as on the canvas. */
export function dotHtml(c) {
  return `<span class="dot${c.mark ? ` dot-${c.key}` : ""}" style="background:var(${c.token})"></span>`;
}

// Level of detail: draw these only up to this many robots.
export const LOD = { outlines: 2000, targets: 2000, visibility: 1000, circles: 1000, links: 400 };

// How far in the view may go. The real limit is the numbers, not this: positions are doubles, which cannot tell
// places closer than about 2e-16 times their size apart, so a swarm near (100, 0) can only be told apart down to
// about 1.4e-14, while one near (0, 0) can be told apart far smaller. Follow stops where the swarm is one such
// step across (see stepFollow); this only keeps the zoom number finite.
const MAX_ZOOM = 1e36;
// Circles bigger than this many CSS px cannot be seen (a swarm followed in close next to a visibility
// radius, say): skip them instead of asking the canvas for a huge arc.
const HUGE = 1e6;
export const STATE_NAMES = ["Wait", "Look", "Move", "Crash"];
const STATE_MOVE = 2, STATE_CRASH = 3, FROZEN = 4, TERMINATED = 8;

export function colorIndex(flags, fault, task) {
  if ((flags & 3) === STATE_CRASH) return C.crash;
  if (fault === 2) return C.byzantine;
  if (fault === 3) return C.omission;
  if (fault === 4) return C.delay;
  if (fault === 5) return C.mobility;
  if (task === 1) return C["task-red"];
  if (task === 2) return C["task-blue"];
  if (flags & TERMINATED) return C.terminated;
  if (flags & FROZEN) return C.frozen;
  if ((flags & 3) === STATE_MOVE) return C.move;
  return C.active;
}

export class Renderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d", { alpha: false });
    // The region "Fit" frames (world units), and the start-area outline to draw.
    this.world = { w: 600, h: 600, cx: 0, cy: 0 };
    this.outline = null;
    this.zoom = 1;
    this.pan = { x: 0, y: 0 };
    this.rotation = 0; // degrees, anticlockwise: the view turns about the middle of the free area
    // The world point drawn at screen (width/2 + pan.x, height/2 + pan.y). It is (0, 0) normally and
    // the swarm's centre while following it, so a tiny swarm far from (0, 0) is positioned as
    // (its centre - anchor) * scale and stays exact however far in the view has zoomed.
    this.anchor = { x: 0, y: 0 };
    this.follow = false;     // zoom in and out with the swarm (see stepFollow)
    this.followCap = null;   // embedded demos: Follow zooms in no further than this, and keeps the circles in view too
    this.needAnchor = false;
    this.swarm = null;       // { x, y, extent }: centre and radius of the robots that have not crashed
    this.lastStep = 0;
    this.onFollowChange = null;
    // CSS px covered by floating panels; the world is fitted into what's left.
    this.insets = { left: 0, right: 0, top: 0, bottom: 0 };
    this.options = { showLights: false, visibility: null, links: false, allowedRegion: false, multiplicities: false, walk: null, showAxes: true, grid: true, measure: null, adversary: null, editor: null, trails: false };
    // Motion trails: each robot's recent positions (world units), newest last, in a ring buffer per robot.
    this.trail = null;
    // Decision pulses: robot -> when it picked a new destination; and the targets last seen.
    this.pulses = new Map();
    this.lastTargets = null;
    this.halo = 0; // when the swarm finished (a green halo fades out), 0 if none
    this.gridState = null; // what the last grid drawn looked like (for the page and its checks)
    this.frame = null;
    // Gliding: frames reach the page in bursts (two at once, then a gap), so robots are drawn sliding from
    // where they were shown towards the newest frame over about one frame interval, instead of jumping.
    this.viewTarget = null; // the region a fitted view is widening towards (keepInView)
    this.glide = { from: null, n: -1, run: -1, t0: 0, dur: 0, gap: 16, arrived: 0, xy: null };
    this.reduceMotion = typeof matchMedia === "function" && matchMedia("(prefers-reduced-motion: reduce)").matches;
    this.selected = -1;
    this.hovered = -1;
    this.colorOf = new Uint8Array(0);
    this.counts = new Uint32Array(COLORS.length);
    this.lastDrawMs = 0;
    this.onDraw = null;
    this.pending = false;
    this.sprites = new Map();
    this.readTheme();
    this.resize();
  }

  /** Re-reads every colour from the design tokens; the page calls it after a theme change. */
  readTheme() {
    this.theme = readPalette();
    this.sprites.clear();
    this.requestDraw();
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    this.dpr = window.devicePixelRatio || 1;
    this.width = Math.max(1, rect.width);
    this.height = Math.max(1, rect.height);
    this.canvas.width = Math.floor(this.width * this.dpr);
    this.canvas.height = Math.floor(this.height * this.dpr);
    this.requestDraw();
  }

  requestDraw() {
    if (this.pending) return;
    this.pending = true;
    requestAnimationFrame(() => { this.pending = false; this.draw(); });
  }

  setFrame(frame) {
    const prev = this.frame;
    this.startGlide(frame, prev);
    this.frame = frame;
    this.recordMotion(frame, prev);
    if (frame.ended && !(prev && prev.ended) && frame.terminated === frame.flags.length && frame.flags.length > 1) this.halo = performance.now();
    if (this.follow) this.measureSwarm();
    this.requestDraw();
  }

  /** Where robots are drawn now, as absolute positions (f64), or null before the first frame. */
  shownAbsolute() {
    const g = this.glide, f = this.frame;
    if (!f) return null;
    const n = f.flags.length, ox = f.originX ?? 0, oy = f.originY ?? 0;
    const t = g.from && g.dur > 0 ? Math.min(1, (performance.now() - g.t0) / g.dur) : 1;
    const k = t * (2 - t); // the same easing as drawnXY, so a new glide starts exactly where robots are
    const out = new Float64Array(2 * n);
    for (let i = 0; i < 2 * n; i += 2) {
      const tx = ox + f.xy[i], ty = oy + f.xy[i + 1];
      out[i] = g.from ? g.from[i] + (tx - g.from[i]) * k : tx;
      out[i + 1] = g.from ? g.from[i + 1] + (ty - g.from[i + 1]) * k : ty;
    }
    return out;
  }

  /** Starts a glide from where robots are drawn to `frame`; snaps for a new run, another robot count or time
   * going back, with reduced motion, or for swarms too big to be worth it. */
  startGlide(frame, prev) {
    const g = this.glide, now = performance.now(), n = frame.flags.length;
    const same = prev && prev.run === frame.run && prev.flags.length === n && frame.time >= prev.time;
    if (same && frame.time > prev.time) {
      // Average time between frames that moved the run on: the length of one glide.
      if (g.arrived) g.gap = 0.8 * g.gap + 0.2 * Math.min(250, now - g.arrived);
      g.arrived = now;
    }
    if (!same || this.reduceMotion || n > GLIDE_MAX) { g.from = null; g.dur = 0; g.arrived = same ? g.arrived : 0; return; }
    if (frame.time === prev.time && !g.from) return;
    g.from = this.shownAbsolute();
    g.t0 = now;
    g.dur = Math.min(150, 1.5 * g.gap);
  }

  /** The frame's offsets as drawn at this instant (gliding), relative to the frame's origin. */
  drawnXY(frame) {
    const g = this.glide;
    if (!g.from || g.dur <= 0) return frame.xy;
    const k = Math.min(1, (performance.now() - g.t0) / g.dur);
    if (k >= 1) { g.from = null; return frame.xy; }
    const n2 = frame.xy.length, ox = frame.originX ?? 0, oy = frame.originY ?? 0;
    if (!g.xy || g.xy.length !== n2) g.xy = new Float32Array(n2);
    const e = k * (2 - k); // ease out: quick to start, gentle to land
    for (let i = 0; i < n2; i += 2) {
      g.xy[i] = (g.from[i] - ox) + (frame.xy[i] - (g.from[i] - ox)) * e;
      g.xy[i + 1] = (g.from[i + 1] - oy) + (frame.xy[i + 1] - (g.from[i + 1] - oy)) * e;
    }
    this.requestDraw();
    return g.xy;
  }

  /** Forget trails, pulses and the halo (a new run). */
  clearMotion() { this.trail = null; this.pulses.clear(); this.lastTargets = null; this.halo = 0; }

  /** Trails and decision pulses from a new frame. A new run (other robot count, or time going back) starts over. */
  recordMotion(f, prev) {
    const n = f.flags.length;
    if (!prev || prev.flags.length !== n || f.time < prev.time || f.events < prev.events) this.clearMotion();
    if (n <= TRAIL_MAX) {
      let t = this.trail;
      if (!t || t.n !== n) t = this.trail = { n, buf: new Float64Array(2 * n * TRAIL_LEN), head: 0, count: 0, time: -1 };
      if (f.time !== t.time) {
        const ox = f.originX ?? 0, oy = f.originY ?? 0, base = 2 * n * t.head;
        for (let i = 0; i < n; i++) { t.buf[base + 2 * i] = ox + f.xy[2 * i]; t.buf[base + 2 * i + 1] = oy + f.xy[2 * i + 1]; }
        t.head = (t.head + 1) % TRAIL_LEN;
        t.count = Math.min(TRAIL_LEN, t.count + 1);
        t.time = f.time;
      }
    }
    if (n <= PULSE_MAX && f.target) {
      const ox = f.originX ?? 0, oy = f.originY ?? 0, now = performance.now();
      const last = this.lastTargets && this.lastTargets.length === 2 * n ? this.lastTargets : null;
      const next = new Float64Array(2 * n);
      for (let i = 0; i < n; i++) {
        const tx = f.target[2 * i], ty = f.target[2 * i + 1];
        next[2 * i] = tx === tx ? ox + tx : NaN;
        next[2 * i + 1] = ty === ty ? oy + ty : NaN;
        if (last && next[2 * i] === next[2 * i] && (Math.abs(next[2 * i] - last[2 * i]) > 1e-9 || Math.abs(next[2 * i + 1] - last[2 * i + 1]) > 1e-9 || last[2 * i] !== last[2 * i])) this.pulses.set(i, now);
      }
      this.lastTargets = next;
    }
  }

  /** Centre (the frame's origin, the centroid of the robots that have not crashed) and radius. */
  measureSwarm() {
    const f = this.frame;
    if (!f) { this.swarm = null; return; }
    const { xy, flags } = f;
    let far = 0, any = false;
    for (let i = 0, n = flags.length; i < n; i++) {
      if ((flags[i] & 3) === STATE_CRASH) continue;
      any = true;
      const d = xy[2 * i] * xy[2 * i] + xy[2 * i + 1] * xy[2 * i + 1];
      if (d > far) far = d;
    }
    // While a turn is played one at a time, the walking robot's destination must be in view too.
    const w = this.options.walk;
    if (w && f.target && f.target[2 * w.robot] === f.target[2 * w.robot]) {
      const tx = f.target[2 * w.robot], ty = f.target[2 * w.robot + 1];
      far = Math.max(far, tx * tx + ty * ty);
    }
    // An embedded demo keeps the circles its algorithm draws in view as well as the robots.
    const c = f.circle;
    if (this.followCap != null && c && flags.length <= LOD.circles) {
      for (let i = 0, n = flags.length; i < n; i++) {
        const cr = c[3 * i + 2];
        if (cr >= 0) far = Math.max(far, (Math.hypot(c[3 * i], c[3 * i + 1]) + cr) ** 2);
      }
    }
    this.swarm = any ? { x: f.originX ?? 0, y: f.originY ?? 0, extent: Math.sqrt(far) } : null;
  }

  /** Follow the swarm: the view zooms in as it shrinks (and out if it spreads). Display only. */
  setFollow(on) {
    if (on === this.follow) return;
    this.follow = on;
    if (on) { this.needAnchor = true; this.lastStep = performance.now(); this.measureSwarm(); }
    this.onFollowChange?.(on);
    this.requestDraw();
  }

  /** One animation step of the follow view, called from draw(). */
  stepFollow() {
    const sw = this.swarm;
    if (!sw) return;
    const now = performance.now();
    const dt = Math.min(0.1, Math.max(0.001, (now - this.lastStep) / 1000));
    this.lastStep = now;
    // Playing a turn at a time: the camera stands still while a robot walks, so the only thing that
    // moves on screen is the robot, and it re-frames (quickly) while the next decision is shown.
    const walk = this.options.walk;
    if (walk && walk.phase === "move") return;
    if (this.needAnchor) {
      // Re-anchor on the swarm without moving anything on screen, then ease to the middle.
      const [px, py] = this.toScreen(sw.x, sw.y);
      this.pan = { x: px - this.width / 2, y: py - this.height / 2 };
      this.needAnchor = false;
    }
    const { left, right, top, bottom } = this.insets;
    const k = 1 - Math.exp(-dt / (walk ? Math.max(0.06, walk.settle / 4) : 0.25));
    this.anchor = walk
      ? { x: this.anchor.x + (sw.x - this.anchor.x) * k, y: this.anchor.y + (sw.y - this.anchor.y) * k }
      : { x: sw.x, y: sw.y };
    let gap = 0;
    // A swarm gathered to a point (radius 0) has nothing to zoom to: hold the zoom. Zooming goes down to a
    // swarm that is one step of the numbers across (half a step is the radius of two neighbouring numbers):
    // below that the positions cannot say anything more, however far in the view goes.
    const stepOfNumbers = ulpOf(Math.max(Math.abs(sw.x), Math.abs(sw.y)));
    if (sw.extent > Math.max(1e-30, 0.45 * stepOfNumbers)) {
      const w = Math.max(40, this.width - left - right), h = Math.max(40, this.height - top - bottom);
      const target = Math.min(this.followCap ?? Infinity, (0.92 * Math.min(w, h)) / (2 * sw.extent) / (this.scale / this.zoom));
      const next = Math.exp(Math.log(this.zoom) + (Math.log(target) - Math.log(this.zoom)) * k);
      this.zoom = Math.min(MAX_ZOOM, Math.max(0.05, next));
      gap = Math.abs(Math.log(target / this.zoom));
    }
    const cx = (left - right) / 2, cy = (top - bottom) / 2;
    this.pan.x += (cx - this.pan.x) * k;
    this.pan.y += (cy - this.pan.y) * k;
    const drift = walk ? Math.hypot(sw.x - this.anchor.x, sw.y - this.anchor.y) * this.scale : 0;
    if (gap > 1e-3 || drift > 0.2 || Math.hypot(cx - this.pan.x, cy - this.pan.y) > 0.2) this.requestDraw();
  }
  /** The region "Fit" frames: w × h world units centred on (cx, cy). */
  setView(w, h, cx = 0, cy = 0) {
    this.viewTarget = null;
    const fitted = this.isFitted();
    this.world = { w: Math.max(1e-6, w), h: Math.max(1e-6, h), cx, cy };
    if (fitted && !this.follow) this.fitView(); else this.requestDraw();
  }
  /** Keep in view: while the view is fitted (the user has not panned or zoomed) and not following, widen the
   * region smoothly so every robot of `frame` stays inside, with a margin. Never narrows it. */
  keepInView(frame) {
    if (this.follow || !this.isFitted() || !frame) return;
    const { xy, flags } = frame, ox = frame.originX ?? 0, oy = frame.originY ?? 0, w = this.world;
    let x0 = w.cx - w.w / 2, x1 = w.cx + w.w / 2, y0 = w.cy - w.h / 2, y1 = w.cy + w.h / 2, out = false;
    for (let i = 0, n = flags.length; i < n; i++) {
      const x = ox + xy[2 * i], y = oy + xy[2 * i + 1];
      if (x < x0 || x > x1 || y < y0 || y > y1) { out = true; x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
    }
    if (!out) return;
    const mx = 0.15 * (x1 - x0), my = 0.15 * (y1 - y0);
    this.viewTarget = { w: x1 - x0 + 2 * mx, h: y1 - y0 + 2 * my, cx: (x0 + x1) / 2, cy: (y0 + y1) / 2 };
    this.requestDraw();
  }
  /** One step of a widening view (see keepInView), called from draw(). */
  stepViewTarget() {
    const t = this.viewTarget;
    if (!t) return;
    if (this.follow || !this.isFitted()) { this.viewTarget = null; return; }
    const w = this.world, k = 0.18;
    const next = { w: w.w + (t.w - w.w) * k, h: w.h + (t.h - w.h) * k, cx: w.cx + (t.cx - w.cx) * k, cy: w.cy + (t.cy - w.cy) * k };
    const done = Math.abs(next.w - t.w) < 1e-3 * t.w && Math.abs(next.h - t.h) < 1e-3 * t.h;
    this.world = done ? { ...t } : next;
    this.fitView();
    if (done) this.viewTarget = null; else this.requestDraw();
  }
  /** The start-area outline (see startOutline in start.js), or null for none. */
  setOutline(outline) { this.outline = outline; this.requestDraw(); }

  fittedPan() {
    const { left, right, top, bottom } = this.insets;
    const zoom = this.zoom;
    this.zoom = 1;
    const s = this.scale;
    this.zoom = zoom;
    return { x: (left - right) / 2 - (this.world.cx - this.anchor.x) * s, y: (top - bottom) / 2 + (this.world.cy - this.anchor.y) * s };
  }
  isFitted() {
    const p = this.fittedPan();
    return this.zoom === 1 && Math.abs(this.pan.x - p.x) < 0.5 && Math.abs(this.pan.y - p.y) < 0.5;
  }
  /** The Fit button: stop following and fit the view region into the area the panels leave free. */
  resetView() {
    this.setFollow(false);
    this.fitView();
  }
  fitView() {
    this.anchor = { x: 0, y: 0 };
    this.zoom = 1;
    this.pan = this.fittedPan();
    this.requestDraw();
  }

  setInsets(insets) {
    const fitted = this.isFitted();
    this.insets = insets;
    if (fitted && !this.follow) this.fitView(); // keep a fitted view fitted; leave a zoomed one alone
    else this.requestDraw(); // (following, the next draw re-frames the swarm in the new space)
  }

  get scale() {
    const { left, right, top, bottom } = this.insets;
    const w = Math.max(40, this.width - left - right), h = Math.max(40, this.height - top - bottom);
    return Math.min(w / this.world.w, h / this.world.h) * 0.92 * this.zoom;
  }

  /** The canvas angle (radians) that turns the view by `rotation` degrees anticlockwise. */
  get turn() { return (-this.rotation * Math.PI) / 180; }

  /** The point the view turns about: the middle of the area the panels leave free (CSS px). */
  get pivot() {
    const { left, right, top, bottom } = this.insets;
    return [(this.width + left - right) / 2, (this.height + top - bottom) / 2];
  }

  /** Screen point (sx, sy) turned by `a` radians about the pivot, as the canvas turns it. */
  turnPoint(sx, sy, a) {
    if (!a) return [sx, sy];
    const [px, py] = this.pivot, c = Math.cos(a), sn = Math.sin(a), dx = sx - px, dy = sy - py;
    return [px + dx * c - dy * sn, py + dx * sn + dy * c];
  }

  /** Turn the view by `deg` degrees anticlockwise (negative: clockwise), keeping the middle where it is. */
  rotateBy(deg) {
    this.rotation = ((((this.rotation + deg) % 360) + 540) % 360) - 180;
    if (Math.abs(this.rotation) < 1e-9) this.rotation = 0;
    this.requestDraw();
  }

  setRotation(deg) { this.rotation = 0; this.rotateBy(deg); }

  toScreen(x, y) {
    const s = this.scale;
    return this.turnPoint(this.width / 2 + this.pan.x + (x - this.anchor.x) * s, this.height / 2 + this.pan.y - (y - this.anchor.y) * s, this.turn);
  }

  toWorld(sx, sy) {
    const s = this.scale;
    [sx, sy] = this.turnPoint(sx, sy, -this.turn);
    return [this.anchor.x + (sx - this.width / 2 - this.pan.x) / s, this.anchor.y - (sy - this.height / 2 - this.pan.y) / s];
  }

  /** Zoom by `factor`, keeping the world point under (mx, my) (CSS px) still. */
  zoomAt(factor, mx = this.width / 2, my = this.height / 2) {
    this.setFollow(false); // zooming by hand takes over from following
    const [wx, wy] = this.toWorld(mx, my);
    [mx, my] = this.turnPoint(mx, my, -this.turn); // the pan below is in unturned screen space
    this.zoom = Math.min(MAX_ZOOM, Math.max(0.05, this.zoom * factor));
    const s = this.scale;
    this.pan.x = mx - this.width / 2 - (wx - this.anchor.x) * s;
    this.pan.y = my - this.height / 2 + (wy - this.anchor.y) * s;
    this.requestDraw();
  }

  /**
   * A measuring point in world coordinates: a robot (`{ robot }`, wherever it is now: the point is attached to
   * it) or a fixed spot (`{ x, y }`). The frame's offsets are added to its f64 origin, so a robot's place is
   * exact to the f32 offset even at a billion times zoom.
   */
  measurePoint(pt) {
    if (!pt) return null;
    if (pt.robot !== undefined) {
      const f = this.frame;
      if (!f || pt.robot >= f.flags.length) return null;
      return { x: (f.originX ?? 0) + f.xy[2 * pt.robot], y: (f.originY ?? 0) + f.xy[2 * pt.robot + 1], robot: pt.robot };
    }
    return { x: pt.x, y: pt.y };
  }

  /** The measurement as it stands now: both points (the second is the pointer until it is placed), and the distance. */
  measureInfo() {
    const m = this.options.measure;
    if (!m || !m.a) return null;
    const a = this.measurePoint(m.a), b = this.measurePoint(m.b ?? m.hover);
    if (!a || !b) return null;
    const dx = b.x - a.x, dy = b.y - a.y;
    return { a, b, dx, dy, d: Math.hypot(dx, dy), done: Boolean(m.b) };
  }

  /** The part of the world the view shows (the area the panels leave free), in world coordinates. */
  viewRect() {
    const s = this.scale, ox = this.width / 2 + this.pan.x, oy = this.height / 2 + this.pan.y;
    const { left, right, top, bottom } = this.insets;
    return {
      x0: this.anchor.x + (left - ox) / s, x1: this.anchor.x + (this.width - right - ox) / s,
      y1: this.anchor.y - (top - oy) / s, y0: this.anchor.y - (this.height - bottom - oy) / s,
    };
  }

  panBy(dx, dy) {
    this.setFollow(false);
    // A drag is in screen space; the pan is in the unturned view, so turn the drag back first.
    const a = -this.turn, c = Math.cos(a), sn = Math.sin(a);
    this.pan.x += dx * c - dy * sn; this.pan.y += dx * sn + dy * c;
    this.requestDraw();
  }

  centerOn(x, y) {
    this.setFollow(false);
    const s = this.scale, { left, right, top, bottom } = this.insets;
    this.pan.x = (left - right) / 2 - (x - this.anchor.x) * s;
    this.pan.y = (top - bottom) / 2 + (y - this.anchor.y) * s;
    this.requestDraw();
  }

  /**
   * A grid behind everything, so zooming (or following a swarm in) can be seen: with no grid, a view
   * zoomed in 30 million times looks the same as one that is not. One layer of lines per power of ten,
   * each faded in as its lines drift apart (10 px to 50 px), so a zoom shows lines sliding apart and
   * finer ones appearing. The layer whose lines are about 80 px apart or more is labelled with their
   * coordinates, along the top and left edges of the free area.
   */
  drawGrid(ctx, s, ox, oy) {
    const { left, right, top } = this.insets;
    // Turned, the corners of the screen show world outside the unturned rectangle: draw lines over a
    // square one diagonal bigger on every side (G), and leave the edge labels out (they would sit askew).
    const turned = this.rotation !== 0, G = turned ? Math.hypot(this.width, this.height) : 0;
    const W = this.width + G, H = this.height + G;
    ox += G; oy += G; const W0 = W + G, H0 = H + G;
    const xMin = this.anchor.x - ox / s, xMax = this.anchor.x + (W0 - ox) / s;
    const yMax = this.anchor.y + oy / s, yMin = this.anchor.y - (H0 - oy) / s;  // y points up
    const span = Math.max(xMax - xMin, yMax - yMin);
    if (!(span > 0) || !isFinite(span)) { this.gridState = null; return; }
    // Lines closer than 16 steps of the numbers cannot be told apart (or labelled truthfully): leave them out.
    const mag = Math.max(Math.abs(xMin), Math.abs(xMax), Math.abs(yMin), Math.abs(yMax));
    const finest = 16 * ulpOf(mag);
    const eMin = Math.ceil(Math.log10(10 / s)), eMax = Math.floor(Math.log10(span * 2));
    const rgb = this.theme.grid;
    const sx = (x) => ox + (x - this.anchor.x) * s, sy = (y) => oy - (y - this.anchor.y) * s;
    ctx.save();
    ctx.translate(-G, -G);
    ctx.lineWidth = 1;
    // Faint layers: one per power of ten, each fading in as its lines drift apart.
    for (let e = eMax; e >= eMin; e--) {
      const step = 10 ** e, px = step * s;
      const fade = Math.min(1, Math.max(0, (px - 10) / 40));
      if (fade <= 0 || step < finest) continue;
      const k0 = Math.ceil(xMin / step), k1 = Math.floor(xMax / step);
      const j0 = Math.ceil(yMin / step), j1 = Math.floor(yMax / step);
      if (k1 - k0 > 600 || j1 - j0 > 600) continue;
      ctx.strokeStyle = `rgba(${rgb},${(0.12 * fade).toFixed(3)})`;
      ctx.beginPath();
      for (let k = k0; k <= k1; k++) { const x = Math.round(sx(k * step)) + 0.5; ctx.moveTo(x, 0); ctx.lineTo(x, H0); }
      for (let j = j0; j <= j1; j++) { const y = Math.round(sy(j * step)) + 0.5; ctx.moveTo(0, y); ctx.lineTo(W0, y); }
      ctx.stroke();
    }
    // The labelled lines: 1, 2 or 5 times a power of ten, whichever puts them 90 to 225 px apart. They
    // are stronger, and their spacing steps 1, 2, 5, 10, ... as you zoom, so it can be read off.
    const want = 90 / s, pow = 10 ** Math.floor(Math.log10(want)), mant = want / pow;
    const step = (mant <= 1 ? 1 : mant <= 2 ? 2 : mant <= 5 ? 5 : 10) * pow, px = step * s;
    const kx0 = Math.ceil(xMin / step), kx1 = Math.floor(xMax / step);
    const ky0 = Math.ceil(yMin / step), ky1 = Math.floor(yMax / step);
    const labelled = kx1 - kx0 <= 600 && ky1 - ky0 <= 600 && step >= finest;
    if (labelled) {
      ctx.strokeStyle = `rgba(${rgb},0.26)`;
      ctx.beginPath();
      for (let k = kx0; k <= kx1; k++) { const x = Math.round(sx(k * step)) + 0.5; ctx.moveTo(x, 0); ctx.lineTo(x, H0); }
      for (let j = ky0; j <= ky1; j++) { const y = Math.round(sy(j * step)) + 0.5; ctx.moveTo(0, y); ctx.lineTo(W0, y); }
      ctx.stroke();
    }
    // The axes through (0, 0), when in view, a little stronger still.
    ctx.strokeStyle = `rgba(${rgb},0.4)`;
    ctx.beginPath();
    if (xMin <= 0 && xMax >= 0) { const x = Math.round(sx(0)) + 0.5; ctx.moveTo(x, 0); ctx.lineTo(x, H0); }
    if (yMin <= 0 && yMax >= 0) { const y = Math.round(sy(0)) + 0.5; ctx.moveTo(0, y); ctx.lineTo(W0, y); }
    ctx.stroke();
    const decade = Math.floor(Math.log10(step) + 1e-9);
    const text = (v) => {
      if (v === 0) return "0";
      if (decade >= 6 || decade < -15) return v.toExponential(2);
      return v.toFixed(Math.max(0, -decade));
    };
    ctx.font = "11px system-ui, sans-serif";
    const sxL = (x) => sx(x) - G, syL = (y) => sy(y) - G;
    ctx.textBaseline = "alphabetic";
    ctx.fillStyle = `rgba(${rgb},0.9)`;
    ctx.lineJoin = "round"; ctx.lineWidth = 3; ctx.strokeStyle = this.theme.bg;
    const label = (str, x, y) => { ctx.strokeText(str, x, y); ctx.fillText(str, x, y); };
    if (labelled && !turned) {
      ctx.translate(G, G);
      for (let k = kx0; k <= kx1; k++) {
        const x = sxL(k * step), str = text(k * step), w = ctx.measureText(str).width;
        if (x - w / 2 < left + 4 || x + w / 2 > W - right - 4) continue;
        label(str, x - w / 2, top + 16);
      }
      for (let j = ky0; j <= ky1; j++) {
        const y = syL(j * step);
        if (y < top + 30 || y > H - 20) continue;
        label(text(j * step), left + 6, y - 3);
      }
    }
    ctx.restore();
    this.gridState = { decade, spacing: step, px, layers: Math.max(0, eMax - eMin + 1), valid: step >= finest };
  }

  /** Robot radius in CSS px: smaller for big swarms so they stay distinguishable. */
  robotRadius(n) {
    const base = n <= 200 ? 5 : n <= 2000 ? 3 : 1.6;
    const disk = this.options.diskRadius * this.scale;
    return disk >= 3 ? Math.min(disk, HUGE) : Math.min(9, base * Math.sqrt(this.zoom));
  }

  /** The pattern overlay: Pattern Formation's placement while it runs, or Sequential Pattern Formation's once formed. */
  patternOverlay(frame) {
    return frame.pattern.world ? this.formedOverlay(frame) : null;
  }

  /**
   * The pattern's points where they are placed (Pattern Formation: where the robots would put it now,
   * `tolerance` of the pattern's size counts as on a point; Sequential Pattern Formation: exactly where the robots formed it
   * (`frame.pattern.world`, already in the frame's coordinates), and for each robot the point it stands
   * on. Several robots may share a point (n > |P̂|): all of them get the halo.
   */
  formedOverlay(frame) {
    const { xy, flags } = frame, { world: pts, m } = frame.pattern, n = flags.length;
    let span = 0;
    for (let k = 2; k < pts.length; k += 2) span = Math.max(span, Math.hypot(pts[k] - pts[0], pts[k + 1] - pts[1]));
    const tol = (frame.pattern.tolerance ?? 1e-6) * span + 1e-9;
    const slot = new Int32Array(n).fill(-1);
    let reached = 0;
    for (let i = 0; i < n; i++) {
      if ((flags[i] & 3) === STATE_CRASH) continue;
      for (let k = 0; k < m; k++) {
        if (Math.hypot(xy[2 * i] - pts[2 * k], xy[2 * i + 1] - pts[2 * k + 1]) <= tol) { slot[i] = k; reached++; break; }
      }
    }
    return { pts, m, slot, reached, omitted: 0 };
  }

  /** A pre-drawn disc (or ring) of radius r CSS px at pixel density dpr. `mark` adds a fault's glyph to a
   *  disc: "cross" (crashed: a ✕ through it) or "double" (Byzantine: a second outline around it). */
  sprite(fill, r, dpr, { outline = null, ring = 0, mark = null, dashed = false } = {}) {
    const key = `${fill}|${r.toFixed(2)}|${dpr}|${outline}|${ring}|${mark}|${dashed}`;
    let sp = this.sprites.get(key);
    if (sp) return sp;
    const extent = r + (ring ? ring / 2 : mark === "double" ? 3.2 : 1) + 1;
    const size = Math.ceil(2 * extent * dpr);
    const canvas = document.createElement("canvas");
    canvas.width = canvas.height = size;
    const g = canvas.getContext("2d");
    g.scale(dpr, dpr);
    g.beginPath();
    g.arc(size / dpr / 2, size / dpr / 2, r, 0, 2 * Math.PI);
    if (ring) { g.lineWidth = ring; g.strokeStyle = fill; if (dashed) g.setLineDash([3, 3]); g.stroke(); }
    else {
      g.fillStyle = fill; g.fill();
      if (outline) { g.lineWidth = 1; g.strokeStyle = outline; g.stroke(); }
      const c = size / dpr / 2;
      if (mark === "cross" || mark === "bar") {
        const a = r * 0.5;
        g.strokeStyle = this.theme.bg; g.lineWidth = Math.max(1.2, r * 0.3); g.lineCap = "round";
        g.beginPath();
        if (mark === "bar") { g.moveTo(c - a, c); g.lineTo(c + a, c); }
        else { g.moveTo(c - a, c - a); g.lineTo(c + a, c + a); g.moveTo(c + a, c - a); g.lineTo(c - a, c + a); }
        g.stroke();
      } else if (mark === "double") {
        g.strokeStyle = fill; g.lineWidth = 1.3;
        g.beginPath(); g.arc(c, c, r + 2.2, 0, 2 * Math.PI); g.stroke();
      }
    }
    sp = { canvas, half: size / dpr / 2, size: size / dpr };
    if (this.sprites.size > 256) this.sprites.clear();
    this.sprites.set(key, sp);
    return sp;
  }

  /** Index of the robot nearest to screen point (sx, sy) within reach, or -1. */
  pick(sx, sy, reach = 8) {
    const f = this.frame;
    if (!f) return -1;
    [sx, sy] = this.turnPoint(sx, sy, -this.turn);
    const s = this.scale, ox = this.width / 2 + this.pan.x, oy = this.height / 2 + this.pan.y;
    const r = Math.max(reach, this.robotRadius(f.flags.length) + 3);
    let best = -1, bestD = r * r;
    const xy = f.xy;
    const fx = ox + ((f.originX ?? 0) - this.anchor.x) * s, fy = oy - ((f.originY ?? 0) - this.anchor.y) * s;
    for (let i = 0, n = f.flags.length; i < n; i++) {
      const dx = fx + xy[2 * i] * s - sx, dy = fy - xy[2 * i + 1] * s - sy;
      const d = dx * dx + dy * dy;
      if (d < bestD) { bestD = d; best = i; }
    }
    return best;
  }

  draw(ctx = this.ctx, dpr = this.dpr) {
    const t0 = performance.now();
    const frame = this.frame;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = this.theme.bg;
    ctx.fillRect(0, 0, this.width, this.height);
    // A turned view: everything below is drawn turned about the pivot (the next draw resets this).
    if (this.rotation) {
      const [px, py] = this.pivot;
      ctx.translate(px, py); ctx.rotate(this.turn); ctx.translate(-px, -py);
    }

    if (this.follow && frame) this.stepFollow();
    else this.stepViewTarget();
    const s = this.scale;
    const ox = this.width / 2 + this.pan.x;
    const oy = this.height / 2 + this.pan.y;
    const WX = (x) => ox + (x - this.anchor.x) * s;
    const WY = (y) => oy - (y - this.anchor.y) * s;

    if (this.options.grid) this.drawGrid(ctx, s, ox, oy);
    else this.gridState = null;

    // Start area (a drawing guide, not a wall: robots can move past it).
    const o = this.outline;
    if (o) {
      ctx.strokeStyle = this.theme.bounds;
      ctx.lineWidth = 1;
      ctx.setLineDash([5, 5]);
      ctx.beginPath();
      const rot = ((o.rotation ?? 0) * Math.PI) / 180;
      const P = (x, y) => [WX(x * Math.cos(rot) - y * Math.sin(rot)), WY(x * Math.sin(rot) + y * Math.cos(rot))];
      if (o.kind === "rect") {
        const corners = [[-o.w / 2, -o.h / 2], [o.w / 2, -o.h / 2], [o.w / 2, o.h / 2], [-o.w / 2, o.h / 2]].map(([x, y]) => P(x, y));
        corners.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
        ctx.closePath();
      } else if (o.kind === "circle" || o.kind === "ring") {
        ctx.moveTo(WX(o.r), WY(0)); ctx.arc(WX(0), WY(0), o.r * s, 0, 2 * Math.PI);
        if (o.kind === "ring" && o.inner > 0) { ctx.moveTo(WX(o.inner), WY(0)); ctx.arc(WX(0), WY(0), o.inner * s, 0, 2 * Math.PI); }
      } else if (o.kind === "line") {
        ctx.moveTo(...P(-o.length / 2, 0)); ctx.lineTo(...P(o.length / 2, 0));
      } else if (o.kind === "polygon") {
        for (let i = 0; i <= o.sides; i++) {
          const a = Math.PI / 2 + (2 * Math.PI * i) / o.sides;
          const [x, y] = P(o.r * Math.cos(a), o.r * Math.sin(a));
          if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y);
        }
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if (!frame) { this.lastDrawMs = performance.now() - t0; return; }

    const { flags, fault, task, light, target, circle } = frame;
    const xy = this.drawnXY(frame);
    // The frame's numbers are offsets from its origin (see Frame in lcm-core): add the origin
    // here in f64, so a swarm far from (0, 0) and tiny next to that distance stays distinct.
    const fx = ox + ((frame.originX ?? 0) - this.anchor.x) * s, fy = oy - ((frame.originY ?? 0) - this.anchor.y) * s;
    const X = (x) => fx + x * s;
    const Y = (y) => fy - y * s;
    const n = flags.length;
    if (this.colorOf.length !== n) this.colorOf = new Uint8Array(n);
    const colorOf = this.colorOf, counts = this.counts;
    counts.fill(0);
    for (let i = 0; i < n; i++) { const c = colorIndex(flags[i], fault[i], task[i]); colorOf[i] = c; counts[c]++; }
    const r = this.robotRadius(n);
    const V = this.options.visibility;
    const selected = this.selected;
    const sight = this.options.sight?.length === n ? this.options.sight : null;
    const shadows = this.options.shadows && selected >= 0 && sight;
    const actualDisk = this.options.diskRadius * s >= 3;

    // Visibility circles (behind everything); the links replace them when they are shown.
    if (V && n <= LOD.visibility && !this.options.links && V * s < HUGE) {
      ctx.strokeStyle = this.theme.viewDisc;
      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        if ((flags[i] & 3) === STATE_CRASH || flags[i] & TERMINATED) continue;
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]);
        ctx.moveTo(x + V * s, y);
        ctx.arc(x, y, V * s, 0, 2 * Math.PI);
      }
      ctx.stroke();
    }

    if (shadows) {
      const sx = X(xy[2 * selected]), sy = Y(xy[2 * selected + 1]);
      const reach = V == null ? Math.hypot(this.width, this.height) + Math.hypot(sx - this.width / 2, sy - this.height / 2) : V * s;
      const radius = Math.max(0.25, this.options.occlusionRadius * s);
      if (reach < HUGE) {
        ctx.save();
        ctx.fillStyle = this.theme.shadow;
        ctx.globalAlpha = 0.35;
        ctx.beginPath();
        for (let j = 0; j < n; j++) {
          if (j === selected || sight[j] === 0) continue;
          const dx = X(xy[2 * j]) - sx, dy = Y(xy[2 * j + 1]) - sy, d = Math.hypot(dx, dy);
          if (d <= radius || d >= reach) continue;
          const a = Math.atan2(dy, dx), h = Math.asin(radius / d);
          const tangent = Math.sqrt(d * d - radius * radius);
          ctx.moveTo(sx + tangent * Math.cos(a - h), sy + tangent * Math.sin(a - h));
          ctx.arc(sx, sy, reach, a - h, a + h);
          ctx.lineTo(sx + tangent * Math.cos(a + h), sy + tangent * Math.sin(a + h));
          ctx.closePath();
        }
        ctx.fill();
        ctx.restore();
      }
    }
    if (selected >= 0 && sight && (this.options.links || shadows)) {
      ctx.save();
      for (const code of [1, 2]) {
        if (code === 2 && !shadows) continue;
        ctx.strokeStyle = this.theme.view;
        ctx.setLineDash(code === 2 ? [2, 4] : []);
        ctx.beginPath();
        for (let j = 0; j < n; j++) {
          if (j === selected || sight[j] !== code) continue;
          ctx.moveTo(X(xy[2 * selected]), Y(xy[2 * selected + 1]));
          ctx.lineTo(X(xy[2 * j]), Y(xy[2 * j + 1]));
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    // Who sees whom: a line between robots within sight of each other; a link that is
    // nearly at the limit is drawn in orange, since it is the one most at risk of breaking.
    if (this.options.links && V && n <= LOD.links && !this.options.filteredSight) {
      const limit2 = V * V, warn2 = (0.9 * V) * (0.9 * V);
      for (const [style, lo, hi] of [[this.theme.view, 0, warn2], [this.theme.viewLimit, warn2, limit2]]) {
        ctx.strokeStyle = style;
        ctx.beginPath();
        for (let i = 0; i < n; i++) {
          if ((flags[i] & 3) === STATE_CRASH) continue;
          const xi = xy[2 * i], yi = xy[2 * i + 1];
          for (let j = i + 1; j < n; j++) {
            if ((flags[j] & 3) === STATE_CRASH) continue;
            const dx = xy[2 * j] - xi, dy = xy[2 * j + 1] - yi, d2 = dx * dx + dy * dy;
            if (d2 > lo && d2 <= hi) { ctx.moveTo(X(xi), Y(yi)); ctx.lineTo(X(xy[2 * j]), Y(xy[2 * j + 1])); }
          }
        }
        ctx.stroke();
      }
    }

    // Circles the robots computed (SEC and friends).
    if (n <= LOD.circles) {
      // With a robot selected, everyone else's circle fades so its own stands out.
      ctx.strokeStyle = this.selected >= 0 || this.options.walk ? this.theme.circleDim : this.theme.circle;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        const cr = circle[3 * i + 2];
        if (!(cr >= 0) || cr * s > HUGE) continue;
        const cx = X(circle[3 * i]), cy = Y(circle[3 * i + 1]);
        ctx.moveTo(cx + cr * s, cy);
        ctx.arc(cx, cy, cr * s, 0, 2 * Math.PI);
      }
      ctx.stroke();
      ctx.lineWidth = 1;
    }

    // Multiplicity points (several robots on one spot), for algorithms that
    // work with them: one ring of fixed screen size per spot.
    if (this.options.multiplicities && n <= LOD.circles) {
      const seen = new Map();
      for (let i = 0; i < n; i++) {
        const key = `${xy[2 * i]},${xy[2 * i + 1]}`;
        seen.set(key, (seen.get(key) ?? 0) + 1);
      }
      ctx.strokeStyle = this.theme.multiplicity;
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (const [key, count] of seen) {
        if (count < 2) continue;
        const [x, y] = key.split(",").map(Number);
        ctx.moveTo(X(x) + 11, Y(y));
        ctx.arc(X(x), Y(y), 11, 0, 2 * Math.PI);
      }
      ctx.stroke();
      ctx.lineWidth = 1;
    }

    // Pattern Formation: the pattern embedded in the swarm's own frame (centroid, RMS radius), as the
    // robots compute it, and which robots sit on its points or on a parking spot for left-over robots.
    const pat = frame.pattern ? this.patternOverlay(frame) : null;
    this.patternStats = pat ? { reached: pat.reached, omitted: pat.omitted, points: pat.m } : null;
    if (pat) {
      const { pts, m } = pat;
      ctx.save();
      ctx.strokeStyle = PATTERN_COLORS.line; ctx.lineWidth = 2.5; ctx.lineJoin = "round";
      ctx.beginPath();
      for (let k = 0; k < m; k++) {
        const x = X(pts[2 * k]), y = Y(pts[2 * k + 1]);
        if (k) ctx.lineTo(x, y); else ctx.moveTo(x, y);
      }
      if (frame.pattern.closed && m > 2) ctx.closePath();
      ctx.stroke();
      // Pattern points: hollow dark-yellow squares; parking spots: hollow pink diamonds (one path each).
      ctx.lineWidth = 1.6;
      ctx.strokeStyle = PATTERN_COLORS.line;
      ctx.beginPath();
      for (let k = 0; k < m; k++) { const x = X(pts[2 * k]), y = Y(pts[2 * k + 1]); ctx.rect(x - 4, y - 4, 8, 8); }
      ctx.stroke();
      ctx.strokeStyle = PATTERN_COLORS.omitted;
      ctx.beginPath();
      for (let k = m; k < pts.length / 2; k++) {
        const x = X(pts[2 * k]), y = Y(pts[2 * k + 1]);
        ctx.moveTo(x, y - 6); ctx.lineTo(x + 6, y); ctx.lineTo(x, y + 6); ctx.lineTo(x - 6, y); ctx.closePath();
      }
      ctx.stroke();
      ctx.restore();
    }

    // Dashed line from each moving robot to its target, in the robot's colour.
    if (n <= LOD.targets) {
      ctx.setLineDash([2, 3]);
      for (let c = 0; c < COLORS.length; c++) {
        if (!counts[c]) continue;
        ctx.beginPath();
        let any = false;
        for (let i = 0; i < n; i++) {
          if (colorOf[i] !== c || (flags[i] & 3) !== STATE_MOVE || !(target[2 * i] === target[2 * i])) continue;
          ctx.moveTo(X(xy[2 * i]), Y(xy[2 * i + 1]));
          ctx.lineTo(X(target[2 * i]), Y(target[2 * i + 1]));
          any = true;
        }
        if (any) { ctx.strokeStyle = COLORS[c].fill; ctx.globalAlpha = 0.7; ctx.stroke(); ctx.globalAlpha = 1; }
      }
      ctx.setLineDash([]);
    }

    // Motion trails: each robot's recent path, fading out, in its own colour.
    const trail = this.trail;
    if (this.options.trails && trail && trail.n === n && trail.count > 1 && n <= TRAIL_MAX) {
      ctx.save();
      ctx.lineCap = "round"; ctx.lineJoin = "round";
      ctx.lineWidth = Math.max(1.2, Math.min(3, r * 0.9));
      const BANDS = 4, per = Math.ceil((trail.count - 1) / BANDS);
      for (let c = 0; c < COLORS.length; c++) {
        if (!counts[c]) continue;
        ctx.strokeStyle = COLORS[c].fill;
        for (let b = 0; b < BANDS; b++) {
          // Band 0 is the oldest part of every trail, drawn faintest.
          ctx.globalAlpha = 0.07 + 0.11 * b;
          ctx.beginPath();
          for (let i = 0; i < n; i++) {
            if (colorOf[i] !== c) continue;
            const from = b * per, to = Math.min(trail.count - 1, (b + 1) * per);
            for (let k = from; k < to; k++) {
              const s0 = (trail.head - trail.count + k + TRAIL_LEN) % TRAIL_LEN, s1 = (s0 + 1) % TRAIL_LEN;
              const x0 = trail.buf[2 * n * s0 + 2 * i], y0 = trail.buf[2 * n * s0 + 2 * i + 1];
              const x1 = trail.buf[2 * n * s1 + 2 * i], y1 = trail.buf[2 * n * s1 + 2 * i + 1];
              if (x0 === x1 && y0 === y1) continue;
              ctx.moveTo(WX(x0), WY(y0)); ctx.lineTo(WX(x1), WY(y1));
            }
          }
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // Robot bodies, colour by colour: fillRect dots, or stamped sprites.
    const snap = (v) => Math.round(v * dpr) / dpr;
    const outline = actualDisk || n <= LOD.outlines ? this.theme.outline : null;
    if (actualDisk || sight) {
      ctx.save();
      for (let i = 0; i < n; i++) {
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]), c = COLORS[colorOf[i]];
        ctx.globalAlpha = shadows && sight[i] === 2 ? 0.35 : 1;
        if (sight?.[i] !== 3 && r < 64) {
          const sp = this.sprite(c.fill, r, dpr, { outline, mark: r >= 3 ? c.mark : null });
          if (actualDisk) ctx.drawImage(sp.canvas, x - sp.half, y - sp.half, sp.size, sp.size);
          else ctx.drawImage(sp.canvas, snap(x - sp.half), snap(y - sp.half), sp.size, sp.size);
          continue;
        }
        ctx.beginPath();
        ctx.arc(x, y, Math.max(r, 3), 0, 2 * Math.PI);
        if (sight?.[i] === 3) {
          ctx.strokeStyle = c.fill;
          ctx.setLineDash([3, 3]); ctx.stroke(); ctx.setLineDash([]);
        } else {
          ctx.fillStyle = c.fill; ctx.fill();
          ctx.strokeStyle = outline; ctx.stroke();
          if (c.mark) {
            const sp = this.sprite(c.fill, 6, dpr, { mark: c.mark });
            ctx.drawImage(sp.canvas, x - sp.half, y - sp.half, sp.size, sp.size);
          }
        }
      }
      ctx.restore();
      if (actualDisk && n <= LOD.links) {
        ctx.strokeStyle = this.theme.outline; ctx.lineWidth = 2;
        ctx.beginPath();
        for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
          const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]);
          const dx = X(xy[2 * j]) - x, dy = Y(xy[2 * j + 1]) - y;
          if (Math.abs(Math.hypot(dx, dy) - 2 * r) > 0.5) continue;
          const a = Math.atan2(dy, dx);
          ctx.moveTo(x + r * Math.cos(a - 0.18), y + r * Math.sin(a - 0.18));
          ctx.arc(x, y, r, a - 0.18, a + 0.18);
        }
        ctx.stroke();
        ctx.lineWidth = 1;
      }
    } else {
      for (let c = 0; c < COLORS.length; c++) {
        if (!counts[c]) continue;
        if (r < 2) {
          ctx.fillStyle = COLORS[c].fill;
          const d = 2 * r;
          for (let i = 0; i < n; i++) {
            if (colorOf[i] === c) ctx.fillRect(snap(X(xy[2 * i]) - r), snap(Y(xy[2 * i + 1]) - r), d, d);
          }
        } else {
          // A fault's glyph is drawn once the disc is at least 6 px across (smaller, it would only blur it).
          const sp = this.sprite(COLORS[c].fill, r, dpr, { outline, mark: r >= 3 ? COLORS[c].mark ?? null : null });
          for (let i = 0; i < n; i++) {
            if (colorOf[i] === c) ctx.drawImage(sp.canvas, snap(X(xy[2 * i]) - sp.half), snap(Y(xy[2 * i + 1]) - sp.half), sp.size, sp.size);
          }
        }
      }
    }

    // A pause badge stays legible when the robot body is too small for its fault mark.
    if (counts[C.mobility] && r < 3) {
      const badge = this.sprite(COLORS[C.mobility].fill, 3, dpr, { mark: "bar" });
      for (let i = 0; i < n; i++) {
        if (fault[i] !== 5 || sight?.[i] === 3) continue;
        const x = X(xy[2 * i]) + r + 2, y = Y(xy[2 * i + 1]) - r - 2;
        ctx.drawImage(badge.canvas, x - badge.half, y - badge.half, badge.size, badge.size);
      }
    }

    // Pattern Formation: a yellow halo on robots that reached a pattern point, a pink ring on the left-over ones.
    if (pat) {
      ctx.save();
      ctx.lineWidth = 3;
      const ringR = Math.max(r, 3) + 4;
      for (const [color, onPattern] of [[PATTERN_COLORS.reached, true], [PATTERN_COLORS.omitted, false]]) {
        ctx.strokeStyle = color;
        ctx.beginPath();
        for (let i = 0; i < n; i++) {
          const k = pat.slot[i];
          if (k < 0 || (k < pat.m) !== onPattern) continue;
          const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]);
          ctx.moveTo(x + ringR, y); ctx.arc(x, y, ringR, 0, 2 * Math.PI);
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    // Where each moving robot is heading: a small hollow marker in its colour.
    if (n <= PULSE_MAX) {
      ctx.save();
      ctx.lineWidth = 1.5;
      for (let i = 0; i < n; i++) {
        if ((flags[i] & 3) !== STATE_MOVE || !(target[2 * i] === target[2 * i])) continue;
        ctx.strokeStyle = COLORS[colorOf[i]].fill; ctx.globalAlpha = 0.85;
        ctx.beginPath(); ctx.arc(X(target[2 * i]), Y(target[2 * i + 1]), Math.max(2.5, r * 0.8), 0, 2 * Math.PI); ctx.stroke();
      }
      ctx.restore();
    }

    // Decision pulses: a ring that grows and fades when a robot picks a new destination.
    if (this.pulses.size && n <= PULSE_MAX) {
      const now = performance.now();
      ctx.save();
      ctx.strokeStyle = this.theme.accent; ctx.lineWidth = 2;
      for (const [i, t0] of this.pulses) {
        const age = now - t0;
        if (age > PULSE_MS || i >= n) { this.pulses.delete(i); continue; }
        const k = age / PULSE_MS;
        ctx.globalAlpha = 0.75 * (1 - k);
        ctx.beginPath(); ctx.arc(X(xy[2 * i]), Y(xy[2 * i + 1]), Math.max(r, 2) + 3 + 14 * k, 0, 2 * Math.PI); ctx.stroke();
      }
      ctx.restore();
      if (this.pulses.size) this.requestDraw();
    }

    // The swarm has gathered: a soft green halo around it, fading out.
    if (this.halo) {
      const age = performance.now() - this.halo;
      if (age > HALO_MS) this.halo = 0;
      else {
        const k = age / HALO_MS, cx = X(0), cy = Y(0);
        ctx.save();
        ctx.strokeStyle = this.theme.halo; ctx.lineWidth = 3;
        for (const lag of [0, 0.22]) {
          const kk = Math.max(0, k - lag);
          ctx.globalAlpha = 0.6 * (1 - kk);
          ctx.beginPath(); ctx.arc(cx, cy, 12 + 70 * kk, 0, 2 * Math.PI); ctx.stroke();
        }
        ctx.restore();
        this.requestDraw();
      }
    }
    // Luminous-robot lights: a ring in the light's colour.
    if (this.options.showLights || this.options.memory !== "oblivious" && this.options.memory) {
      const dashed = this.options.memory === "fsta";
      ctx.save();
      for (let l = 1; l < LIGHTS.length; l++) {
        ctx.strokeStyle = LIGHTS[l]; ctx.lineWidth = r >= 2 ? 2 : 1;
        if (dashed) ctx.setLineDash([3, 3]);
        const sp = r < 64 ? this.sprite(LIGHTS[l], r + 2.5, dpr, { ring: ctx.lineWidth, dashed }) : null;
        for (let i = 0; i < n; i++) {
          if (light[i] !== l || sight?.[i] === 3) continue;
          const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]);
          ctx.globalAlpha = shadows && sight[i] === 2 ? 0.35 : 1;
          if (sp) ctx.drawImage(sp.canvas, x - sp.half, y - sp.half, sp.size, sp.size);
          else { ctx.beginPath(); ctx.arc(x, y, r + 2.5, 0, 2 * Math.PI); ctx.stroke(); }
        }
      }
      ctx.restore();
    }
    const axes = frame.axes;
    if (axes || this.options.selectedAxes) {
      ctx.save();
      for (let i = 0; i < n; i++) {
        if (i !== selected && (!this.options.showAxes || !axes)) continue;
        if (sight?.[i] === 3) continue;
        const known = i === selected ? this.options.selectedAxes : null;
        const a = axes?.[2 * i] ?? known?.[0], h = axes?.[2 * i + 1] ?? known?.[1];
        if (!Number.isFinite(a)) continue;
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]), l = Math.max(r + 8, 14);
        ctx.strokeStyle = this.theme.text; ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + l * Math.cos(a), y + l * Math.sin(a) * h); ctx.stroke();
        ctx.strokeStyle = this.theme.textMuted; ctx.setLineDash(h < 0 ? [3, 3] : []);
        ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + l * Math.sin(a), y - l * Math.cos(a) * h); ctx.stroke();
        ctx.setLineDash([]);
      }
      ctx.restore();
    }
    if (frame.labels?.length) {
      ctx.save();
      ctx.font = "12px system-ui, sans-serif"; ctx.textAlign = "center";
      ctx.lineWidth = 3; ctx.strokeStyle = this.theme.bg; ctx.fillStyle = this.theme.text;
      const labeled = n <= LOD.outlines ? flags.keys() : [selected, this.hovered];
      for (const i of labeled) {
        const id = frame.labels[i];
        if (id === undefined || id < 0 || sight?.[i] === 3) continue;
        const label = this.options.ids === "homonymous" ? (["A ○", "B □"][id] ?? String(id)) : String(id);
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]) - r - 6;
        ctx.globalAlpha = shadows && sight[i] === 2 ? 0.35 : 1;
        ctx.strokeText(label, x, y); ctx.fillText(label, x, y);
      }
      ctx.restore();
    }
    if (frame.members?.length) {
      ctx.save();
      ctx.lineWidth = 1.5; ctx.strokeStyle = this.theme.accent;
      ctx.beginPath();
      for (const i of frame.members) {
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]), R = Math.max(r, 3) + 5;
        ctx.moveTo(x + R, y); ctx.arc(x, y, R, 0, 2 * Math.PI);
      }
      ctx.stroke();
      ctx.restore();
    }

    // Playing a turn at a time: name the robots, ring the one whose turn it is, and show where the
    // algorithm sends it. While it decides, thin lines show whom it looked at.
    const walk = this.options.walk;
    if (walk && walk.robot < n) {
      const i = walk.robot, rx = X(xy[2 * i]), ry = Y(xy[2 * i + 1]);
      const has = target[2 * i] === target[2 * i];
      const tx = has ? X(target[2 * i]) : rx, ty = has ? Y(target[2 * i + 1]) : ry;
      const accent = this.theme.accent;
      ctx.save();
      // The circle this robot worked out stands out; the other robots' circles are faded (above).
      const cr = circle[3 * i + 2];
      if (cr >= 0 && cr * s < HUGE) {
        ctx.strokeStyle = this.theme.circleStrong; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(X(circle[3 * i]), Y(circle[3 * i + 1]), cr * s, 0, 2 * Math.PI); ctx.stroke();
      }
      if (walk.phase === "decide" && n <= 24) {
        ctx.strokeStyle = this.theme.viewDecide; ctx.lineWidth = 1.3; ctx.setLineDash([3, 4]);
        ctx.beginPath();
        for (let j = 0; j < n; j++) {
          if (j === i || (flags[j] & 3) === STATE_CRASH) continue;
          if (V && Math.hypot(xy[2 * j] - xy[2 * i], xy[2 * j + 1] - xy[2 * i + 1]) > V) continue;
          ctx.moveTo(rx, ry); ctx.lineTo(X(xy[2 * j]), Y(xy[2 * j + 1]));
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }
      if (has) {
        ctx.strokeStyle = accent; ctx.lineWidth = 2.2; ctx.lineCap = "round";
        ctx.beginPath(); ctx.moveTo(rx, ry); ctx.lineTo(tx, ty); ctx.stroke();
        ctx.lineWidth = 3.4;
        ctx.beginPath(); ctx.moveTo(tx - 8, ty - 8); ctx.lineTo(tx + 8, ty + 8); ctx.moveTo(tx + 8, ty - 8); ctx.lineTo(tx - 8, ty + 8); ctx.stroke();
      }
      ctx.strokeStyle = accent; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(rx, ry, Math.max(r, 2) + 6, 0, 2 * Math.PI); ctx.stroke();
      if (n <= 12) {
        ctx.font = "600 13px system-ui, sans-serif"; ctx.lineJoin = "round"; ctx.textBaseline = "alphabetic";
        for (let j = 0; j < n; j++) {
          if ((flags[j] & 3) === STATE_CRASH) continue;
          const label = `R${j}`, lx = X(xy[2 * j]) + Math.max(r, 2) + 6, ly = Y(xy[2 * j + 1]) - Math.max(r, 2) - 6;
          ctx.lineWidth = 4; ctx.strokeStyle = this.theme.bg; ctx.strokeText(label, lx, ly);
          ctx.fillStyle = j === i ? accent : this.theme.text; ctx.fillText(label, lx, ly);
        }
      }
      ctx.restore();
    }

    // The measuring tool: a ruler from one point to another, with the distance written on it.
    const measure = this.options.measure;
    if (measure) {
      const hover = measure.hover && measure.hover.robot !== undefined ? this.measurePoint(measure.hover) : null;
      const info = this.measureInfo();
      ctx.save();
      const color = this.theme.measure;
      const ring = (p) => { ctx.beginPath(); ctx.arc(WX(p.x), WY(p.y), Math.max(r, 2) + 5, 0, 2 * Math.PI); ctx.stroke(); };
      if (hover && !measure.b) { ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.6; ring(hover); ctx.globalAlpha = 1; }
      if (info) {
        const ax = WX(info.a.x), ay = WY(info.a.y), bx = WX(info.b.x), by = WY(info.b.y);
        ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2; ctx.lineCap = "round";
        if (!info.done) ctx.setLineDash([6, 5]);
        ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
        ctx.setLineDash([]);
        const len = Math.hypot(bx - ax, by - ay) || 1, nx = -(by - ay) / len, ny = (bx - ax) / len;
        for (const [px, py] of [[ax, ay], [bx, by]]) {  // ruler ends
          ctx.beginPath(); ctx.moveTo(px - nx * 7, py - ny * 7); ctx.lineTo(px + nx * 7, py + ny * 7); ctx.stroke();
        }
        if (info.a.robot !== undefined) ring(info.a);
        else { ctx.beginPath(); ctx.arc(ax, ay, 3.5, 0, 2 * Math.PI); ctx.fill(); }
        if (info.done && info.b.robot !== undefined) ring(info.b);
        else if (info.done) { ctx.beginPath(); ctx.arc(bx, by, 3.5, 0, 2 * Math.PI); ctx.fill(); }
        // The label, beside the middle of the line.
        const name = (p, fallback) => (p.robot !== undefined ? `R${p.robot}` : fallback);
        const title = `${name(info.a, "A")} → ${info.done ? name(info.b, "B") : "…"}  ${fmtDistance(info.d)}`;
        const detail = `dx ${fmtDistance(Math.abs(info.dx))}   dy ${fmtDistance(Math.abs(info.dy))}`;
        ctx.font = "600 13px system-ui, sans-serif";
        const w1 = ctx.measureText(title).width;
        ctx.font = "11px system-ui, sans-serif";
        const w2 = ctx.measureText(detail).width, bw = Math.max(w1, w2) + 16, bh = 40;
        const { left, top } = this.insets;
        let lx = (ax + bx) / 2 + nx * (bh / 2 + 12) - bw / 2, ly = (ay + by) / 2 + ny * (bh / 2 + 12) - bh / 2;
        lx = Math.min(Math.max(lx, left + 6), this.width - bw - 6); ly = Math.min(Math.max(ly, top + 6), this.height - bh - 6);
        ctx.fillStyle = this.theme.bg; ctx.globalAlpha = 0.94;
        ctx.beginPath(); (ctx.roundRect ? ctx.roundRect(lx, ly, bw, bh, 8) : ctx.rect(lx, ly, bw, bh)); ctx.fill();
        ctx.globalAlpha = 1; ctx.strokeStyle = color; ctx.lineWidth = 1.2; ctx.stroke();
        ctx.fillStyle = color; ctx.font = "600 13px system-ui, sans-serif"; ctx.textBaseline = "alphabetic";
        ctx.fillText(title, lx + 8, ly + 17);
        ctx.fillStyle = this.theme.text; ctx.globalAlpha = 0.75; ctx.font = "11px system-ui, sans-serif";
        ctx.fillText(detail, lx + 8, ly + 33);
      }
      ctx.restore();
    }

    // Unreliable compasses: each robot's own north, a short needle (the true north is straight up).
    const compass = frame.compass;
    if (compass && compass.length === n && n <= 12) {
      // A few robots: a small compass around each. The shaded wedge is where its north may point (true north
      // ± the error), the grey tick is true north, the red needle the north this robot reads now.
      const R = Math.max(r, 3) + 22, phi = ((this.options.compassError ?? 0) * Math.PI) / 180;
      ctx.save();
      ctx.font = "600 9px system-ui, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
      for (let i = 0; i < n; i++) {
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]), a = compass[i];
        ctx.strokeStyle = this.theme.compassRing; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.arc(x, y, R, 0, 2 * Math.PI); ctx.stroke();
        if (phi > 0) {
          ctx.fillStyle = this.theme.compassWedge;
          ctx.beginPath(); ctx.moveTo(x, y); ctx.arc(x, y, R, -Math.PI / 2 - Math.min(phi, Math.PI), -Math.PI / 2 + Math.min(phi, Math.PI)); ctx.closePath(); ctx.fill();
        }
        ctx.strokeStyle = this.theme.compassTick; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(x, y - R + 5); ctx.lineTo(x, y - R - 3); ctx.stroke();
        const tx = x - R * Math.sin(a), ty = y - R * Math.cos(a);
        ctx.strokeStyle = this.theme.compassNeedle; ctx.fillStyle = this.theme.compassNeedle; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(x - (Math.max(r, 2) + 2) * Math.sin(a), y - (Math.max(r, 2) + 2) * Math.cos(a)); ctx.lineTo(tx, ty); ctx.stroke();
        ctx.beginPath(); ctx.arc(tx, ty, 2.5, 0, 2 * Math.PI); ctx.fill();
        ctx.fillText("N", x - (R + 9) * Math.sin(a), y - (R + 9) * Math.cos(a));
      }
      ctx.restore();
    } else if (compass && compass.length === n && n <= 300) {
      ctx.save();
      ctx.strokeStyle = this.theme.compassNeedleDim; ctx.lineWidth = 1.5;
      ctx.beginPath();
      const len = Math.max(r, 2) + 9;
      for (let i = 0; i < n; i++) {
        const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]), a = compass[i];
        ctx.moveTo(x, y); ctx.lineTo(x - len * Math.sin(a), y - len * Math.cos(a));
      }
      ctx.stroke();
      ctx.restore();
    }

    // SSYNC/FSYNC: the robots of the round under way.
    const members = frame.members;
    if (members && members.length < n && n <= LOD.circles && !this.options.adversary) {
      ctx.strokeStyle = this.theme.accent; ctx.lineWidth = 1.5; ctx.globalAlpha = 0.7;
      ctx.beginPath();
      for (const i of members) { const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]); ctx.moveTo(x + Math.max(r, 2) + 4, y); ctx.arc(x, y, Math.max(r, 2) + 4, 0, 2 * Math.PI); }
      ctx.stroke(); ctx.globalAlpha = 1; ctx.lineWidth = 1;
    }

    // Playing the adversary: the robots chosen, where the chosen one would go, and where a click would stop it.
    const adv = this.options.adversary;
    if (adv) {
      const color = this.theme.adversary;
      ctx.save();
      ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 3;
      for (const i of adv.chosen) {
        if (i >= n) continue;
        ctx.beginPath(); ctx.arc(X(xy[2 * i]), Y(xy[2 * i + 1]), Math.max(r, 2) + 7, 0, 2 * Math.PI); ctx.stroke();
      }
      const p = adv.preview;
      if (p && p.robot < n) {
        const ax = X(xy[2 * p.robot]), ay = Y(xy[2 * p.robot + 1]), bx = WX(p.target[0]), by = WY(p.target[1]);
        ctx.lineWidth = 2.2; ctx.setLineDash([7, 5]);
        ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke(); ctx.setLineDash([]);
        ctx.lineWidth = 3.2;
        ctx.beginPath(); ctx.moveTo(bx - 8, by - 8); ctx.lineTo(bx + 8, by + 8); ctx.moveTo(bx + 8, by - 8); ctx.lineTo(bx - 8, by + 8); ctx.stroke();
        const len = Math.hypot(p.target[0] - frame.x(p.robot), p.target[1] - frame.y(p.robot)), delta = adv.nonRigid;
        if (delta && len > delta) {  // the earliest point the adversary may stop it at
          const t = delta / len, dx = bx - ax, dy = by - ay, l = Math.hypot(dx, dy) || 1;
          const mx = ax + t * dx, my = ay + t * dy, nx = -dy / l, ny = dx / l;
          ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(mx - nx * 8, my - ny * 8); ctx.lineTo(mx + nx * 8, my + ny * 8); ctx.stroke();
        }
        if (adv.hover) {
          ctx.beginPath(); ctx.arc(WX(adv.hover[0]), WY(adv.hover[1]), 5, 0, 2 * Math.PI); ctx.fill();
        }
      }
      ctx.restore();
    }

    // The scenario editor: the robot being dragged, where it will land.
    const editor = this.options.editor;
    if (editor?.drag?.to && editor.drag.i < n) {
      const i = editor.drag.i, [tx, ty] = editor.drag.to;
      ctx.save();
      ctx.strokeStyle = this.theme.accent; ctx.setLineDash([4, 4]); ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(X(xy[2 * i]), Y(xy[2 * i + 1])); ctx.lineTo(WX(tx), WY(ty)); ctx.stroke();
      ctx.setLineDash([]); ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.arc(WX(tx), WY(ty), Math.max(r, 3) + 2, 0, 2 * Math.PI); ctx.stroke();
      ctx.restore();
    }
    if (editor && editor.hovered >= 0 && editor.hovered < n && !editor.drag) {
      const i = editor.hovered;
      ctx.strokeStyle = this.theme.accent; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(X(xy[2 * i]), Y(xy[2 * i + 1]), Math.max(r, 2) + 5, 0, 2 * Math.PI); ctx.stroke(); ctx.lineWidth = 1;
    }

    // Robot numbers, when the swarm is small enough to read them and they matter (choosing turns, editing).
    if ((adv || editor) && n <= 40) {
      ctx.save();
      ctx.font = "600 12px system-ui, sans-serif"; ctx.lineJoin = "round"; ctx.textBaseline = "alphabetic";
      for (let j = 0; j < n; j++) {
        const label = `R${j}`, lx = X(xy[2 * j]) + Math.max(r, 2) + 5, ly = Y(xy[2 * j + 1]) - Math.max(r, 2) - 5;
        ctx.lineWidth = 4; ctx.strokeStyle = this.theme.bg; ctx.strokeText(label, lx, ly);
        ctx.fillStyle = adv?.chosen.includes(j) ? this.theme.adversary : this.theme.text; ctx.fillText(label, lx, ly);
      }
      ctx.restore();
    }

    // Hovered and selected robots, drawn in full at any swarm size.
    const mark = (i, ring, strong) => {
      if (i < 0 || i >= n) return;
      const x = X(xy[2 * i]), y = Y(xy[2 * i + 1]);
      ctx.strokeStyle = this.theme.accent;
      if (strong) {
        if (V && V * s < HUGE && !((flags[i] & 3) === STATE_CRASH)) {
          ctx.globalAlpha = 0.35;
          ctx.beginPath(); ctx.arc(x, y, V * s, 0, 2 * Math.PI); ctx.stroke();
          ctx.globalAlpha = 1;
        }
        if (this.options.allowedRegion && V && V * s < HUGE && !((flags[i] & 3) === STATE_CRASH)) {
          // Go-To-Center: the destination must stay inside the disc of radius V/2 around the
          // midpoint with every robot it sees; where the discs overlap is the allowed region.
          const xi = xy[2 * i], yi = xy[2 * i + 1];
          ctx.strokeStyle = this.theme.allowed; ctx.fillStyle = this.theme.allowedFill; ctx.lineWidth = 1;
          for (let j = 0; j < n; j++) {
            if (j === i || (flags[j] & 3) === STATE_CRASH || (sight && sight[j] !== 1)) continue;
            const dx = xy[2 * j] - xi, dy = xy[2 * j + 1] - yi;
            if (dx * dx + dy * dy > V * V) continue;
            ctx.beginPath(); ctx.arc(X(xi + dx / 2), Y(yi + dy / 2), (V / 2) * s, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
            ctx.beginPath(); ctx.arc(X(xy[2 * j]), Y(xy[2 * j + 1]), Math.max(r, 2) + 3, 0, 2 * Math.PI); ctx.stroke();
          }
          ctx.strokeStyle = this.theme.accent;
        }
        const cr = circle[3 * i + 2];
        if (cr >= 0 && cr * s < HUGE) {
          ctx.strokeStyle = this.theme.circleStrong; ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.arc(X(circle[3 * i]), Y(circle[3 * i + 1]), cr * s, 0, 2 * Math.PI); ctx.stroke();
          ctx.strokeStyle = this.theme.accent;
        }
        if (target[2 * i] === target[2 * i]) {
          const tx = X(target[2 * i]), ty = Y(target[2 * i + 1]);
          ctx.setLineDash([4, 4]); ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(tx, ty); ctx.stroke();
          ctx.setLineDash([]);
          if (fault[i] === 5) {
            const a = Math.atan2(ty - y, tx - x);
            const bx = x + r * Math.cos(a), by = y + r * Math.sin(a), dx = 5 * Math.sin(a), dy = 5 * Math.cos(a);
            ctx.strokeStyle = COLORS[C.mobility].fill;
            ctx.beginPath(); ctx.moveTo(bx - dx, by + dy); ctx.lineTo(bx + dx, by - dy); ctx.stroke();
            ctx.strokeStyle = this.theme.accent;
          }
          ctx.beginPath(); ctx.moveTo(tx - 5, ty - 5); ctx.lineTo(tx + 5, ty + 5); ctx.moveTo(tx + 5, ty - 5); ctx.lineTo(tx - 5, ty + 5); ctx.stroke();
        }
      }
      ctx.lineWidth = strong ? 2.5 : 1.5;
      ctx.beginPath(); ctx.arc(x, y, Math.max(r, 2) + ring, 0, 2 * Math.PI); ctx.stroke();
      ctx.lineWidth = 1;
    };
    if (this.hovered !== this.selected) mark(this.hovered, 4, false);
    mark(this.selected, 5, true);

    this.lastDrawMs = performance.now() - t0;
    this.onDraw?.(this);
  }

  /** PNG of the current view with a caption line, for export. */
  async toPngBlob(caption) {
    const scale = Math.max(2, this.dpr);
    const out = document.createElement("canvas");
    out.width = Math.floor(this.width * scale);
    out.height = Math.floor(this.height * scale);
    const ctx = out.getContext("2d", { alpha: false });
    this.draw(ctx, scale);
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillStyle = this.theme.text;
    ctx.globalAlpha = 0.7;
    ctx.fillText(caption, 14, this.height - 14);
    ctx.globalAlpha = 1;
    this.requestDraw(); // the export drew with a different transform
    return new Promise((resolve) => out.toBlob(resolve, "image/png"));
  }
}
