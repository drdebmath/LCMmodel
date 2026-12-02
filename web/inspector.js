/* Robot inspector: a tooltip for the robot under the pointer, and a card
 * with everything the core knows about the selected robot, refreshed while
 * the simulation runs.
 *
 * The card is the shared one (kit/shell.js: createInspector), with its six row groups in the fixed order:
 * identity, position, local view, memory / light / state, next move, why. This file fills them for an LCM
 * robot: the local view is counted and drawn from the frame on screen (who is within its visibility radius,
 * in its own axes when the page knows them), the rest comes from the core (`robot_info`, `explain`). */
import { createInspector } from "./kit/shell.js";
import { COLORS, STATE_NAMES, colorIndex, dotHtml, fmtDistance } from "./renderer.js";

const fmt = (v, d = 3) => (v == null ? "—" : Number(v).toLocaleString(undefined, { maximumFractionDigits: d, minimumFractionDigits: d }));
const point = (p) => (p ? `${fmt(p[0], 2)}, ${fmt(p[1], 2)}` : "—");
const FAULTS = { None: "none", Crash: "crash", Byzantine: "Byzantine", Omission: "omission", Delay: "delay", Mobility: "mobility" };
const INSET_DOTS = 1500;   // the local view draws at most this many of the robots seen
const EXPLAIN_LIMIT = 2000; // the worker asks the core "why" only for swarms up to this size (worker.js)

export function stateLabel(frame, i) {
  const c = COLORS[colorIndex(frame.flags[i], frame.fault[i], frame.task[i])];
  return { key: c.key, label: c.label, fill: c.fill, dot: dotHtml(c), state: STATE_NAMES[frame.flags[i] & 3] };
}

/** What robot `i` perceives in frame `f`: the others within its visibility radius `V` (null: all of them). */
function localView(f, i, V, sight) {
  const xy = f.xy, n = f.flags.length, x = xy[2 * i], y = xy[2 * i + 1];
  const seen = [];
  let nearest = Infinity, farthest = 0;
  for (let j = 0; j < n; j++) {
    if (j === i) continue;
    const d = Math.hypot(xy[2 * j] - x, xy[2 * j + 1] - y);
    if (sight ? sight[j] !== 1 : V != null && d > V) continue;
    seen.push(j);
    if (d < nearest) nearest = d;
    if (d > farthest) farthest = d;
  }
  return { seen, others: n - 1, nearest: seen.length ? nearest : null, farthest };
}

export class Inspector {
  constructor({ card, tip, renderer, client, onCenter }) {
    Object.assign(this, { tip, renderer, client, onCenter });
    this.lastAsk = 0;
    this.info = null;
    this.panel = createInspector(card, {
      noun: "robot",
      onClose: () => this.select(-1),
      onCenter: () => { if (this.info) this.onCenter(this.info.x, this.info.y); },
    });
    this.card = card;
    client.on("robot", ({ id, info }) => {
      if (id !== this.renderer.selected) return;
      this.info = info;
      this.renderer.options.sight = info?.sight ?? null;
      this.renderer.options.selectedAxes = info?.axes ?? null;
      this.renderer.requestDraw();
      this.render();
    });
  }

  /** Pointer moved over the canvas (CSS px relative to the canvas). */
  hover(sx, sy, clientX, clientY) {
    const i = this.renderer.pick(sx, sy);
    if (i !== this.renderer.hovered) { this.renderer.hovered = i; this.renderer.requestDraw(); }
    const f = this.renderer.frame;
    if (i < 0 || !f) { this.tip.hide(); this.renderer.canvas.style.cursor = ""; return; }
    const s = stateLabel(f, i);
    this.tip.show(`<span class="chip">${s.dot}Robot ${i} · ${s.label}</span>`, clientX, clientY);
    this.renderer.canvas.style.cursor = "pointer";
  }

  leave() {
    this.tip.hide();
    if (this.renderer.hovered !== -1) { this.renderer.hovered = -1; this.renderer.requestDraw(); }
  }

  select(i) {
    this.renderer.selected = i;
    this.renderer.options.sight = null;
    this.renderer.options.selectedAxes = null;
    this.renderer.requestDraw();
    this.info = null;
    this.panel.show(i >= 0);
    if (i >= 0) { this.render(); this.client.inspect(i); }
  }

  /** Called on every new frame: keep the card current, a few times a second. */
  refresh(force = false) {
    const i = this.renderer.selected;
    if (i < 0) return;
    const now = performance.now();
    if (force || now - this.lastAsk > 200) { this.lastAsk = now; this.client.inspect(i); }
  }

  render() {
    const i = this.renderer.selected, f = this.renderer.frame, info = this.info, panel = this.panel;
    const here = f && i >= 0 && i < f.flags.length;
    const s = here ? stateLabel(f, i) : null;
    const loading = [["", "Loading…"]];
    // 1. Identity.
    panel.title(`Robot ${i}`, s ? `<span class="chip">${s.dot}${s.label}</span>` : "");
    panel.rows("identity", info ? [["Algorithm", info.algorithm], ...(info.task ? [["Task", info.task]] : []), ...(info.label != null ? [["Label", this.renderer.options.ids === "homonymous" ? ["A", "B"][info.label] : info.label]] : [])] : loading);
    // 2. Position.
    panel.rows("position", info ? [["Position", point([info.x, info.y])], ["Travelled", fmt(info.travelled, 2)]] : loading);
    // 3. Local view: who it perceives now, counted from the frame on screen, and drawn in its own axes.
    const V = this.renderer.options.visibility ?? null;
    const view = here ? localView(f, i, V, info?.sight) : null;
    panel.rows("view", view ? [
      ["Sees", view.others === 0 ? "no other robot" : view.seen.length === view.others ? `all ${view.others.toLocaleString()} others` : `${view.seen.length.toLocaleString()} of ${view.others.toLocaleString()} others`],
      ["Visibility", V == null ? "unlimited" : `radius ${fmtDistance(V)}`],
      ["Nearest", view.nearest == null ? "—" : fmt(view.nearest, 2)],
    ] : loading);
    if (view) this.drawView(f, i, view, V, info);
    // 4. Memory, light and state.
    panel.rows("memory", info ? [
      ["Phase", info.state + (info.frozen ? " · frozen" : "") + (info.terminated ? " · terminated" : "")],
      ["Memory", { fsta: "FSTA · own colour only", fcom: "FCOM · cannot see its own light", lights: "Lights · all visible colours" }[this.renderer.options.memory] ?? "none (oblivious)"],
      ["Light", info.color == null ? info.light ?? "—" : `Colour ${info.color + 1}`],
      ["Fault", info.fault === "Mobility" ? info.mobility_blocked ? "mobility · immobilized" : "mobility · recovered" : FAULTS[info.fault] ?? info.fault],
    ] : loading);
    // 5. Next move (drawn on the canvas as the dashed line to the target).
    panel.rows("next", info ? [
      ["Target", point(info.target)],
      ["To target", info.target ? fmt(Math.hypot(info.target[0] - info.x, info.target[1] - info.y), 3) : "—"],
      ["Speed", fmt(info.speed, 2)],
      ...(info.circle ? [["Circle", `(${fmt(info.circle[0], 1)}, ${fmt(info.circle[1], 1)}) r ${fmt(info.circle[2], 1)}`]] : []),
    ] : loading);
    // 6. Why: the algorithm's own account of this robot's next Compute, in the core's words.
    const many = f && f.flags.length > EXPLAIN_LIMIT;
    panel.why(info?.why ?? null, "If it looked now", !info ? "Loading…"
      : many ? `Not worked out for swarms of more than ${EXPLAIN_LIMIT.toLocaleString()} robots.`
        : "This algorithm gives no account of its choice.");
  }

  /** The local view: the robots it sees around it (itself in the middle), its visibility disc, and the way
   *  to its target. Drawn in its own axes when the page knows them: under the global axes they are the
   *  world's, and with a compass its north (the north it reads) points up. */
  drawView(f, i, view, V, info) {
    const canvas = this.panel.inset, theme = this.renderer.theme;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const xy = f.xy, x0 = xy[2 * i], y0 = xy[2 * i + 1];
    const axes = this.renderer.options.frames ?? "global";
    const a = axes === "compass" && f.compass?.length === f.flags.length ? f.compass[i] : null; // its north, turned from true north
    const angle = a == null ? info?.axes?.[0] ?? 0 : -a, hand = info?.axes?.[1] ?? 1;
    const cos = Math.cos(angle), sin = Math.sin(angle);
    const own = (dx, dy) => [cos * dx - sin * hand * dy, sin * dx + cos * hand * dy];
    const pad = 9, cx = w / 2, cy = h / 2;
    // Scale: the visibility disc fills the height when there is one; otherwise everything seen fits the box.
    let k;
    if (V != null) k = (h / 2 - pad) / V;
    else {
      let ex = 0, ey = 0;
      for (const j of view.seen) { const [px, py] = own(xy[2 * j] - x0, xy[2 * j + 1] - y0); ex = Math.max(ex, Math.abs(px)); ey = Math.max(ey, Math.abs(py)); }
      k = Math.min((w / 2 - pad) / (ex || 1), (h / 2 - pad) / (ey || 1));
    }
    const SX = (px) => cx + px * k, SY = (py) => cy - py * k;

    // Its axes, faint, with its north marked; under a compass, a tick for the true north too.
    ctx.strokeStyle = theme.compassRing; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(0, cy + 0.5); ctx.lineTo(w, cy + 0.5); ctx.moveTo(cx + 0.5, 0); ctx.lineTo(cx + 0.5, h); ctx.stroke();
    if (V != null) {
      ctx.fillStyle = theme.viewDisc; ctx.strokeStyle = theme.view;
      ctx.beginPath(); ctx.arc(cx, cy, V * k, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    }
    if (a != null) {
      const R = h / 2 - 3; // true north, seen from its axes, is turned back by a
      ctx.strokeStyle = theme.compassTick; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(cx + (R - 6) * Math.sin(a), cy - (R - 6) * Math.cos(a)); ctx.lineTo(cx + R * Math.sin(a), cy - R * Math.cos(a)); ctx.stroke();
    }
    // The way to its target.
    if (info?.target) {
      const [tx, ty] = own(info.target[0] - (f.originX + x0), info.target[1] - (f.originY + y0));
      ctx.save();
      ctx.strokeStyle = theme.accent; ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(SX(tx), SY(ty)); ctx.stroke();
      ctx.restore();
    }
    // The robots it sees, in their state colours (a sample of them in a very large swarm).
    const step = Math.max(1, Math.ceil(view.seen.length / INSET_DOTS));
    const r = view.seen.length > 400 ? 1.5 : 2.5;
    for (let q = 0; q < view.seen.length; q += step) {
      const j = view.seen[q];
      const [px, py] = own(xy[2 * j] - x0, xy[2 * j + 1] - y0);
      ctx.fillStyle = COLORS[colorIndex(f.flags[j], f.fault[j], f.task[j])].fill;
      ctx.beginPath(); ctx.arc(SX(px), SY(py), r, 0, 2 * Math.PI); ctx.fill();
    }
    // Itself, in the middle.
    ctx.fillStyle = COLORS[colorIndex(f.flags[i], f.fault[i], f.task[i])].fill;
    ctx.beginPath(); ctx.arc(cx, cy, 3.5, 0, 2 * Math.PI); ctx.fill();
    ctx.strokeStyle = theme.accent; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(cx, cy, 6, 0, 2 * Math.PI); ctx.stroke();

    this.panel.caption(a != null ? "In its own axes: the north it reads is up; the tick is true north."
      : info?.axes ? "In the private axes from its last Look." : axes === "global" ? "In its own axes, which are the global ones: north is up."
        : "Around the robot, in the world's axes: its own are turned anew at each look.");
  }
}
