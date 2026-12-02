/* The LCM simulator's settings, defined once. The panel is built from this list by the shared kit
 * (web/kit/settings-kit.js), `readConfig()` turns it into the core's SimConfig (docs/core-schema.md §2)
 * and the page's links are written from it (web/embed.js), so adding a setting is one entry here.
 *
 * This file is LCM's own: the list, the start patterns, and the rules that tie one setting to another. */
import { ADVANCED_VARIANTS } from "./menu.js";
import { ARRANGEMENTS, ARRANGEMENT_LABELS, DISTRIBUTION_LABELS, PATTERNS, describeStart, distributionsFor, naturalDistribution, parseCoordinates } from "./start.js";
import { buildSettings as buildPanel, readConfig as readValues } from "./kit/settings-kit.js";

/** The settings panel's tabs: what the run starts from; what a robot can do, see and remember; when robots act. */
export const TABS = [["setup", "Setup"], ["model", "Model"], ["timing", "Timing"]];
// The groups are the Mobility Matters assumption axes, in the order and with the ids every simulator of the
// family uses (start, topology, movement, frames, visibility, memory, faults, scheduler); an axis with no
// setting here (topology: the plane) is left out.
export const GROUPS = [
  // Shown only while "Advanced gathering" is the algorithm, above the tabs: its variant and what it fixes.
  { id: "algorithm", label: "Advanced gathering", open: true, showIf: (v) => v.family === "advanced",
    className: "algo-group", slot: { id: "algo_card", className: "algo-card" } },
  { id: "start", label: "Start & seed", open: true, tab: "setup", describe: (v) => describeStart(v, customResult.points.length) },
  { id: "movement", label: "Movement", open: true, tab: "model" },
  { id: "frames", label: "Frames & orientation", open: true, tab: "model" },
  { id: "visibility", label: "Visibility & communication", open: true, tab: "model" },
  { id: "memory", label: "Memory & lights", open: true, tab: "model" },
  { id: "faults", label: "Faults", open: true, tab: "model" },
  { id: "scheduler", label: "Scheduler", open: true, tab: "timing", describe: (v) => describeTiming(v), summaryId: "timing-summary" },
];

const SHAPES = ["square", "rectangle", "circle", "polygon", "line"];
const ROTATABLE = ["square", "rectangle", "line", "polygon", "clusters"];
const SIZE_LABEL = { square: "Side length", rectangle: "Width", circle: "Diameter", polygon: "Diameter", line: "Length", clusters: "Distance between groups" };

// kind: "range" (slider + number), "log" (log-scale slider + number), "switch",
// "select" (options: a list, or a function of the values), "number", "text" (edited in its own window),
// "line" (one line of text, typed in place), "fixed" (an assumption this simulator does not vary).
// `key` is the SimConfig field unless `local`; `label` may be a function of the
// values; `note` is a line under the control; `showIf` hides a setting that
// does not apply; `enabledBy` greys it out; `more` puts it under "More options"
// (a function of the values, or true). The order of this list is the order links are written and read in
// (web/embed.js): keep it, and move a setting between groups by its `group` only.
export { ADVANCED_VARIANTS }; // defined with the menu (menu.js)

export const SETTINGS = [
  { key: "variant", group: "algorithm", label: "Variant", kind: "select", value: "CompassGathering", local: true,
    options: ADVANCED_VARIANTS,
    hint: "Which advanced gathering algorithm runs. Settings it fixes are locked below, with the reason." },
  { key: "num_of_robots", group: "start", label: "Robots", kind: "log", min: 1, max: 10000, value: 500,
    enabledBy: (v) => v.pattern !== "custom" && robotLock === null,
    hint: "Number of robots. With your own positions it is the number of positions." },
  { key: "random_seed", group: "start", label: "Random seed", kind: "number", min: 0, max: 4294967295, value: 12345, dice: "Random seed",
    hint: "Same seed and settings give the same run, every time, on every machine." },

  { key: "open_world", group: "start", label: "Open world", kind: "switch", value: true, local: true,
    note: (v) => (v.open_world ? "No border: robots can start anywhere." : "The original world box (robots can still move out of it)."),
    hint: "On: no world box, robots start wherever the pattern puts them. Off: the original 600 × 600 world, as in the original simulator." },
  { key: "pattern", group: "start", label: "Pattern", kind: "select", value: "cloud", local: true,
    options: (v) => PATTERNS.filter(([k]) => k !== "box" || !v.open_world),
    hint: "What shape the robots start in." },
  { key: "arrangement", group: "start", label: "Arrangement", kind: "select", value: "filled", local: true,
    options: (v) => (ARRANGEMENTS[v.pattern] ?? []).map((k) => [k, ARRANGEMENT_LABELS[k]]),
    showIf: (v) => (ARRANGEMENTS[v.pattern] ?? []).length > 1,
    hint: "Inside the shape, only on its edge, or (circles) in a ring with a hole." },
  { key: "distribution", group: "start", label: "Distribution", kind: "select", value: "gaussian", local: true,
    options: (v) => distributionsFor(v.pattern, v.arrangement).map((k) => [k, DISTRIBUTION_LABELS[k]]),
    showIf: (v) => distributionsFor(v.pattern, v.arrangement).length > 1,
    hint: "How the robots are spaced: at random, evenly, evenly with a little randomness, or bunched toward the middle." },
  { key: "size", group: "start", label: (v) => SIZE_LABEL[v.pattern] ?? "Size", kind: "range", min: 20, max: 3000, step: 10, value: 600, local: true,
    showIf: (v) => SHAPES.includes(v.pattern) || v.pattern === "clusters", more: (v) => v.pattern === "clusters",
    hint: "In world units. For a polygon: corner to corner. For groups: the diameter of the circle their centres sit on." },
  { key: "sides", group: "start", label: "Sides", kind: "range", min: 3, max: 12, step: 1, value: 6, local: true,
    showIf: (v) => v.pattern === "polygon" },
  { key: "clusters", group: "start", label: "Number of groups", kind: "range", min: 1, max: 50, step: 1, value: 4, local: true,
    showIf: (v) => v.pattern === "clusters" },
  { key: "spread", group: "start", label: (v) => (v.pattern === "cloud" ? "How spread out" : v.pattern === "clusters" ? "Group size" : "How bunched"), kind: "range", min: 5, max: 1000, step: 5, value: 150, local: true,
    showIf: (v) => v.pattern === "cloud" || v.pattern === "clusters" || (SHAPES.includes(v.pattern) && v.distribution === "gaussian"),
    more: (v) => v.pattern !== "cloud",
    hint: "Standard deviation σ of the bunching: about 86 % of robots end up within 2σ of the centre, 99 % within 3σ. Smaller is tighter. (Groups placed at random: their radius.)" },
  { key: "aspect", group: "start", label: "Height / width", kind: "range", min: 0.1, max: 3, step: 0.05, value: 0.5, local: true,
    showIf: (v) => v.pattern === "rectangle", more: true },
  { key: "inner", group: "start", label: "Hole size", kind: "range", min: 0, max: 0.95, step: 0.05, value: 0.6, local: true,
    showIf: (v) => v.pattern === "circle" && v.arrangement === "ring", more: true, hint: "Width of the hole as a fraction of the circle's." },
  { key: "jitter", group: "start", label: "Messiness", kind: "range", min: 0, max: 1, step: 0.05, value: 0.3, local: true,
    showIf: (v) => v.distribution === "jittered" && SHAPES.includes(v.pattern), more: true,
    hint: "How far each robot is moved from its even spot: 0 = exactly even, 1 = up to half the gap to its neighbour." },
  { key: "rotation", group: "start", label: "Rotation °", kind: "range", min: 0, max: 360, step: 5, value: 0, local: true,
    showIf: (v) => ROTATABLE.includes(v.pattern), more: true },
  { key: "width_bound", group: "start", label: "World width", kind: "range", min: 50, max: 1000, step: 10, value: 600,
    showIf: (v) => !v.open_world, more: (v) => v.pattern !== "box",
    hint: "Size of the world box; with the original pattern robots start at random inside it." },
  { key: "height_bound", group: "start", label: "World height", kind: "range", min: 50, max: 1000, step: 10, value: 600,
    showIf: (v) => !v.open_world, more: (v) => v.pattern !== "box" },
  { key: "multiplicities", group: "start", label: "Stacked points", kind: "range", min: 0, max: 50, step: 1, value: 0, more: true,
    hint: "Start with this many spots where several robots stand on top of each other (multiplicities), made from the start above. 0: none." },
  { key: "multiplicity_size", group: "start", parent: "multiplicities", label: "Robots per stacked point", kind: "range", min: 0, max: 200, step: 1, value: 0, more: true,
    showIf: (v) => v.multiplicities > 0,
    hint: "At least 2. 0 lets the simulator choose: a third of the robots for one stacked point, up to 4 each for several." },
  { key: "custom", group: "start", label: "Positions", kind: "text", local: true,
    value: "# One robot per line: x, y\n-100, -100\n100, -100\n100, 100\n-100, 100",
    showIf: (v) => v.pattern === "custom",
    dialog: {
      id: "coords", title: "Custom coordinates", label: "Coordinates",
      help: `One robot per line as <code>x, y</code> (comma, space, tab or <code>;</code>). Lines starting with <code>#</code> are ignored.
      You can also paste the simulator's CSV export, or JSON <code>[[x, y], …]</code>. The run updates as you type.`,
    },
    status: (v) => (v.pattern === "custom" ? customStatus() : null) },

  { key: "body_model", group: "movement", label: "Body", kind: "select", value: "point",
    options: [["point", "Point"], ["fat", "Disk"]],
    hint: "Disks block sight and stop before contact. Start with at least two radii between robot centres." },
  { key: "body_radius", group: "movement", parent: "body_model", label: "Disk radius", kind: "range", min: 0.5, max: 20, step: 0.5, value: 5, local: true,
    showIf: (v) => v.body_model === "fat" },
  { key: "robot_speeds", group: "movement", label: "Speed", kind: "range", min: 0.1, max: 10, step: 0.1, value: 1,
    hint: "Distance a robot covers per unit of simulated time." },
  { key: "rigid_movement", group: "movement", label: "Rigid movement", kind: "switch", value: true,
    hint: "Rigid: a robot always reaches its target. Off: with δ > 0 robots can be stopped on the way." },
  { key: "delta", group: "movement", parent: "rigid_movement", label: "Minimum move δ", kind: "range", min: 0, max: 500, step: 1, value: 0,
    showIf: (v) => !v.rigid_movement,
    hint: "A robot is never stopped before it has covered δ. 0: robots always arrive." },
  { key: "stop_policy", group: "movement", parent: "rigid_movement", label: "Where it stops", kind: "select", value: "random",
    options: [["delta", "Right after δ"], ["random", "Anywhere after δ, at random"], ["fraction", "After a fraction of the way"]],
    showIf: (v) => !v.rigid_movement && v.delta > 0,
    hint: "Who decides where a stopped robot ends up: the worst case (just δ), a random point, or a fixed fraction of its way." },
  { key: "stop_fraction", group: "movement", parent: "rigid_movement", label: "Fraction of the way", kind: "range", min: 0.05, max: 1, step: 0.05, value: 0.5,
    showIf: (v) => !v.rigid_movement && v.delta > 0 && v.stop_policy === "fraction",
    hint: "How far along its way a stopped robot gets (never less than δ)." },
  { key: "unlimited_visibility", group: "visibility", label: "Unlimited visibility", kind: "switch", value: true, local: true,
    hint: "Sight has no distance limit. Robots can still block the view." },
  { key: "visibility_radius", group: "visibility", parent: "unlimited_visibility", label: "Radius", kind: "range", min: 10, max: 1000, step: 10, value: 150,
    showIf: (v) => !v.unlimited_visibility, hint: "How far a robot can see." },
  { key: "obstructed_visibility", group: "visibility", label: "Robots block the view", kind: "switch", value: false,
    showIf: (v) => v.body_model !== "fat",
    hint: "A robot does not see robots hidden behind another one (obstructed visibility)." },
  { key: "robot_radius", group: "visibility", parent: "obstructed_visibility", label: "Robot radius", kind: "range", min: 0, max: 20, step: 0.5, value: 0,
    showIf: (v) => v.obstructed_visibility && v.body_model === "point",
    hint: "Robots block the view as discs of this radius. 0: points, which block only robots exactly in line behind them." },
  { key: "view_model", group: "visibility", label: "View", kind: "select", value: "full", local: true,
    options: [["full", "Full view"], ["points_defected", "Drop nearest occupied points"], ["distance_defected", "Drop farthest"], ["adversarial_defected", "Drop a seeded subset"]] },
  { key: "max_dropped", group: "visibility", parent: "view_model", label: (v) => v.view_model === "points_defected" ? "Maximum points to drop" : "Maximum robots to drop", kind: "number", min: 0, max: 10000, value: 1, local: true,
    showIf: (v) => v.view_model !== "full", hint: "The maximum removed from each Look. Robots at the observer’s own point always stay." },
  { key: "k_seen", group: "visibility", parent: "view_model", label: "Minimum neighbours kept", kind: "number", min: 1, max: 100000, value: 1, local: true,
    showIf: (v) => v.view_model !== "full", hint: "How many visible neighbours to retain if available. The nearest-point model counts distinct points and disables multiplicity detection." },
  { key: "multiplicity", group: "visibility", label: "Multiplicity detection", kind: "select", value: "weak",
    options: [["none", "None: a shared point looks like any other"], ["local", "Local: only whether its own point is shared"], ["weak", "Weak: one robot, or more than one"], ["strong", "Strong: how many robots"]],
    showIf: (v) => v.view_model !== "points_defected",
    hint: "What a robot can tell about a point several robots share." },
  { key: "frames", group: "frames", label: "Robots' axes", kind: "select", value: "global",
    options: [["global", "Shared: everyone uses the global axes"], ["rotated", "Own axes, turned and scaled at each look"],
      ["disoriented", "Disoriented: own axes, unit and handedness"], ["one_axis", "Shared +X, private scale and handedness"], ["compass", "Unreliable compass"]],
    hint: "What a robot knows about directions." },
  { key: "one_axis_static", group: "frames", parent: "frames", label: "Fixed one-axis frames", kind: "switch", value: true,
    showIf: (v) => v.frames === "one_axis",
    hint: "On: each robot keeps its own scale and handedness. Off: it draws both again at each Look." },
  { key: "compass_error", group: "frames", parent: "frames", label: "Compass error °", kind: "range", min: 0, max: 180, step: 1, value: 0,
    showIf: (v) => v.frames === "compass",
    hint: "The most a robot's north can be off the true north, either way." },
  { key: "compass_static", group: "frames", parent: "frames", label: "Fixed compass", kind: "switch", value: true,
    showIf: (v) => v.frames === "compass",
    hint: "On: each robot keeps one error for the whole run. Off: a new error at every look." },
  { key: "memory_model", group: "memory", label: "Memory", kind: "select", value: "oblivious",
    options: [["oblivious", "Oblivious"], ["fsta", "FSTA: own colour only"], ["fcom", "FCOM: others’ colours only"], ["lights", "Lights: all visible colours"]],
    hint: "A persistent colour can be set by Compute when the algorithm uses this feature." },
  { key: "light_palette_size", group: "memory", parent: "memory_model", label: "Palette size", kind: "number", min: 1, max: 8, value: 3,
    showIf: (v) => v.memory_model !== "oblivious" },
  { key: "ids", group: "memory", label: "Robot labels", kind: "select", value: "anonymous",
    options: [["anonymous", "Anonymous"], ["homonymous", "Homonymous: repeating A and B"], ["unique", "Unique"]] },
  { key: "num_of_faults", group: "faults", label: "Faulty robots", kind: "range", min: 0, max: 1000, step: 1, value: 0,
    hint: "How many robots, chosen at random, have a fault." },
  { key: "fault_type", group: "faults", parent: "num_of_faults", label: "Fault type", kind: "select", value: "crash",
    showIf: (v) => v.num_of_faults > 0,
    options: [["crash", "Crash: stops for good"], ["byzantine", "Byzantine: moves erratically"],
      ["omission", "Omission: skips half its moves"], ["delay", "Delay: 40 % speed"], ["mobility", "Mobility: computes but cannot move"], ["mixed", "Mixed: crash, Byzantine, omission and delay"]] },
  { key: "mobility_fault_until", group: "faults", parent: "fault_type", label: "Recovery time", kind: "number", min: 0, max: 1000000, step: 0.1, value: 0, local: true,
    showIf: (v) => v.num_of_faults > 0 && v.fault_type === "mobility",
    hint: "Simulation time at which movement resumes. 0 gives a permanent mobility fault." },
  { key: "scheduler", group: "scheduler", label: "Scheduler", kind: "select", value: "async",
    options: [["async", "Async: robots act whenever they wake"], ["sequential", "Sequential: one robot at a time"],
      ["ssync", "SSYNC: rounds, some robots at once"], ["fsync", "FSYNC: rounds, every robot at once"],
      ["kasync", "k-ASYNC: async, bounded overlap"]],
    hint: "When robots act: on their own clocks, one at a time, or in rounds." },
  { key: "k_async", group: "scheduler", parent: "scheduler", label: "k (Looks per cycle)", kind: "range", min: 1, max: 20, step: 1, value: 1,
    showIf: (v) => v.scheduler === "kasync",
    hint: "k-ASYNC: while one robot is in a cycle, no other robot starts more than k Looks. A Look that would is put off until a cycle ends." },
  { key: "ssync_policy", group: "scheduler", parent: "scheduler", label: "Round selection", kind: "select", value: "random",
    options: [["random", "Random subsets"], ["round_robin", "Round-robin singletons"], ["adversarial", "Adversarial: defer robots to the fairness bound"]],
    showIf: (v) => v.scheduler === "ssync" },
  { key: "ssync_probability", group: "scheduler", parent: "scheduler", label: "Chance to be active", kind: "range", min: 0.05, max: 1, step: 0.05, value: 0.5,
    showIf: (v) => v.scheduler === "ssync" && v.ssync_policy === "random",
    hint: "SSYNC: each robot still moving is active in a round with this chance. A round with nobody drawn activates one robot at random." },
  { key: "ssync_fairness", group: "scheduler", parent: "scheduler", label: "Fairness bound", kind: "range", min: 1, max: 50, step: 1, value: 4,
    showIf: (v) => v.scheduler === "ssync" && v.ssync_policy !== "round_robin",
    hint: "SSYNC: a robot left out of this many rounds in a row is active in the next one, so every robot gets to act." },
  { key: "activation_order", group: "scheduler", parent: "scheduler", label: "Turn order", kind: "select", value: "round_robin",
    options: [["round_robin", "Round-robin: 0, 1, 2, …"], ["random", "Random: reshuffled every epoch"]],
    showIf: (v) => v.scheduler === "sequential",
    hint: "Who goes next within each epoch." },
  { key: "turn_gap", group: "scheduler", parent: "scheduler", label: "Pause between turns", kind: "select", value: "random",
    options: [["random", "Random (rate λ)"], ["none", "None"]],
    showIf: (v) => v.scheduler !== "async" && v.scheduler !== "kasync",
    hint: "Simulated time between one turn (or round) ending and the next one starting. None: at once." },
  { key: "schedule_text", group: "scheduler", parent: "scheduler", label: (v) => (v.scheduler === "ssync" ? "Rounds" : "Turns"), kind: "line", value: "", local: true, placeholder: "empty: none",
    showIf: (v) => v.scheduler === "sequential" || v.scheduler === "ssync", more: true,
    hint: "An explicit schedule instead of the order above. Sequential: robots in turn order, e.g. 0, 2, 1 (add @0.5 to stop a robot halfway: non-rigid with δ). SSYNC: the robots of each round, rounds separated by |, e.g. 0 1 | 2 3. Empty: the scheduler's own order. Playing the adversary (toolbar) writes one for you." },
  { key: "schedule_repeat", group: "scheduler", parent: "scheduler", label: "After the list", kind: "select", value: "repeat", local: true,
    options: (v) => [["repeat", "Play it again"], ["round_robin", v.scheduler === "ssync" ? "Use round selection" : "Round-robin"]],
    showIf: (v) => (v.scheduler === "sequential" || v.scheduler === "ssync") && v.schedule_text.trim() !== "", more: true,
    hint: "What follows the end of the list. Playing it again needs every robot in it, to stay fair." },
  { key: "max_turns", group: "scheduler", parent: "scheduler", label: "Turn limit", kind: "number", min: 0, max: 1000000000, value: 0,
    showIf: (v) => v.scheduler === "sequential",
    hint: "Stop after this many turns (one robot's whole Look, Compute and Move each). 0: no limit." },
  { key: "max_rounds", group: "scheduler", parent: "scheduler", label: "Round limit", kind: "number", min: 0, max: 1000000000, value: 0,
    showIf: (v) => v.scheduler === "ssync" || v.scheduler === "fsync",
    hint: "Stop after this many rounds. 0: no limit." },
  { key: "lambda_rate", group: "scheduler", label: "Activation rate λ", kind: "range", min: 0.1, max: 20, step: 0.1, value: 5,
    showIf: (v) => v.scheduler === "async" || v.scheduler === "kasync" || v.turn_gap === "random",
    note: (v) => `On average every ${+(1 / v.lambda_rate).toFixed(2)} time units`,
    hint: "Async: robots wake up after exponential delays with this rate (mean 1/λ). Sequential: the random pause between turns has this rate." },
  { key: "sampling_rate", group: "scheduler", label: "Sampling interval", kind: "range", min: 0.05, max: 1, step: 0.05, value: 0.1, more: true,
    hint: "Period of the scheduler's Visualize tick (kept for parity with the original)." },
  { key: "threshold_precision", group: "scheduler", label: "Precision (10⁻ᵖ)", kind: "range", min: 2, max: 15, step: 1, value: 5,
    note: (v) => `ε = ${Math.pow(10, -v.threshold_precision).toFixed(v.threshold_precision)} world units`,
    hint: "ε = 10^-p: moves shorter than ε count as arrived; robots within ε count as gathered." },
];

/** The whole panel as the kit takes it. */
export const SCHEMA = { SETTINGS, GROUPS, TABS };
const byKey = Object.fromEntries(SETTINGS.map((s) => [s.key, s]));

/** One sentence on how the robots are timed with these settings (under the Scheduler group). */
export function describeTiming(v) {
  const unit = v.scheduler === "sequential" ? "turn" : "round";
  const pause = v.turn_gap === "none" ? `the next ${unit} starts at once` : `a random pause before each ${unit}`;
  const turnLimit = v.max_turns > 0 ? `; stops after ${v.max_turns.toLocaleString()} turns` : "";
  const roundLimit = v.max_rounds > 0 ? `; stops after ${v.max_rounds.toLocaleString()} rounds` : "";
  const listed = v.schedule_text?.trim() ? ", following your list of turns" : "";
  switch (v.scheduler) {
    case "sequential":
      return `One robot at a time${listed || (v.activation_order === "random" ? ", in a new random order each epoch" : ", in the order 0, 1, 2, …")}; ${pause}${turnLimit}.`;
    case "ssync":
      if (listed) return `Explicit rounds; ${pause}${roundLimit}.`;
      if (v.ssync_policy === "round_robin") return `One robot per round in index order; ${pause}${roundLimit}.`;
      if (v.ssync_policy === "adversarial") return `Adversarial subsets, at most ${v.ssync_fairness} missed rounds per robot; ${pause}${roundLimit}.`;
      return `Rounds: each robot acts with chance ${v.ssync_probability} and is never left out more than ${v.ssync_fairness} rounds in a row; ${pause}${roundLimit}.`;
    case "fsync":
      return `Rounds with every robot at once; ${pause}${roundLimit}.`;
    case "kasync":
      return `Robots wake on their own clocks, but no robot takes more than ${v.k_async} snapshot${v.k_async === 1 ? "" : "s"} while another is in the middle of its cycle.`;
    default:
      return `Robots wake on their own clocks, each about every ${+(1 / v.lambda_rate).toFixed(2)} time units, so several can be moving at once.`;
  }
}

/** The coordinates typed for "my own positions", parsed: { points, errors }. */
let customResult = parseCoordinates(byKey.custom.value);
/** A robot count fixed from outside the panel (a custom Pattern Formation pattern: one robot per point), or null. */
let robotLock = null;

/** What the coordinate editor and the panel say about the typed positions. */
function customStatus() {
  const { points, errors } = customResult;
  const robots = `${points.length.toLocaleString()} robot${points.length === 1 ? "" : "s"}`;
  if (!errors.length) return { error: false, text: robots, summary: `${robots} loaded` };
  return {
    error: true,
    text: errors.slice(0, 3).map((e) => `Line ${e.line}: ${e.message}`).join(" · ") + (errors.length > 3 ? ` · and ${errors.length - 3} more` : ""),
    summary: `${errors.length} problem${errors.length === 1 ? "" : "s"}: open the editor to fix`,
  };
}

// LCM's rules between settings, given to the kit's panel as hooks.
const HOOKS = {
  /** A pattern-formation algorithm fixes one robot per pattern point (lockRobots). */
  coerce: (key, v) => (key === "num_of_robots" && robotLock !== null ? robotLock : v),
  /** Settings that follow from the one just changed. */
  cascade(key, values, before, show) {
    if (key === "open_world" && values.open_world !== before.open_world) {
      // Switching worlds picks that world's natural start.
      values.pattern = values.open_world ? "cloud" : "box";
      show("pattern");
    }
    if (key === "pattern" || key === "open_world") {
      // A new pattern starts filled (a line: on its edge)…
      values.arrangement = (ARRANGEMENTS[values.pattern] ?? [])[0] ?? values.arrangement;
      show("arrangement");
    }
    if (key === "pattern" || key === "open_world" || key === "arrangement") {
      // …with the spacing that suits it (a line evenly spaced, a disk at random, …).
      values.distribution = naturalDistribution(values.pattern, values.arrangement);
      show("distribution");
    }
    if (key === "num_of_robots" && values.num_of_faults > values.num_of_robots) {
      values.num_of_faults = values.num_of_robots;
      show("num_of_faults");
    }
  },
  /** With "my own positions" the robot count is the number of positions. */
  derive(values, show) {
    if (values.pattern !== "custom") return;
    customResult = parseCoordinates(values.custom);
    if (!customResult.errors.length) { values.num_of_robots = customResult.points.length; show("num_of_robots"); }
  },
  refreshed(values, fields) {
    fields.num_of_faults.querySelector('input[type="range"]').max = Math.min(1000, values.num_of_robots);
  },
  /** Two robots from "my own positions" with more points: use a generated start instead. */
  freezing(locks, values, saved) {
    if (locks.num_of_robots && values.pattern === "custom" && customResult.points.length !== locks.num_of_robots.value) {
      saved.pattern ??= values.pattern;
      values.pattern = "cloud";
      values.arrangement = (ARRANGEMENTS.cloud ?? [])[0] ?? values.arrangement;
      values.distribution = naturalDistribution("cloud", values.arrangement);
    }
  },
};

/** Builds the settings panel into `root`; `onChange(key, values)` fires on every edit.
 *  `info`: { explain(key) -> card or null, explained: Set of keys } adds the info cards (web/explain.js). */
export function buildSettings(root, onChange, info = null) {
  customResult = parseCoordinates(byKey.custom.value);
  const panel = buildPanel(root, SCHEMA, onChange, { info, storage: "lcm", hooks: HOOKS });
  const { values } = panel;
  const editor = panel.dialogs.custom;
  // Choosing "my own positions" opens the editor at once.
  root.querySelector("#set-pattern").addEventListener("change", (e) => { if (e.target.value === "custom") editor.open(values.custom); });

  return {
    values,
    set: panel.set,
    editor,
    /** Opens the info card of `key` (web/explain.js), or closes the open one. */
    showInfo: panel.showInfo,
    closeInfo: panel.closeInfo,
    /** Errors that stop a run from being built (custom coordinates only). */
    get problem() { return values.pattern === "custom" && customResult.errors.length ? customResult.errors : null; },
    get customPoints() { return customResult.points; },
    /** Fix the robot count at `n` and grey the slider out (null: free it again). */
    lockRobots(n) {
      robotLock = n ?? null;
      if (robotLock !== null && values.num_of_robots !== robotLock) panel.set("num_of_robots", robotLock, false);
      else panel.refresh();
    },
    /**
     * Fix settings to the model an algorithm is defined in, and grey them out (null: free them again).
     * `lock` is {values: {key: value}, min: {key: lowest value}, reason}.
     */
    lockModel: panel.fix,
    /** Sets several settings at once (in the order given) and restarts the run once. */
    apply: panel.apply,
    reset: panel.reset,
    /** Lock settings for the chosen algorithm (`{ key: { value, reason } }`); earlier locks not named here are lifted and
     * the user's own values come back. Does not restart the run. */
    freeze: panel.freeze,
    /** Shows a tab of the panel ("setup", "model" or "timing"). */
    selectTab: panel.selectTab,
    get frozen() { return panel.frozen; },
    /** Extra values the panel's conditions read (e.g. `family`), then re-draw. */
    setContext: panel.setContext,
    refresh: panel.refresh,
  };
}

/** SimConfig for the core from the panel's values plus the chosen algorithm. */
export function readConfig(values, algorithm, customPoints = []) {
  const config = { algorithm, ...readValues(SCHEMA, values) };
  if (values.body_model === "fat") {
    config.robot_radius = values.body_radius;
    config.obstructed_visibility = true;
  }
  if (values.view_model === "points_defected") config.multiplicity = "none";
  config.mobility_fault_until = values.fault_type === "mobility" && values.mobility_fault_until > 0 ? values.mobility_fault_until : null;
  config.view_model = values.view_model === "full" ? { kind: "full" } : { kind: values.view_model, max_dropped: values.max_dropped, k_seen: values.k_seen };
  config.visibility_radius = values.unlimited_visibility ? null : values.visibility_radius;
  config.delta = !values.rigid_movement && values.delta > 0 ? values.delta : null;
  config.max_turns = values.scheduler === "sequential" && values.max_turns > 0 ? values.max_turns : null;
  config.max_rounds = (values.scheduler === "ssync" || values.scheduler === "fsync") && values.max_rounds > 0 ? values.max_rounds : null;
  Object.assign(config, parseSchedule(values.schedule_text, values.scheduler));
  if (config.schedule || config.rounds) config.schedule_end = values.schedule_repeat;
  config.open_world = values.open_world;
  config.start = null;
  config.initial_positions = null;
  const p = values.pattern;
  if (p === "custom") {
    config.initial_positions = customPoints;
    config.num_of_robots = customPoints.length;
  } else if (p !== "box") {
    config.start = {
      pattern: p, arrangement: values.arrangement, distribution: values.distribution,
      size: values.size, aspect: values.aspect, inner: values.inner, sides: values.sides,
      clusters: values.clusters, spread: values.spread, jitter: values.jitter, rotation: values.rotation,
    };
  }
  return config;
}

/** The explicit schedule typed in Settings → Scheduler, as SimConfig fields: `schedule` (sequential:
 * "0, 2, 1@0.5") or `rounds` (SSYNC: "0 1 | 2 3"). Nothing for an empty line or another scheduler;
 * the core reports robots that do not exist. */
export function parseSchedule(text, scheduler) {
  const words = (part) => part.split(/[\s,;]+/).filter(Boolean);
  if (!text?.trim()) return {};
  if (scheduler === "sequential") {
    return {
      schedule: words(text.replace(/\|/g, " ")).map((w) => {
        const [robot, stop] = w.split("@");
        return stop === undefined ? Number(robot) : { robot: Number(robot), stop: Number(stop) };
      }),
    };
  }
  if (scheduler === "ssync") return { rounds: text.split("|").map((part) => words(part).map(Number)).filter((r) => r.length) };
  return {};
}

/** The other way round: a schedule as the line Settings → Scheduler takes. */
export function formatSchedule(list, scheduler) {
  if (scheduler === "ssync") return list.map((round) => round.join(" ")).join(" | ");
  return list.map((a) => (typeof a === "number" ? String(a) : `${a.robot}@${+a.stop.toFixed(3)}`)).join(", ");
}
