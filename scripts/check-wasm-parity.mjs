// Runs every fixture through the browser build (web/pkg, in Node) and the
// native build (target/release/lcm) and requires identical results: the same
// event count, end state and final time down to the last bit, plus agreement
// with the Python run that produced the fixture.
//
//   cargo build --release -p lcm-cli && ./scripts/build-wasm.sh
//   node scripts/check-wasm-parity.mjs
import { execFileSync } from "node:child_process";
import { mkdtempSync, readFileSync, readdirSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import { initSync, WasmSimulation } from "../web/pkg/lcm_wasm.js";

const root = fileURLToPath(new URL("..", import.meta.url));
initSync({ module: readFileSync(join(root, "web/pkg/lcm_wasm_bg.wasm")) });
const native = join(process.env.CARGO_TARGET_DIR ?? join(root, "target"), "release", process.platform === "win32" ? "lcm.exe" : "lcm");
const scratch = mkdtempSync(join(tmpdir(), "lcm-parity-"));

let failures = 0;
for (const file of readdirSync(join(root, "fixtures")).filter((f) => f.endsWith(".json")).sort()) {
  const fx = JSON.parse(readFileSync(join(root, "fixtures", file), "utf8"));
  const config = { ...fx.config, max_events: fx.final.event_count };

  const sim = new WasmSimulation(JSON.stringify(config));
  while (sim.advance(1 << 20, Infinity) === 0);
  const wasm = { events: sim.event_count(), time: sim.time(), terminated: sim.terminated_count(), ended: sim.ended() };
  sim.free();

  const path = join(scratch, file);
  writeFileSync(path, JSON.stringify(config));
  const out = JSON.parse(execFileSync(native, ["run", path], { encoding: "utf8" }));

  const same = wasm.events === out.events && wasm.time === out.time && wasm.terminated === out.terminated;
  const python = wasm.events === fx.final.event_count && wasm.ended === fx.final.ended
    && Math.abs(wasm.time - fx.final.time) <= 1e-9 * Math.max(1, Math.abs(fx.final.time));
  if (!same || !python) failures++;
  console.log(`${same && python ? "ok  " : "FAIL"} ${file.padEnd(26)} events=${wasm.events} time wasm=${wasm.time} native=${out.time} python=${fx.final.time}`);
}
// For newer models, the browser build and the native build must agree.
const STOPPED = { 2: "Ended", 3: "MaxEvents", 4: "MaxTime", 5: "Stalled", 6: "MaxTurns", 8: "MaxRounds" };
const seq = (over) => ({ scheduler: "sequential", max_events: 2_000_000, ...over });
const ADDITIONAL = {
  seq_gathering_round_robin: seq({ num_of_robots: 40, random_seed: 3 }),
  seq_sec_random_order_no_gap: seq({ algorithm: "SEC", num_of_robots: 40, activation_order: "random", turn_gap: "none", random_seed: 4 }),
  seq_nonrigid_random_stop: seq({ num_of_robots: 30, rigid_movement: false, delta: 8, stop_policy: "random", robot_speeds: 5, random_seed: 5 }),
  seq_nonrigid_fraction_stop: seq({ algorithm: "SEC", num_of_robots: 30, rigid_movement: false, delta: 3, stop_policy: "fraction", stop_fraction: 0.3, random_seed: 6 }),
  seq_explicit_schedule: seq({ num_of_robots: 3, initial_positions: [[-300, 0], [300, 0], [0, 400]], rigid_movement: false, delta: 1, stop_policy: "delta",
    schedule: [2, 2, { robot: 0, stop: 0.5 }, 1], schedule_end: "repeat", turn_gap: "none", robot_speeds: 1000 }),
  seq_turn_limit: seq({ num_of_robots: 20, max_turns: 15, random_seed: 7 }),
  seq_starts_stacked: seq({ num_of_robots: 24, multiplicities: 2, multiplicity_size: 3, random_seed: 8 }),
  seq_gotocenter_limited_sight: seq({ algorithm: "GoToCenter", num_of_robots: 12, visibility_radius: 120, width_bound: 160, height_bound: 160, random_seed: 11 }),
  seq_gotocenter_nonrigid: seq({ algorithm: "GoToCenter", num_of_robots: 12, visibility_radius: 120, width_bound: 160, height_bound: 160, rigid_movement: false, delta: 4, stop_policy: "random", random_seed: 12 }),
  seq_sqgathering_stacked: seq({ algorithm: "SqGathering", num_of_robots: 60, multiplicities: 3, multiplicity_size: 4, activation_order: "random", random_seed: 10 }),
  seq_sqgathering_nonrigid: seq({ algorithm: "SqGathering", num_of_robots: 40, rigid_movement: false, delta: 2, stop_policy: "random", random_seed: 11 }),
  seq_sqpf_star_stacked: seq({ algorithm: "SqPatternFormation", target_pattern: "star", num_of_robots: 13, multiplicities: 1, multiplicity_size: 2, rigid_movement: false, delta: 6, stop_policy: "random", activation_order: "random", random_seed: 13 }),
  seq_sqpf_square_custom: seq({ algorithm: "SqPatternFormation", target_points: [[0, 0], [10, 0], [10, 10], [0, 10]], num_of_robots: 7, rigid_movement: false, delta: 4, stop_policy: "delta", random_seed: 14 }),
  pf_star_async_disoriented: { algorithm: "PatternFormation", target_pattern: "star", num_of_robots: 10, frames: "disoriented", ids: "anonymous", max_events: 2_000_000, random_seed: 15 },
  pf_heart_ssync_rotated: { algorithm: "PatternFormation", target_pattern: "heart", num_of_robots: 12, frames: "rotated", scheduler: "ssync", max_events: 2_000_000, random_seed: 16 },
  pf_custom_sequential: seq({ algorithm: "PatternFormation", target_points: [[0, 0], [4, 0], [8, 0], [6, 2], [6, -2], [2, 0.5], [2, -1.5]], num_of_robots: 7, frames: "disoriented", random_seed: 17 }),
  async_nonrigid_delta: { algorithm: "SEC", num_of_robots: 30, rigid_movement: false, delta: 5, max_events: 2_000_000, random_seed: 9 },
  ssync_explicit_then_round_robin: { num_of_robots: 3, initial_positions: [[-20, 0], [0, 7], [15, 0]], scheduler: "ssync",
    ssync_policy: "round_robin", turn_gap: "none", rounds: [[2, 0], [1]], max_rounds: 5 },
  ssync_adversarial_plane_models: { num_of_robots: 4, initial_positions: [[-15, 0], [0, 0], [15, 0], [0, 8]], scheduler: "ssync",
    ssync_policy: "adversarial", ssync_fairness: 2, max_rounds: 7, body_model: "fat", robot_radius: 1,
    obstructed_visibility: true, view_model: { kind: "adversarial_defected", max_dropped: 1 },
    frames: "one_axis", memory_model: "lights", light_palette_size: 6, ids: "homonymous",
    num_of_faults: 1, fault_type: "mobility", mobility_fault_until: 2 },
};
for (const [name, config] of Object.entries(ADDITIONAL)) {
  const sim = new WasmSimulation(JSON.stringify(config));
  let code;
  while ((code = sim.advance(1 << 20, Infinity)) === 0);
  const wasm = { events: sim.event_count(), time: sim.time(), terminated: sim.terminated_count(), turns: sim.turn_count(),
    epochs: sim.epochs_completed(), rounds: sim.in_rounds() ? sim.round_count() : undefined, stopped: STOPPED[code] };
  sim.free();
  const path = join(scratch, `${name}.json`);
  writeFileSync(path, JSON.stringify(config));
  const out = JSON.parse(execFileSync(native, ["run", path], { encoding: "utf8" }));
  const same = ["events", "time", "terminated", "turns", "epochs", "rounds", "stopped"].every((k) => wasm[k] === out[k]);
  if (!same) failures++;
  console.log(`${same ? "ok  " : "FAIL"} ${name.padEnd(30)} events=${wasm.events} turns=${wasm.turns} epochs=${wasm.epochs} ${wasm.stopped}${same ? "" : `  native=${JSON.stringify(out)}`}`);
}

// The trace the native tool writes (`lcm run --trace`) against what the browser build reports,
// event by event: the same robot, event and outcome, and the same position, target and circle after it.
const KINDS = { 0: "crash", 1: "look", 2: "arrive" };
const outcomeName = (kind, code) => (code === 3 && kind === 2 ? "arrived" : { 0: "ignored", 2: "moved", 3: "frozen", 4: "terminated", 5: "crashed", [-1]: "ended" }[code]);
const TRACED = {
  trace_gtc_chain_sequential: seq({ algorithm: "GoToCenter", num_of_robots: 3, initial_positions: [[-80, 10], [0, 0], [95, -5]], visibility_radius: 100, turn_gap: "none", robot_speeds: 20, sampling_rate: 1000 }),
  trace_gtc_swarm_async: { algorithm: "GoToCenter", num_of_robots: 12, visibility_radius: 120, width_bound: 160, height_bound: 160, random_seed: 11, max_events: 2_000_000 },
  trace_sec_async: { algorithm: "SEC", num_of_robots: 10, random_seed: 5, max_events: 2_000_000 },
  trace_gathering_sequential: seq({ num_of_robots: 8, turn_gap: "none", robot_speeds: 50, sampling_rate: 1000, random_seed: 6 }),
};
for (const [name, config] of Object.entries(TRACED)) {
  const path = join(scratch, `${name}.json`), tracePath = join(scratch, `${name}.jsonl`);
  writeFileSync(path, JSON.stringify(config));
  execFileSync(native, ["run", path, "--trace", tracePath], { encoding: "utf8" });
  const rows = readFileSync(tracePath, "utf8").trim().split("\n").map((l) => JSON.parse(l));
  const sim = new WasmSimulation(JSON.stringify(config));
  let n = 0, bad = null;
  while (!sim.ended() && bad === null) {
    const [time, robot, kind, outcome] = sim.step_one();
    if (robot < 0) continue;
    const row = rows[n++];
    const info = JSON.parse(sim.robot_info(robot));
    const wasm = { time, robot, kind: KINDS[kind], outcome: outcomeName(kind, outcome), x: info.x, y: info.y, target: info.target, circle: info.circle };
    const nat = row && { time: row.time, robot: row.robot, kind: row.kind, outcome: row.outcome, x: row.x, y: row.y, target: row.target, circle: row.circle };
    if (JSON.stringify(wasm) !== JSON.stringify(nat)) bad = `event ${n}: wasm ${JSON.stringify(wasm)} vs native ${JSON.stringify(nat)}`;
  }
  sim.free();
  const same = bad === null && n === rows.length;
  if (!same) failures++;
  console.log(`${same ? "ok  " : "FAIL"} ${name.padEnd(30)} ${n} robot events, trace identical${same ? "" : `  ${bad ?? `wasm ${n} vs native ${rows.length} events`}`}`);
}

console.log(failures ? `\n${failures} case(s) differ` : "\nwasm == native (bit for bit); the fixtures also match python");
process.exit(failures ? 1 : 0);
