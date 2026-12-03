/* Page side of the worker protocol (see worker.js). Owns the frame loop:
 * while pulling, it asks for one frame per animation frame with at most one
 * request in flight, and hands the previous frame's arrays back to the
 * worker to refill, so playback allocates nothing per frame. */

const ARRAYS = ["xy", "flags", "light", "fault", "task", "target", "circle"];

export class SimClient {
  constructor(url) {
    this.worker = null;
    this.queue = []; // messages posted before the worker exists
    this.handlers = {};
    this.pending = false;
    this.pulling = false;
    this.current = null; // frame being displayed; never sent back
    this.recycle = null; // previous frame's arrays, returned on the next request
    this.csvWaiters = [];
    this.inspectSeq = 0;
    this.run = 0;        // id of the current run; frames from earlier runs are dropped
    this.version = null;
    // Load the worker and, through it, the core with the build id: a browser cannot mix builds.
    // index.html (scripts/preload.mjs) asked for the current id at once (fresh, never from cache);
    // without that block, fetch it here.
    Promise.resolve(globalThis.wasmBuild)
      .then((early) => early ?? globalThis.document?.querySelector('meta[name="wasm-build"]')?.content)
      .then((tagged) => tagged ? { id: tagged }
        : fetch(new URL("./pkg/build.json", url), { cache: "no-store" })
          .then((r) => (r.ok ? r.json() : {}))
          .catch(() => ({})))
      .then(({ id }) => {
        const workerUrl = new URL(url);
        if (id) workerUrl.searchParams.set("v", id);
        this.version = id ?? null;
        this.startWorker(workerUrl);
      });
  }

  startWorker(url) {
    this.worker = new Worker(url, { type: "module" });
    this.worker.onmessage = ({ data }) => this.receive(data);
    this.worker.onerror = (e) => this.emit("error", e.message || "The simulation worker failed to load.");
    this.worker.postMessage({ type: "hello" });
    for (const [message, transfer] of this.queue) this.worker.postMessage(message, transfer ?? []);
    this.queue = [];
  }

  on(name, fn) { this.handlers[name] = fn; return this; }
  emit(name, value) { this.handlers[name]?.(value); }
  post(message, transfer) {
    if (this.worker) this.worker.postMessage(message, transfer ?? []);
    else this.queue.push([message, transfer]);
  }

  receive(data) {
    switch (data.type) {
      case "ready": this.loadedVersion = data.version; this.emit("ready", { algorithms: data.algorithms, patterns: data.patterns }); break;
      case "frame": {
        // A frame of an earlier run (in flight when a new run started) must not
        // overwrite the new one, or mark it ended.
        if (data.run !== this.run) break;
        this.pending = false;
        if (data.labels === undefined && this.current?.run === data.run) data.labels = this.current.labels;
        if (this.current) this.recycle = Object.fromEntries(ARRAYS.map((k) => [k, this.current[k]]));
        // World position of robot i: the frame holds offsets from (originX, originY), see lcm-core's Frame.
        data.x = (i) => data.originX + data.xy[2 * i];
        data.y = (i) => data.originY + data.xy[2 * i + 1];
        this.current = data;
        this.emit("frame", data);
        break;
      }
      case "robot":
        if (data.seq === this.inspectSeq) this.emit("robot", data);
        break;
      case "csv": this.csvWaiters.shift()?.(data); break;
      case "preview": if (data.seq === this.previewSeq) this.emit("preview", data); break;
      case "error": this.pending = false; this.emit("error", data.message); break;
    }
  }

  start(config) {
    this.pending = false;
    this.post({ type: "start", config, run: ++this.run });
  }
  play() { this.post({ type: "play" }); this.startPulling(); }
  pause() { this.stopPulling(); this.post({ type: "pause" }); this.requestFrame(); }
  speed(value) { this.post({ type: "speed", value }); }
  step(unit, amount = 1) { this.stopPulling(); this.post({ type: "step", unit, amount }); }
  inspect(id) { this.post({ type: "inspect", id, seq: ++this.inspectSeq }); }
  stop() { this.stopPulling(); this.post({ type: "stop" }); }
  csv() { return new Promise((resolve) => { this.csvWaiters.push(resolve); this.post({ type: "csv" }); }); }
  /** Adversary mode: play a turn for `robot` (stopped after `stop` of the way, if given). */
  turn(robot, stop = null) { this.post({ type: "turn", robot, stop }); this.startPulling(); }
  /** Adversary mode (SSYNC): play a round in which `robots` act together. */
  round(robots) { this.post({ type: "round", robots }); this.startPulling(); }
  /** Asks where `robot` would go if it looked now; answered with a "preview" event. */
  preview(robot) { this.post({ type: "preview", robot, seq: (this.previewSeq = (this.previewSeq ?? 0) + 1) }); }

  requestFrame() {
    if (this.pending) return;
    this.pending = true;
    const buffers = this.recycle;
    this.recycle = null;
    if (buffers) this.post({ type: "frame", buffers }, ARRAYS.map((k) => buffers[k].buffer));
    else this.post({ type: "frame" });
  }

  startPulling() {
    if (this.pulling) return;
    this.pulling = true;
    const loop = () => {
      if (!this.pulling) return;
      this.requestFrame();
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }
  stopPulling() { this.pulling = false; }
}
