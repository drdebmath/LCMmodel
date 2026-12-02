/* A run set up from the page's link, and the small "embed" version of the page for putting a demo
 * inside another web page (an <iframe>). The reading, writing and embedding are the shared kit's
 * (kit/link-kit.js); this file holds what is LCM's own: its short names and its special parameters.
 *
 *   ?algorithm=SqGathering&robots=7&seed=12&scheduler=sequential&speed=turn:1
 *   ?embed&algorithm=GoToCenter&points=-80,10;0,0;95,-5&visibility=100
 *
 * Any setting can be given by its key (docs/core-schema.md, and the list in settings.js), plus a few
 * short names: robots, seed, visibility (a radius; turns unlimited visibility off) and points
 * ("x,y;x,y;…", the robots' exact starting positions); `grid=0` hides the grid, `links=1` draws who
 * sees whom. Embed mode shows only play/pause, reset and the speed menu unless `controls` lists others
 * (play, reset, step, speed); it starts playing the first time it is seen (`autoplay=0`: not until the
 * play button), `loop=1` starts it again after it ends, and `open=0` drops the "Open in simulator" link.
 * A page that embeds the simulator can also drive it with `mm:*` messages (kit/link-kit.js, app.js). */
import { SCHEMA, SETTINGS } from "./settings.js";
import * as kit from "./kit/link-kit.js";

export { buildEmbedDialog, copyText, pageAddress, setUpEmbed, whenFirstSeen } from "./kit/link-kit.js";

/** Short names for settings, in links and in `mm:set` messages. */
export const ALIASES = { robots: "num_of_robots", seed: "random_seed" };

/** What the link asks for. Settings come back in the settings list's order, which is the order they
 * must be applied in (the pattern resets the arrangement under it, and so on). */
export function readLink(search) {
  const link = kit.readLink(search, SCHEMA, {
    aliases: ALIASES,
    extra(q, given) {
      if (q.has("visibility")) { given.unlimited_visibility = false; given.visibility_radius = q.get("visibility"); }
      if (q.has("points")) {
        given.pattern = "custom";
        given.custom = q.get("points").split(";").map((p) => p.trim()).filter(Boolean).map((p) => p.replace(",", ", ")).join("\n");
      }
    },
  });
  link.links = link.params.get("links") === "1"; // who sees whom (limited visibility)
  return link;
}

/* ---------------------------------------------------------------- making links */
const START_SHAPE = ["pattern", "arrangement", "distribution"];

/** The link's query for a run: the algorithm, every setting that differs from its default (with the
 * start's pattern, arrangement and spacing together, since choosing a pattern resets the other two),
 * the exact points of a custom start, and the playback speed. Read back by `readLink`. */
export function linkQuery({ values, algorithm, playback, points }) {
  const custom = values.pattern === "custom";
  const shapeChanged = START_SHAPE.some((k) => values[k] !== SETTINGS.find((s) => s.key === k).value);
  return kit.linkQuery({ values, algorithm, playback }, SCHEMA, {
    aliases: ALIASES,
    omit: (s) => s.key === "custom" || (custom && (START_SHAPE.includes(s.key) || s.key === "num_of_robots"))
      || (s.key === "visibility_radius" && values.unlimited_visibility), // not used
    force: (s) => shapeChanged && START_SHAPE.includes(s.key),
    extra(parts) { if (custom) parts.push(["points", points.map(([x, y]) => `${x},${y}`).join(";")]); },
  });
}
