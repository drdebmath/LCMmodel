# LCMmodel Feature, Assumption & Visual Plan

*Centralized master plan: `/Users/debasish/Research/lean-hub/builds/simulator-master-plan.md` · Visual design plan (Fable): `/Users/debasish/Research/lean-hub/builds/simulator-visual-design-plan.md`.*

## Current Status & Open PR Alignment
- **Local vs `origin/main`:** Local checkout (`3efab0b`) is 6 commits behind `origin/main` (`ee53d3c`, which already merged #20 Private frames, #21 Core SSYNC/FSYNC/k-Async/multiplicity/obstructed visibility, and #26 Sequential Pattern Formation). Fast-forward first (prereq **P1**).
- **Open PRs:**
  - **#22 (`algorithms`, MERGEABLE):** Aligned with Mobility Matters (`CompassGathering`, `RandomizedGathering`, `CrashGathering`, `MutualVisibility` §6.7, `Spreading`, `TwoTask`, `notes()`). Merge after P1.
  - **#23 (`page`, CONFLICTING with #26):** Aligned (tabbed settings, 24 info cards, adversary mode, explain "why"). Rebase on `origin/main` and merge (**P2**); forms the base for `web/kit/`.
  - **#24 (`ring` / GatheRRing, CONFLICTING with #26):** Aligned with Navarra & Piselli (arXiv:2502.03939v2) as separate `crates/lcm-ring` + `lcm ring` CLI. Rebase and merge; expose `lcm ring` through `lean-hub` MCP.
  - **#17 (`combined`):** Superseded by #20–#24; close once #22–#24 merge.

## Implemented Mobility Matters Assumptions (`mobile-robots-in-the-plane`)
Tracked as MCP `sim_tasks` (`simulator="lcm"`):
1. **`body:fat`** — True fat-robot disk collision avoidance & non-penetration (beyond point-robot obstructed LOS).
2. **`memory:fsta,fcom,lights`** — Explicit `FSTA` (internal light only), `FCOM` (external comm light only), and persistent `Lights` written by `Algorithm::compute` / `Decision`.
3. **`frames:one-axis`** — One-axis agreement (shared direction of one coordinate axis, arbitrary scale & handedness) in `lcm_core::Frames`.
4. **`view:defected`** — Defected views (`points-defected`, `distance-defected`, `adversarial-defected`) dropping up to `k` robots from `Look`.
5. **`faults:mobility` & `ids:homonymous,unique`** — Mobility faults (permanent/transient immobilization distinct from crash) and visible robot IDs (`anonymous` / `homonymous` / `unique`).
6. **`scheduler:ssync-adversarial` & `ring-cli`** — Explicit subset schedules for `SSYNC`, fair selection policies and `lcm ring` round-robin traces.

## Shared Visual Kit (`web/kit/`, Fable Tasks K1–K9)
`LCMmodel` is the visual benchmark for all five simulators. Extract and maintain `web/kit/` here:
**Status (2 Dec 2026):** K1–K8 are done (hub sim_tasks S#38–S#45): the kit is `web/kit/` at version 1.0.0, documented in `web/kit/README.md` and checked by `scripts/kit-check.mjs` and `scripts/tokens-check.mjs` in CI. K9 adds the plane axes in Settings, the canvas and the inspector.
- **K1–K2:** Split `web/kit/tokens.css` & `web/kit/chrome.css`; migrate `web/renderer.js` to semantic CSS tokens (`--s-*`, `--f-*`, `--light-*`) + `scripts/tokens-check.mjs`.
- **K3–K6:** Extract generic `web/kit/settings-kit.js`, axis-ordered groups in `web/settings.js`, `web/kit/shell.js` + `icons.js`, and `web/kit/link-kit.js` (`mm:*` `postMessage` API).
- **K7–K9:** Add `web/kit/kit.json` + `scripts/kit-check.mjs` in CI; align `#inspector` + "why" block; render new plane axes (fat discs, opaque shadow wedges, defected hollow discs, FSTA/FCOM rings, round captions).
