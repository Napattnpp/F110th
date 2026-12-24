# H2H Autonomous Optimization Program (Overnight `/goal` & `/swarm` Spec)

> **Purpose**: Self-contained operating manual for autonomous AI agents (single-agent `/goal` or multi-agent `/swarm`) to iteratively improve F1TENTH Head-to-Head (H2H) overtaking toward **100% pass rate & 0 collisions** across both `ORACLE=true` and `ORACLE=false` (full LiDAR sensor) modes.

---

## 1. Objective & Acceptance Criteria

Push `make eval_h2h MAP=ifac_roboracer` from baseline (**52.5%**) to **>= 95–100%** with **zero regressions** in solo modes:

| Gate | Command | Target | Hard Fail Conditions |
|---|---|---|---|
| **Stage 1 (Planner/Control)** | `make eval_h2h MAP=ifac_roboracer CELLS=h2h_oracle` | **100.0%** | Any collision, recovery, or stall |
| **Stage 2 (Full LiDAR Sensor)** | `make eval_h2h MAP=ifac_roboracer CELLS=h2h_sensor` | **>= 95.0%** (aim 100%) | Any collision, recovery, or stall |
| **Full 4-Cell Gate** | `make eval_h2h MAP=ifac_roboracer` | `solo_oracle = 100%`, `solo_sensor = 100%`, `h2h_oracle = 100%`, `h2h_sensor >= 95%` | Any solo ghost frame, spurious overtake, collision, or `< 50 Hz` loop regression |

---

## 2. Measured Baseline (`2026-12-24`, `ifac_roboracer`, `minimum_curvature`)

| Cell | `OPP` | `ORACLE` | Score | Status | Details |
|---|---:|---:|---:|---|---|
| `solo_oracle` | `False` | `True` | **100.0%** | PASS | 3/3 laps (9.18s avg), 0 coll, 0 rec, 0 spurious OT |
| `solo_sensor` | `False` | `False` | **100.0%** | PASS | 3/3 laps (8.22s avg), 0 coll, 0 rec, 0/985 ghost frames |
| `h2h_oracle` | `True` | `True` | **10.0%** | FAIL | `verify_h2h`: 0 passes, 2 coll, 2 rec · `fuzz_h2h`: 2/12 (`straights=1/8, turns=1/4`) |
| `h2h_sensor` | `True` | `False` | **0.0%** | FAIL | `verify_h2h`: 0 passes, 2 coll, 1 rec · `fuzz_h2h`: 0/12 (`straights=0/8, turns=0/4`) |

### Initial Blackbox Clues (Start Here!)
Logs are written after every run inside Docker at `out/eval_h2h_logs/`:
- `out/eval_h2h_logs/h2h_oracle_verify_h2h.log`
- `out/eval_h2h_logs/h2h_oracle_fuzz_h2h.log`
- `out/eval_h2h_logs/h2h_sensor_verify_h2h.log`
- `out/eval_h2h_logs/h2h_sensor_fuzz_h2h.log`
- JSON summary: `out/eval_h2h_scorecard.json`

Known baseline failure modes to investigate first:
1. **Mid-pass spline dropout (`ot=0`)**: In `h2h_oracle_verify_h2h.log` at `t=43.69s` (`rel_s=-0.49m, d=+0.56m`), `otwpnts` dropped from `68 -> 0` right alongside the opponent, causing ego to veer back in and collide.
2. **Slow closing speed in `fuzz_h2h`**: 9/10 `h2h_oracle` fuzz failures were `TIMEOUT` (not collisions) while in `OVERTAKE` with `otwpnts=57..68`.
3. **Zero `PERCEPTION` failures in baseline `h2h_sensor`**: Fixing planner/controller first in Stage 1 will unlock both `h2h_oracle` and `h2h_sensor`.

---

## 3. Immutable Rules & Guardrails (DO NOT VIOLATE)

1. **Read-Only Judge & Physics**: NEVER edit:
   - `scripts/benchmarks/eval_h2h_scorecard.py`
   - `scripts/benchmarks/verify_h2h.py`
   - `scripts/benchmarks/fuzz_overtake_matrix.py`
   - `src/f1tenth_gym_ros/` (simulator physics, collision detection, or LiDAR ray-casting)
2. **Allowed Edit Scope**:
   - `src/planning/spline_planner/`
   - `src/planning/state_machine/`
   - `src/control/`
   - `src/perception/`
   - `src/race_bringup/config/` (algorithm params; do NOT weaken safety limits or hardcode map-specific hacks)
3. **Architectural Compliance (Babel ADRs)**:
   - Obey **ADR-005** (Fail-Fast; no silent fallbacks).
   - Obey **ADR-009** (Curvature-gated velocity profiling, safe trailing in non-overtaking sectors, squeeze rejection).
   - Obey **ADR-012** (Gym owns `/scan` and contact; never leak oracle data into `ORACLE=false` mode).
4. **Anti-Bloat / Code Quality**:
   - Keep each iteration's diff small, clean, and targeted (one clear hypothesis per iteration).
   - Before declaring victory, do a simplification pass to remove any dead code or over-engineered defensive bloat.
5. **No Overfitting**:
   - Do not hardcode `s` coordinates or map-specific magic constants for `ifac_roboracer`. All logic must generalize across track scales and curvatures.

---

## 4. Exact Iteration Loop (Keep / Revert Protocol)

1. **Setup**: Create and switch to a dedicated branch:
   ```bash
   git checkout -b exp/h2h-100
   ```
   Ensure Docker container is up (`make up`).
2. **Initialize Lab Log**: Create `out/h2h_results.tsv` (inside container or git-ignored `out/`) with header:
   ```text
   iter	commit	cell	score_pct	verify_verdict	fuzz_pass	collisions	hypothesis	decision
   ```
3. **Repeat** (up to max 25 iterations or until all criteria in Section 1 pass):
   - **Inspect**: Read the failing blackbox logs (`out/eval_h2h_logs/*.log`) and relevant source code.
   - **Hypothesize**: Write down **one** concrete root-cause hypothesis.
   - **Edit**: Make a minimal, focused code/config change in the allowed scope. (If C++ files were modified, run `make colcon_build`; Python nodes use `--symlink-install`.)
   - **Evaluate**:
     - During Stage 1: run `make eval_h2h MAP=ifac_roboracer CELLS=h2h_oracle` (~2.5 min).
     - Once Stage 1 >= 95%: run `make eval_h2h MAP=ifac_roboracer CELLS=h2h_sensor` (~2.5 min).
     - Whenever a milestone improves: run full `make eval_h2h MAP=ifac_roboracer` (~6 min) to verify `solo_oracle` and `solo_sensor` remain 100%.
   - **Keep or Revert**:
     - If target score **strictly improved** (or same score with fewer collisions/cleaner passes) and no regressions:
       `git add -A && git commit -m "exp(h2h): <short hypothesis> (<old>% -> <new>%)"`
       Log `KEEP` in `h2h_results.tsv`.
     - Otherwise:
       `git checkout -- .` (revert working tree to last good commit).
       Log `REVERT` in `h2h_results.tsv` with the exact reason so you never retry the same dead end.
4. **Final Verification**:
   - Run full `make eval_h2h MAP=ifac_roboracer` twice consecutively to confirm determinism (no flaky passes).
   - Run `make latency_check DURATION=15` (if live) or check logs for `< 20 ms` / `>= 50 Hz` loop compliance.
   - Summarize winning commits, before/after scorecard, and any remaining edge cases.

---

## 5. Copy-Paste Launch Prompts

### Option A: Single-Agent Overnight Run (`/goal`)
Paste this after typing `/goal`:

```text
Read /Users/napat/Developer/F110th/scripts/benchmarks/H2H_OVERNIGHT_PROGRAM.md and follow it strictly.
Work on a new git branch `exp/h2h-100` in `/Users/napat/Developer/F110th`.
Goal: Push `make eval_h2h MAP=ifac_roboracer` from 52.5% baseline to 100% on Stage 1 (`solo_oracle`, `h2h_oracle`) and >=95-100% on Stage 2 (`solo_sensor`, `h2h_sensor`) with 0 collisions and 0 recoveries.
Run up to 25 iterations using the strict keep/revert git loop and log every attempt. Stop early if all 4 cells pass twice consecutively.
```

### Option B: Multi-Agent Swarm Run (`/swarm`)
> **Important Docker Constraint for `/swarm`**: Because `f1tenth_general` is a single shared Docker container on `ROS_DOMAIN_ID`, **only ONE worker should run `make eval_h2h` at a time** (otherwise ROS 2 topics will collide!). Use a **Research/Design + Serialized Verifier** swarm topology:

Paste this after typing `/swarm`:

```text
Read /Users/napat/Developer/F110th/scripts/benchmarks/H2H_OVERNIGHT_PROGRAM.md.
Coordinate a swarm on branch `exp/h2h-100` in `/Users/napat/Developer/F110th` to push `make eval_h2h MAP=ifac_roboracer` to 100% (Stage 1) and >=95-100% (Stage 2) with 0 collisions.

Recommended roles:
1. `analyst` (read-only, workspace: inherit): Inspects `out/eval_h2h_logs/*.log` and source code in `spline_planner`, `state_machine`, `control`, and `perception` to diagnose root causes and propose prioritized minimal patches.
2. `planner-dev` (workspace: inherit or branch): Implements targeted fixes in `src/planning/` and `src/control/` one hypothesis at a time (coordinating with `verifier` so Docker sim runs never overlap).
3. `verifier` (workspace: inherit): Sole owner of running `make eval_h2h` inside Docker (prevents ROS 2 topic collisions), recording `h2h_results.tsv`, and approving `git commit` vs `git checkout -- .` strictly per Section 3 & 4.

Follow all immutable judge rules in H2H_OVERNIGHT_PROGRAM.md. Stop once all 4 cells pass twice consecutively or after 25 iterations.
```
