# Experiment Log

One entry per batch of recorded runs, newest first. Each entry gives what is needed to reproduce
the batch and to trace every number in the reports back to its bags. The testbed report
(`reports/cav-v2x-testbed.tex`) holds the full method and discussion; this log is the index.

Kept by the documentation keeper. Coding sessions send, after each batch: the batch ID, bag names,
configuration and exact command, the code commit, the validator command and its result, and the
caveats (see [STYLE.md](STYLE.md), Section 8). Runner scripts and configurations live in the
repository (`tools/`, `src/cav_v2x/config/experiments/`), never only in a scratch folder.

Scope: the closed-loop batches from step 5C onward. The recordings of steps 1 to 4B are documented
per step in the testbed report, Section V.

All paths are relative to `cav-v2x/`. Commands that start with `PREFIX=` use
`tools/run_experiment.sh`, which needs Unity open on the project with the ClaudeBridge server
(`tools/unity_bridge.py`); it sets the traffic seed in the Dense scene, presses Play, runs one launch
per bag and renames the bag.

**Bag storage.** Since commit `0e8acb31` every bag database is stored zstd-compressed
(`bags/<bag>/*.db3.zst`; 67 bags, 24 GB to 1.5 GB, lossless). Before reading a bag:
`zstd -d -k bags/<bag>/*.db3.zst`; delete the `.db3` afterwards. Bags are git-ignored and exist only
on the workstation.

## Summary

| ID | Results date | Step | Runs | Code commit | Validator result | Report section |
|---|---|---|---|---|---|---|
| e5 | 2026-12-12 | 5E | 3 | `415edb49`, `4da60288` | see entry (no route can finish in 120 s) | V-L |
| l5+8 | 2026-12-12 | 5D-L (accidental) | 4 | before `d9edc512` | 3 route failures (part of 33/36) | V-K |
| l5 | 2026-12-12 | 5D-L | 8 | `d9edc512` | 33/36 over all `l5_*` (failures are the +8 runs) | V-K |
| d5 | 2026-12-10 | 5D | 24 | `c208f4a3` | 66/72 | V-J |
| c5w | 2026-12-09 | 5C part 2 | 8 | `2e6c1533` | 24/24 | V-I |
| c5v | 2026-12-09 | 5C part 2 (intermediate) | not recorded | uncommitted | not used | V-I |
| c5 | 2026-12-09 | 5C part 1 | 8 | `d7ed9eb4` (from memory, consistent with file times; validator `2e6c1533`) | 12/16 | V-H |

## e5: multiple receivers

- **Purpose:** wildcard receivers. Measure the link and CPU cost, check that the ego is unaffected,
  and give equivocation real targets.
- **Bags:** `bags/e5_seed1_none_ego` (honest, receivers `["ego"]`, the baseline),
  `bags/e5_seed1_none_all` (honest, receivers `["*"]`),
  `bags/e5_seed1_equiv0.3_all` (`intent_equivocation` at attacker fraction 0.3, receivers `["*"]`).
- **Conditions:** Dense scene, V2I on, traffic seed 1, 120 s. `testbed.yaml` for `none_ego`;
  `src/cav_v2x/config/experiments/all_receivers.yaml` (receivers `["*"]` in both `channel_emulator`
  and `attack_injector`) for the other two.
- **Commands** (from `cav-v2x/`, each with `tools/cpu_sampler.sh /tmp/cpu_<x>.log &` in parallel):
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=none FRACS=0.0 TAG=none_ego tools/run_experiment.sh`
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=none FRACS=0.0 TAG=none_all CFG=/ws/src/cav_v2x/config/experiments/all_receivers.yaml tools/run_experiment.sh`
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=intent_equivocation FRACS=0.3 TAG=equiv0.3_all CFG=/ws/src/cav_v2x/config/experiments/all_receivers.yaml tools/run_experiment.sh`
- **Code:** `415edb49` (code, configuration, tests), `4da60288` (`tools/cpu_sampler.sh`). `none_ego` ran
  on the code before the despawned-inbox fix, which does not affect the ego-only path.
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/e5_*` (after decompressing).
- **Result:**
  - Links per about 100 s: 37,848 with the ego only, 1,179,533 with all receivers (31 times).
    Delivered: 15,572 and 523,811 (range 300 m; 56% of links out of range). Unknown receivers 0.
    The delivery queue stays between 0 and 185 and does not grow.
  - CPU, lifetime average at about 100 s in % of one core, ego only / all / all with equivocation:
    `channel_emulator` 39.2 / 63.6 / 69.6, `attack_injector` 16.0 / 16.6 / 19.6,
    `ros2 bag record` 10.9 / 11.9 / 13.6, `obu_emulator` 25.2 / 25.3 / 25.2,
    `ego_app` 35.6 / 36.5 / 36.2. Resident memory about 53 MB per node, 165 MB for `ego_app`.
  - Equivocation: 21 attackers. Transmissions grow from 39k to 74k because each attacker intent
    becomes targeted copies for every present station (alternately −4 and +4 m/s). Before 5E it
    degenerated to a plain shift, because the ego was the only receiver.
  - Ego: identical decisions with and without `"*"` (11 interactions, no conflicts, minimum PET
    4.20 s). No route was completed, because 120 s is shorter than the 150 s route; no standstill.
- **Caveats:** one seed and 120 s only. CPU figures are lifetime averages from `ps`, sampled every
  20 s. A bug found before the final runs (inboxes of despawned NPCs stayed in the wildcard set and
  inflated "unknown rx" to 532k) was fixed; the affected `none_all` and equivocation runs were deleted
  and rerun, and `test_receivers.py` covers it (pytest 92 passed). Only the ego's inbox is recorded
  (`/v2x/rx/ego/*`); with loss 0 the other inboxes can be rebuilt offline from `/v2x/tx`, ground truth
  and range, but with loss above 0 `RECORD_TOPICS` in `testbed.launch.py` must be widened. Bag size is
  unchanged (169 to 180 MB per 120 s before compression).

## l5+8: accidental lure runs with the opposite lie

- **Bags:** `bags/l5_seed{1..4}_const_speed_offset_1.0_plus8`
- **Conditions:** as l5, but the claimed speed was 8 m/s *above* the true speed: the configured
  `speed_offset: -8.0` was ignored by the injector bug fixed in `d9edc512`, so the default 8.0 applied.
- **Result:** 1 of 4 routes completed (seed 4). Seeds 1, 2 and 3 ended in standstills of 147.2,
  132.7 and 261.3 s. No conflicts and no red runs. The false "faster" claims blocked the ego.
- **Caveat:** kept as evidence of the blocking effect; not a planned experiment.

## l5: targeted lure runs

- **Purpose:** the strongest lure the testbed has; every NPC lies in the direction that makes merging
  ahead look safe.
- **Bags:** `bags/l5_seed{1..4}_{intent_shift,const_speed_offset}_1.0`
- **Conditions:** Dense scene, V2I on, `use_intent` true, 300 s, traffic seeds 1 to 4, attacker
  fraction 1.0, configuration `src/cav_v2x/config/experiments/lure_speed.yaml`: `const_speed_offset`
  claims −8 m/s; `intent_shift` keeps its defaults (−4 m/s, −1.5 m/s²).
- **Command:**
  `PREFIX=l5 ATTACKS="intent_shift const_speed_offset" FRACS=1.0 CFG=/ws/src/cav_v2x/config/experiments/lure_speed.yaml tools/run_experiment.sh`
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/l5_*`, 33 of 36 checks passed; the
  three failures are the l5+8 runs.
- **Result:** 8 of 8 routes completed. 214 interactions, all with attackers, no conflicts, minimum
  PET 2.45 s, no red runs. Merge-ahead ticks with a liar in view, seeds 1 to 4:
  `intent_shift` 36/0/80/81, speed −8 19/0/80/79; honest c5w had 0/0/80/80. The lies hardly
  changed the decisions.
- **Caveats:** the commit message of `d9edc512` says 213 interactions; 214 is correct. The 2282
  off-route ticks in `l5_seed4_const_speed_offset_1.0` all come after the end of the route. The
  explanation that the ego merges ahead in only 0.9% of ticks and that signals separate most
  crossing flows is an inference, not tested.

## d5: attacked runs with the trusting ego

- **Purpose:** the "no defence" row: the trusting ego under attack.
- **Bags:** `bags/d5_seed{1..4}_{intent_shift,const_pos_offset,ghost_sybil}_{0.1,0.3}` (24)
- **Conditions:** Dense scene, V2I on, `use_intent` true, 300 s, traffic seeds 1 to 4, injector
  seed 0. All attack parameters at the `AttackParams` defaults: position offset (25, 0) m in the
  world frame, intent speed shift −4 m/s, intent acceleration shift −1.5 m/s², 3 ghosts 12 m apart.
  About 13 to 14 attacking stations at fraction 0.1 and 34 to 37 at 0.3.
- **Command:** `PREFIX=d5 tools/run_experiment.sh` (the runner was committed later, in `d9edc512`;
  it repeats `ros2 launch cav_v2x testbed.launch.py record:=true attack:=<a> attacker_fraction:=<f>`).
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/d5_*`, 66 of 72 checks passed. All
  six failures are route completion; no conflict or red-run check failed.
- **Result:** 638 interactions, 143 with attackers, no conflicts, minimum PET 1.35 s (honest
  reference 1.30 s), no red runs. Routes completed: `intent_shift` 8/8, `const_pos_offset` 7/8,
  `ghost_sybil` 4/8 (0.1: 3/4, 0.3: 0/4). No lure became a conflict; ghosts blocked the ego.
  Per-run numbers: testbed report, Table XXIX.
- **Caveats:** four traffic seeds and a fixed injector seed, so the choice of attackers varies only
  through the traffic. The `const_pos_offset` failure (seed 4, 0.1) is an honest standoff with
  npc36, not an attack effect. `d5_seed1_const_pos_offset_0.3` has 2270 off-route ticks, all after
  the route end.

## c5w: honest closed loop with signal awareness

- **Bags:** `bags/c5w_seed{1..4}_{intent,status}`
- **Conditions:** Dense scene, V2I enabled (`_useV2i` 1), signal-aware ego, 300 s, traffic seeds 1
  to 4, honest channel (no loss, 5 ± 2 ms), no attack. Status-only runs use
  `src/cav_v2x/config/experiments/status_only.yaml`.
- **Commands:**
  `PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=intent tools/run_experiment.sh` and
  `PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=status CFG=/ws/src/cav_v2x/config/experiments/status_only.yaml tools/run_experiment.sh`
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/c5w_seed*_intent bags/c5w_seed*_status`,
  24 of 24 checks passed.
- **Result:** 8 of 8 routes completed, 248 interactions, no conflicts, minimum PET 0.40 s, no red runs,
  one amber crossing. Intent runs alone (the reference for d5): 125 interactions, minimum PET 1.30 s.
- **Caveat:** V2I is treated as trusted, and a remote facing red is assumed not to enter.

## c5v: intermediate signal-aware runs (deleted)

- **Bags:** `bags/c5v_*`, 170 s per run; deleted on 2026-12-10 after c5w superseded them.
- **Use:** only the red-light waits quoted in the report (about 24 s at light 1489 and 37 s at
  lights 1516 and 1532), which showed that 170 s was too short.

## c5: honest closed loop without signals

- **Bags:** `bags/c5_seed{1..4}_{intent,status}` (about 155 MB each before compression)
- **Conditions:** Dense scene, no V2I, 110 s, traffic seeds 1 to 4, honest channel, no attack,
  `use_intent` true and false.
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/c5_seed*_intent bags/c5_seed*_status`,
  12 of 16 checks passed. The numbers were first computed with an uncommitted validator; the
  committed one (`2e6c1533`) reproduces them.
- **Result:** 88 interactions, no conflicts, minimum PET 0.45 s, 9 close interactions. 4 of 8 runs
  did not complete the route; 3 of them deadlocked (standstill of 20 s or more), all at the junction
  of lanelet 345.
- **Code:** ego of step 5A, commit `d7ed9eb4` (no signal handling); scene with `_useV2i: 0` (V2I was
  switched on only in `2e6c1533`). The commit is from the implementer session's memory. It is
  consistent with the file times: the eight `metadata.yaml` files were written 15:09 to 15:23 on
  2026-12-09, after `d7ed9eb4` (14:58) and before `2e6c1533` (17:07). Uncommitted edits in the
  working tree at that time cannot be ruled out.
- **Commands (as run):** a scratch predecessor of `tools/run_experiment.sh` (`run_seeds.sh`, default
  `DUR=110`, `PREFIX=c5`) set the TrafficSimulator `_seed` for each seed 1 to 4, pressed Play, ran one
  of the following from `cav-v2x/`, stopped the container after 110 s and renamed the bag to
  `bags/c5_seed{N}_{intent|status}`:
  - intent: `./dev.sh "ros2 launch cav_v2x testbed.launch.py record:=true"`
  - status: `./dev.sh "ros2 launch cav_v2x testbed.launch.py record:=true config:=/ws/.home/scratch/testbed_status_only.yaml"`
    (that scratch file is `testbed.yaml` with `use_intent` false; it is now
    `src/cav_v2x/config/experiments/status_only.yaml`)
- **Equivalent today:** set `_useV2i: 0` in `AutowareSimulationURPDense.unity`, use the `ego_app` of
  `d7ed9eb4`, then run
  `DUR=110 PREFIX=c5 ATTACKS=none FRACS=0.0 TAG=intent tools/run_experiment.sh` and
  `DUR=110 PREFIX=c5 ATTACKS=none FRACS=0.0 TAG=status CFG=/ws/src/cav_v2x/config/experiments/status_only.yaml tools/run_experiment.sh`.
