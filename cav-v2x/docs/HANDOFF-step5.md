# Handoff: CAV V2X testbed, step 5 onward

Written 2026-12-09 by Claude (chat mode, read-only access, could not run anything).
For Claude Code continuing the work with a shell and the Unity MCP bridge.

**First action:** copy this file to `~/Code/cav-v2x/docs/HANDOFF-step5.md` and the
step 5a files (section 4) into the repos. They live in a chat scratch folder that
may disappear.

Everything in section 4 is **untested**. Nothing has been compiled, built or run.

> **Status update, 2026-12-09 (later):** sections 5.A and 5.B are done. Step 5a is installed and
> verified closed-loop, driving through AWSIM's Autoware control topics instead of `EgoRouteDriver`.
> The ego limits were measured and caveat 1 is resolved: merge-ahead overrides the corner speed.
> The record of this work is the guide, step 05 part A, and bring-up Issues 15–17. Next are 5.C–E.
> Section 4's description of `EgoRouteDriver` and `/cav/ego/accel_cmd` is superseded.

---

## 1. The project

MSc thesis, Shiraz University of Technology, Alireza Davoodi, supervisor Dr. Omid Boushehrian:
*"Proposing a model for enhancing fault tolerance in connected autonomous vehicle environments"*.

- **Baseline paper:** Wang, Avedisov, Molnár, Sakr, Altintas, Orosz, "Conflict Analysis for
  Cooperative Maneuvering With Status and Intent Sharing via V2X Communication", IEEE T-IV
  8(2):1105–1118, 2023. PDF at `~/Downloads/Conflict_Analysis_for_Cooperative_Maneuvering_.pdf`.
- **Proposal (Persian):** `~/Downloads/Alireza Davoodi Proposal.docx`. It is also exported as a PDF.
- **Gap:** Wang assumes every status/intent message is honest. The thesis drops that
  assumption: messages may be Byzantine.

**The user's current plan:**
1. Build the connected-vehicle environment first (this handoff).
2. Then an "improved GNN" to detect or neutralise attacks.

**The GNN is not in the proposal.** The proposal's method is three steps:
1. Trust score, from sensor cross-check, temporal consistency and a lightweight BFT-style local consensus.
2. Trust-weighted conflict charts.
3. Resilient action: merge ahead, merge behind, or hold/wait.

A GNN fits most naturally as the local-consensus step, with vehicles as nodes and messages
or links as edges. It is a change of method, and the user was advised to confirm it with the
supervisor. Design the environment so it produces graph data either way.

**Proposal vs paper: issues already flagged to the user.** Don't repeat them in code.

- The proposal describes p1/p2/q1/q2 as lead/rear vehicle positions. They are bounds on the
  ego's distance r2: p for merge ahead, q for merge behind.
- Trusted intent grows **both** green and red (Theorem 2). Distrusted intent bottoms out at
  the status-only chart, built from physical limits. Only distrusted *status* needs an
  independent channel.
- Merge-behind is not an unconditional fallback: it needs Q green and a true status. Rule (23)
  gives no action in yellow or red, so hold/wait is the real fallback.
- The proposal attributes a multi-vehicle extension to this paper; the paper only lists it as
  future work.
- Intent duration: the proposal's example uses Δt = 5 s, while the paper assumes the intent
  lasts until the remote clears the zone.
- The US-23 trajectory is not public, so Table II (13.58 / 10.45 / 10.31 / 7.07 s) cannot be
  reproduced exactly. Don't tune runs to hit it.
- The proposal still mentions SUMO/Veins/CARLA in places; AWSIM is the decided simulator.

Settled architecture decisions:
- One ego plus NPCs that emit V2X; never several Autoware instances (15 GiB RAM).
- AWSIM on URP; HDRP renders black on this machine.
- Research logic in Python; Unity C# only as adapters.

---

## 2. Where things are

| Path | What |
|---|---|
| `~/Code/awsim/cav-v2x` | **Research code.** ROS 2 Humble colcon workspace, run in Docker. Since 2026-12-09 a subfolder of the AWSIM repo (merged with history via `git subtree`); `~/Code/cav-v2x` is a symlink to it. Commit from `~/Code/awsim`; remote `mine` = github.com/alireza-da/awsim-thesis (public). |
| `~/Code/cav-v2x/docs/cav-v2x-guide.html` | **Living build guide, the source of truth for steps 0–4.** Read it first. Its header says to republish it after every step. |
| `~/Code/cav-v2x/docs/awsim-bringup.html` | Platform bug log (Issues 01–14). |
| `~/Code/awsim` | AWSIM v2.0.1, Unity 6000.0.61f1, Shinjuku map. |
| `~/Code/awsim/Assets/CavV2X/` | `ActorStatePublisher` (ground truth → `/awsim/ground_truth/actors`, 20 Hz) and `NpcPlanPublisher` (NPC plans → `/awsim/ground_truth/plans`, 5 Hz). |
| `~/Code/awsim/Assets/ClaudeBridge/` | Unity MCP bridge server and `EgoRouteDriver` (pure pursuit). **Gitignored: not versioned.** |
| `~/Code/awsim/HANDOFF.md` | Older bring-up handoff (Aug/Oct). Machine facts and gotchas are still valid; its "no V2X code exists" is outdated. |
| `~/Code/claude/unity-mcp/unity_mcp_server.py` | MCP server for the bridge (port 17932), registered in `~/Code/claude/.mcp.json`. |
| `~/autoware_data/maps/Shinjuku-Map/map/` | lanelet2 map; `dev.sh` mounts it at `/map`. |

Commands:

```
cd ~/Code/cav-v2x
./build.sh [--clean]          # msgs in ros:humble-ros-base, Python in the Autoware runtime image
./dev.sh                      # ROS 2 shell on AWSIM's DDS domain
./dev.sh "cd src/cav_v2x && python3 -m pytest -q test"
./dev.sh ros2 launch cav_v2x testbed.launch.py [record:=true] [attack:=<name> attacker_fraction:=0.3]
```

---

## 3. State before step 5 (verified by reading code on 2026-12-09)

Guide steps 0–3 and 4A are done; 4B is "in progress" but its code is complete.

```
/awsim/ground_truth/actors ─► obu_emulator ─► /v2x/obu ─► attack_injector ─► /v2x/tx ─► channel_emulator ─► /v2x/rx/<receiver>/{status,intent}
                                                                └─► /v2x/ground_truth/labels  (never delivered)
```

- **Messages (`cav_v2x_msgs`):**
  - `V2xStatus` and `V2xIntent`: every field is a claim.
  - `V2xTransmission`: the physical transmitter, which is ground truth used only by the
    channel, plus `targets` for equivocation.
  - `AttackLabel`: VeReMi numbering, plus 101 `intent_shift` and 102 `intent_equivocation`.
- **Pure modules:**
  - `conflict.py`: Wang Appendix B, verified with 0 disagreements against direct simulation.
    Extensions: v_min,1 = 0, per-vehicle s1/s2, a remote that is already through.
  - `lanemap.py`: lanelet2 → swept-path conflict zones.
  - `intent_policy.py`: plan + released intent; honest senders still break it about 6.9% of the time.
  - `channel_model.py`, `attacks.py`.
- **Tools:** `conflict_baseline.py` (0 red claims contradicted on honest traffic), `attack_impact.py`
  (LURE/BLOCK; `intent_shift` gives 11% lures and 0 blocks), `check_*.py`, `traffic_health.py`.
- **Scene:** `AutowareSimulationURPDense.unity` has 30 NPCs and both CavV2X publishers.
- **Measured urban limits:** a ∈ [−3.5, 3.5] m/s², v ∈ [0, 17] m/s.
  - NPC emergency braking reaches 20 m/s².
  - Dense traffic gave 111 contradicted states at −3.5 and 0 at −20.5.

**Gap that step 5 fills:** nothing listened on `/v2x/rx/ego/*`, so the ego was not a connected vehicle.

---

## 4. Step 5a: written but untested

Source: `/home/dexture/.config/Claude-3p/local-agent-mode-sessions/a0fee9fa/0704460f/79ee6fc5/outputs/cav-v2x-step5/`
The layout mirrors the repos.

| File | Destination | What |
|---|---|---|
| `src/cav_v2x/cav_v2x/controller.py` | cav-v2x | Wang (35)–(39): merge ahead = a_max; merge behind = arrive at the zone edge at t_q1 (Case 1 stop, Case 2.1/2.2). Adds HOLD (stop at the edge) when (23) gives no decision, clamped at a_min (not a guarantee). t_q1 = ∞ → stop. `margin` stops short of the edge. |
| `src/cav_v2x/cav_v2x/neighbors.py` | cav-v2x | Receiver-side claim table: newest status/intent per claimed sender; counters `gaps`, `not_newer`, `malformed`; dead reckoning; intent validity window. |
| `src/cav_v2x/cav_v2x/route.py` | cav-v2x | `EgoRoute` (lane sequence + arc length); `branches()` (every path the remote may take within the horizon); `encounters()` → Wang (r1, s1, r2, s2) per zone, nearest to the ego first; `straight_route()` fallback. |
| `src/cav_v2x/cav_v2x/ego_app.py` | cav-v2x | Node, described below. |
| `src/cav_v2x/test/test_controller.py`, `test_neighbors_and_route.py` | cav-v2x | Controller against paper cases plus 20k random checks that it never arrives before t_q1. Route tests use a hand-built fake map, so lanelet2 isn't needed. |
| `src/cav_v2x/setup.py`, `package.xml` | cav-v2x | + `ego_app` entry point, + `std_msgs` dependency. |
| `src/cav_v2x/launch/testbed.launch.py` | cav-v2x | + `ego_app` node (launch arg `ego_app:=false` disables it); records `(v2x\|cav)/.*`. |
| `tools/ego_route.py` | cav-v2x | Prints the lanelet ids the ego actually drove in a bag → `route_lanelets`. |
| `awsim/Assets/ClaudeBridge/Runtime/EgoRouteDriver.cs` | awsim | Acceleration cap, described below. |

**`ego_app`, the trusting ego (the paper's ego, i.e. the baseline to beat):**

- **Inputs:** `/v2x/rx/ego/{status,intent}` (claims only), plus the ego's **own** entry of
  `/awsim/ground_truth/actors` as perfect localisation. It must never read other actors'
  ground truth, `/v2x/tx`, `/v2x/obu` or labels.
- **Each tick (10 Hz, sim time):**
  1. Take fresh neighbours (status ≤ 0.5 s old) and dead-reckon them to now.
  2. Lane-match each one's claimed pose and find the encounters on the ego route.
  3. Run `classify()` with the intent if it is valid now and lies within the physical limits; otherwise status-only.
  4. Compute `command()` per pair; the lowest acceleration wins.
- **Ticks flagged `incompatible`:** some pair required merge ahead, but the winning command
  is below full throttle. These are flagged, not resolved; joint feasibility is open.
- **Outputs:**
  - `/cav/ego/decision` (`std_msgs/String`): one JSON per tick, with every pair's
    r1, v1, r2, s1, s2, P, Q, p1, p2, q1, q2, tq1, action, accel and age.
  - `/cav/ego/accel_cmd` (`std_msgs/Float64`).
- **Parameters:**
  - `route_lanelets`: if unset, a straight-ahead fallback is used, which may differ from the driven route.
  - Remote limits: −3.5 / 3.5 / 17.
  - **Ego limits −4 / 1.5 / 8: placeholders**, still to be measured.
  - Also: `stop_margin_m` 2, `horizon_m` 100, `use_intent`.

**`EgoRouteDriver` acceleration cap** (chosen by the user as the option with the fewest changes):

- Steering is unchanged.
- It subscribes to `/cav/ego/accel_cmd` lazily on the first `UpdateInputs` (reliable, volatile,
  depth 1) and applies `min(own pure-pursuit accel, cap)`.
- The ROS callback only stores the value and bumps a counter (`Interlocked`); Unity time is read on the main thread.
- **Before the first cap arrives:** legacy behaviour, so the old demo still works without Python.
- **No cap for more than 0.5 s after that:** brake at −3 m/s².
- Ignored when finished or parked.
- Verified by reading: `std_msgs_assembly.dll` and the float64 native libraries ship in
  `Assets/Ros2ForUnity/Plugins`, and ClaudeBridge has no asmdef, so it compiles into
  Assembly-CSharp with ROS2 references available.

**Known caveats in 5a:**
1. **Corner speed:** the driver slows to 4.5 m/s in corners, which breaks merge-ahead's "full
   throttle to v_max" assumption for zones in corners. Fix one of two ways:
   - set `ego_v_max` ≤ corner speed, or
   - make merge-ahead override the corner limit, or
   - pick routes that go straight through their zones.
2. **Ego limits are placeholders.**
3. **No car-following:** a remote on the ego's own lane produces no zone.
4. **Stopped remotes:** with v_min,1 = 0, a remote waiting at a red light makes the ego wait
   (t_q1 = ∞). Right-of-way and signals are not modelled.
5. **Several remotes:** each pair is analysed alone and the minimum wins; incompatibilities are only flagged.
6. **Unity frame timing:** sim time advances in render-frame jumps of about 18 ms, so
   end-to-end V2X latency is about 20 ms at best.

---

## 5. What to do next, in order

**A. Install and verify 5a.**
1. Copy the files.
2. Run `./build.sh` and the pytest suite.
3. Over the Unity bridge: `refresh`, then check `~/.config/unity3d/Editor.log` for `error CS`.
   The bridge's `logs` misses errors during a domain reload.
4. Play the Dense scene. Expect `[EgoRouteDriver] acceleration cap from /cav/ego/accel_cmd`.
5. Run the launch with `record:=true`, and `ros2 topic echo /cav/ego/decision`.
6. Stop the launch mid-drive and expect braking within 0.5 s.
7. Fix whatever breaks.
8. Run `tools/ego_route.py` on the bag and put the ids into `config/testbed.yaml` under `ego_app.ros__parameters.route_lanelets`.

**B. Measure the ego's limits.** Record a run and compute the Lexus's achieved a_max, a_min
and v_max under the driver from `/vehicle/status/velocity_status` or ground truth. Set the
`ego_*` parameters accordingly. Resolve caveat 1.

**C. Honest closed-loop experiment.** Write a validator in the style of `check_*.py`, run on several seeds, that reports:
- actual conflicts (both bodies in a zone at once)
- minimum separation and TTC
- decision distribution and `incompatible` ticks
- maneuver execution time per zone
- status-only vs intent (`use_intent:=false`)

The guide's own open item says the dangerous direction can only be tested with the ego
acting on the charts. This is that test.

**D. Attacked runs with the trusting ego.** Use `intent_shift`, `const_pos_offset` and
`ghost_sybil` at 0.1 / 0.3 attacker fractions. Show that lures turn into real conflicts or
near-misses. This is the "no defence" row of the thesis results table.

**E. Multiple receivers.** `channel_emulator.receivers` is a static list of names, but NPC
ids are spawn-dynamic. Add a mode such as `receivers: ["*"]` or `"npc*"` that gives every
present station an inbox. Either way, keep the attack injector's equivocation targets
consistent with it. This is needed for:
- `intent_equivocation`, which currently degenerates to a shift with one receiver
- local consensus
- GNN edges

Watch the cost: about N² links per transmission round. Measure the CPU.

**F. Graph dataset export (for the GNN).** An offline tool: bag → per-tick graphs.
- **Nodes:** claimed sender ids, including ghosts.
- **Node features:** only what a receiver can know — claimed kinematics and intent, plus
  consistency features: status vs own intent, kinematic plausibility, gaps / not_newer,
  claimed pose off-lane, and disagreement between receivers.
- **Edges:** who heard whom (receiver views), plus spatial proximity of claims.
- **Labels:** from `AttackLabel`, joined on (sender, kind, msg_count, stamp, targets), and stored in a separate file.
- **Splits:** by run or seed, never by tick (leakage).
- Honest senders break their intents about 7% of the time and NPCs brake at up to 20 m/s²,
  so features must not treat that as malice.

**G. Baselines before the GNN.**
- F2MD-style plausibility checks.
- The proposal's simple trust score.

**H. Defence.** GNN or trust score → per-sender confidence → widen that sender's intent
envelope toward the physical limits, or distrust its status, before `classify()`. Insert it
between `NeighborTable` and the charts in `ego_app`. Recompute the boundaries; never shift
them by hand.

---

## 6. Conventions to keep (from the repo)

- Pure ROS-free modules with pytest tests; thin nodes; sim time everywhere; seeded RNG in YAML.
- Ground truth and labels never reach receiver-side code. Simulator truth may be used to
  evaluate, never as "sensor" evidence for detection.
- Each step ends with a `tools/check_*.py` validator that prints numbers, then a section in
  `docs/cav-v2x-guide.html`: what was added, design decisions, a validation table, and problems hit.
- New AWSIM entities follow `Initialize/OnUpdate/OnFixedUpdate`; read AWSIM internals by
  reflection rather than editing upstream.

## 7. Gotchas (do not re-debug)

- **Scenes and launching:**
  - Never open the HDRP scene `AutowareSimulationDemo.unity`. Use the URP or Dense scene.
  - Launch Unity via `~/Unity/Hub/Editor/6000.0.61f1/Editor/Unity` (the wrapper that sets the DDS env). No host ROS sourced in that shell.
  - The first shader compile takes tens of minutes at high CPU; don't kill it.
- **Compiling and Play mode:**
  - Don't add or modify C# while Play is running; the domain reload kills the session.
  - Check `Editor.log` for `error CS`.
  - Scene edits made during Play are discarded.
- **Startup problems:**
  - Stale lockfile: `pgrep -x Unity || rm -f ~/Code/awsim/Temp/UnityLockfile`.
  - NVIDIA driver/module mismatch after apt upgrades: compare `/proc/driver/nvidia/version` with `nvidia-smi`, then reboot.
- **Simulator behaviour:**
  - AWSIM traffic deadlocks in long Play sessions. Check bags with `tools/traffic_health.py` and restart Play.
  - The AWSIM root GameObject is misspelled `AutowreSimulationDemo` (upstream).
- **Tooling:**
  - rosbag2 loses about 0.05% of `/v2x/obu` in dense runs, on the recorder side.
  - `docker` may need `sg docker -c "..."`.
  - Dense 10-minute bags are about 660 MB, and disk is tight (about 29 GB free). Prune old bags.
- **Machine:** i5-14600KF, 15 GiB RAM + 15 GiB swap, RTX 4060 8 GB, Ubuntu 22.04, X11.
