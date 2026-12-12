# Handoff: CAV V2X testbed, step 5 onward

This note hands over the connected autonomous vehicle (CAV) vehicle-to-everything (V2X) testbed
from step 5 onward. It was written on 2026-12-09 by Claude (chat mode, read-only access, without
the ability to run anything) for Claude Code, which continues the work with a shell and the Unity
Model Context Protocol (MCP) bridge.

First action: copy this file to `~/Code/cav-v2x/docs/HANDOFF-step5.md` and the step 5a files
(Section 4) into the repositories. They are stored in a chat scratch folder that may disappear.

Everything in Section 4 is untested. Nothing has been compiled, built or run.

> Status update, 2026-12-09 (later): Sections 5.A and 5.B are complete. Step 5a was installed and
> verified in closed loop, driving through the Autoware control topics of AWSIM instead of
> `EgoRouteDriver`. The ego limits were measured, and caveat 1 is resolved: merge-ahead overrides
> the corner speed. This work is recorded in the testbed report (`reports/cav-v2x-testbed.tex`, step 5A) and in the
> platform note (`reports/awsim-platform-issues.tex`), Issues 15–17. The next steps are 5.C–5.E. The description of `EgoRouteDriver` and
> `/cav/ego/accel_cmd` in Section 4 is superseded.
>
> Status update, 2026-12-09 (latest): Section 5.C is complete in two parts. Part 1 (no signal
> information, 8 runs of 110 s) gave 88 interactions and no conflicts, but 4 runs did not complete the
> route at the junction of lanelet 345; 3 of them deadlocked (standstill of 20 s or more). The
> committed validator (2e6c1533) reproduces these totals. Part 2 enabled V2I in the Dense scene (`_useV2i` 1, topic
> `/v2x/traffic_signals`) and made the ego signal-aware (`signals.py`); 8 runs of 300 s passed 24 of 24
> checks with 248 interactions, no conflicts, no red runs and no deadlock. V2I is trusted, and a remote
> facing red is assumed not to enter: both matter for the threat model of 5.D and 5.H. The part 2 code
> is commit 2e6c1533. See the testbed report, Sections IV-H, V-H and V-I.
> The next step is 5.D.
>
> Status update, 2026-12-12: Section 5.D is complete (commits c208f4a3 and d9edc512). Its hypothesis
> did not hold: in 24 attacked runs (intent_shift, const_pos_offset, ghost_sybil at 0.1 and 0.3)
> there were 638 interactions and no conflicts; ghosts instead blocked the ego (4 of 8 routes under
> ghost_sybil). Targeted lure runs with every NPC lying (5D-L, bags l5_*) also gave no conflicts, and
> the lies hardly changed the decisions. Runner `tools/run_experiment.sh`; configs in
> `config/experiments/`. See the testbed report, Sections V-J and V-K.
>
> Status update, 2026-12-12 (later): Section 5.E is complete (commits 415edb49 and 4da60288).
> `receivers: ["*"]` makes every present station a receiver; equivocation now has real targets. With
> all receivers the channel evaluates 31 times as many links and uses about 64% of one core (70% under
> equivocation), and the ego's decisions are unchanged. Only the ego's inbox is recorded. See the
> testbed report, Sections IV-I and V-L, and `EXPERIMENTS.md` (batch e5). The next step is 5.F.

---

## 1. The project

The project is an MSc thesis at Shiraz University of Technology by Alireza Davoodi, supervised by
Dr. Omid Boushehrian, entitled *"Proposing a model for enhancing fault tolerance in connected
autonomous vehicle environments"*.

- Baseline paper: H. M. Wang et al., "Conflict Analysis for Cooperative Maneuvering With Status
  and Intent Sharing via V2X Communication" [1]. The PDF is at
  `~/Downloads/Conflict_Analysis_for_Cooperative_Maneuvering_.pdf`.
- Proposal (Persian): `~/Downloads/Alireza Davoodi Proposal.docx`. It is also exported as a PDF.
- Gap: Wang et al. [1] assume that every status and intent message is honest. The thesis drops
  that assumption: messages may be Byzantine.

### 1.1 The user's current plan

1. Build the connected-vehicle environment first (this handoff).
2. Then develop an "improved GNN", where GNN denotes a graph neural network, to detect or
   neutralise attacks.

### 1.2 The GNN and the proposal

The GNN is not part of the proposal. The method of the proposal consists of three steps:

1. Trust score, from sensor cross-check, temporal consistency and a lightweight local consensus
   in the style of Byzantine fault tolerance (BFT).
2. Trust-weighted conflict charts.
3. Resilient action: merge ahead, merge behind, or hold/wait.

A GNN fits most naturally as the local-consensus step, with vehicles as nodes and messages or
links as edges. It is a change of method, and the user was advised to confirm it with the
supervisor. Design the environment so that it produces graph data in either case.

### 1.3 Differences between the proposal and the paper already flagged to the user

Do not repeat these errors in code.

- The proposal describes p1/p2/q1/q2 as lead/rear vehicle positions. They are bounds on the
  ego's distance r2: p for merge ahead, q for merge behind.
- Trusted intent grows both green and red (Theorem 2 in [1]). Distrusted intent bottoms out at
  the status-only chart, built from physical limits. Only distrusted status needs an independent
  channel.
- Merge-behind is not an unconditional fallback: it needs Q green and a true status. Rule (23)
  gives no action in yellow or red, so hold/wait is the actual fallback.
- The proposal attributes a multi-vehicle extension to this paper; the paper only lists it as
  future work.
- Intent duration: the example in the proposal uses Δt = 5 s, whereas the paper assumes that
  the intent lasts until the remote clears the zone.
- The US-23 trajectory is not public, so Table II of the baseline paper [1]
  (13.58 / 10.45 / 10.31 / 7.07 s) cannot be reproduced exactly. Do not tune runs to match it.
- The proposal still mentions SUMO, Veins [2] and CARLA in places; AWSIM [3] is the chosen
  simulator.

### 1.4 Settled architecture decisions

- One ego plus non-player characters (NPCs) that emit V2X messages; never several Autoware [4]
  instances (15 GiB RAM).
- AWSIM runs on the Universal Render Pipeline (URP); the High Definition Render Pipeline (HDRP)
  renders black on this machine.
- Research logic is written in Python; Unity [5] C# is used only for adapters.

---

## 2. Locations

### 2.1 Paths

Table I lists where the code, data and documents are stored.

Table I: Paths of code, data and documents.

| Path | Content |
|---|---|
| `~/Code/awsim/cav-v2x` | Research code: a ROS 2 [6] Humble colcon workspace, run in Docker. Since 2026-12-09 it has been a subfolder of the AWSIM repository (merged with history via `git subtree`); `~/Code/cav-v2x` is a symbolic link to it. Commit from `~/Code/awsim`; the remote `mine` is github.com/alireza-da/fault-tolerant-cav (public). |
| `~/Code/cav-v2x/docs/reports/cav-v2x-testbed.tex` | Technical report (IEEEtran), the source of truth for all steps; it replaced the HTML build guide `cav-v2x-guide.html` (removed 2026-12-09, available in git history). Read it first. |
| `~/Code/cav-v2x/docs/reports/awsim-platform-issues.tex` | Platform technical note (Issues 01–19); it replaced `awsim-bringup.html`. |
| `~/Code/awsim` | AWSIM v2.0.1, Unity 6000.0.61f1, Shinjuku map. |
| `~/Code/awsim/Assets/CavV2X/` | `ActorStatePublisher` (ground truth → `/awsim/ground_truth/actors`, 20 Hz) and `NpcPlanPublisher` (NPC plans → `/awsim/ground_truth/plans`, 5 Hz). |
| `~/Code/awsim/Assets/ClaudeBridge/` | Unity MCP bridge server and `EgoRouteDriver` (pure pursuit [7]). The folder is gitignored and therefore not versioned. |
| `~/Code/awsim/HANDOFF.md` | Older bring-up handoff (August/October). Its machine facts and known pitfalls remain valid; its statement that "no V2X code exists" is outdated. |
| `~/Code/claude/unity-mcp/unity_mcp_server.py` | MCP server for the bridge (port 17932), registered in `~/Code/claude/.mcp.json`. |
| `~/autoware_data/maps/Shinjuku-Map/map/` | lanelet2 [8] map; `dev.sh` mounts it at `/map`. |

### 2.2 Commands

Listing 1 gives the commands for building, testing and launching the testbed.

Listing 1: Build, test and launch commands.

```
cd ~/Code/cav-v2x
./build.sh [--clean]          # msgs in ros:humble-ros-base, Python in the Autoware runtime image
./dev.sh                      # ROS 2 shell on AWSIM's DDS domain
./dev.sh "cd src/cav_v2x && python3 -m pytest -q test"
./dev.sh ros2 launch cav_v2x testbed.launch.py [record:=true] [attack:=<name> attacker_fraction:=0.3]
```

---

## 3. State before step 5 (verified by reading code on 2026-12-09)

Guide steps 0–3 and 4A are complete; step 4B is "in progress", but its code is complete.

### 3.1 Data flow

Listing 2 shows the message flow. `obu_emulator` emulates the on-board unit (OBU) of each
station.

Listing 2: V2X message flow before step 5.

```
/awsim/ground_truth/actors ─► obu_emulator ─► /v2x/obu ─► attack_injector ─► /v2x/tx ─► channel_emulator ─► /v2x/rx/<receiver>/{status,intent}
                                                                └─► /v2x/ground_truth/labels  (never delivered)
```

### 3.2 Components

- Messages (`cav_v2x_msgs`):
  - `V2xStatus` and `V2xIntent`: every field is a claim.
  - `V2xTransmission`: the physical transmitter, which is ground truth used only by the
    channel, plus `targets` for equivocation.
  - `AttackLabel`: VeReMi [9] numbering, plus 101 `intent_shift` and 102 `intent_equivocation`.
- Pure modules:
  - `conflict.py`: Appendix B of Wang et al. [1], verified with 0 disagreements against direct
    simulation. Extensions: v_min,1 = 0, per-vehicle s1/s2, and a remote that is already through.
  - `lanemap.py`: lanelet2 → swept-path conflict zones.
  - `intent_policy.py`: plan + released intent; honest senders still break it about 6.9% of the
    time.
  - `channel_model.py`, `attacks.py`.
- Tools: `conflict_baseline.py` (0 red claims contradicted on honest traffic), `attack_impact.py`
  (LURE/BLOCK; `intent_shift` gives 11% lures and 0 blocks), `check_*.py`, `traffic_health.py`.
- Scene: `AutowareSimulationURPDense.unity` has 30 NPCs and both CavV2X publishers.
- Measured urban limits: a ∈ [−3.5, 3.5] m/s², v ∈ [0, 17] m/s.
  - NPC emergency braking reaches 20 m/s².
  - Dense traffic gave 111 contradicted states at −3.5 and 0 at −20.5.

### 3.3 Gap that step 5 fills

Nothing listened on `/v2x/rx/ego/*`, so the ego was not a connected vehicle.

---

## 4. Step 5a: written but untested

Source: `/home/dexture/.config/Claude-3p/local-agent-mode-sessions/a0fee9fa/0704460f/79ee6fc5/outputs/cav-v2x-step5/`.
The layout mirrors the repositories. Table II lists the files.

Table II: Step 5a files and their destinations.

| File | Destination | Content |
|---|---|---|
| `src/cav_v2x/cav_v2x/controller.py` | cav-v2x | Equations (35)–(39) of [1]: merge ahead = a_max; merge behind = arrive at the zone edge at t_q1 (Case 1 stop, Case 2.1/2.2). Adds HOLD (stop at the edge) when (23) gives no decision, clamped at a_min (not a guarantee). t_q1 = ∞ → stop. `margin` stops short of the edge. |
| `src/cav_v2x/cav_v2x/neighbors.py` | cav-v2x | Receiver-side claim table: newest status/intent per claimed sender; counters `gaps`, `not_newer`, `malformed`; dead reckoning; intent validity window. |
| `src/cav_v2x/cav_v2x/route.py` | cav-v2x | `EgoRoute` (lane sequence + arc length); `branches()` (every path the remote may take within the horizon); `encounters()` → (r1, s1, r2, s2) in the notation of [1] per zone, nearest to the ego first; `straight_route()` fallback. |
| `src/cav_v2x/cav_v2x/ego_app.py` | cav-v2x | Node, described in Section 4.1. |
| `src/cav_v2x/test/test_controller.py`, `test_neighbors_and_route.py` | cav-v2x | Controller against paper cases plus 20 000 random checks that it never arrives before t_q1. Route tests use a hand-built fake map, so lanelet2 is not needed. |
| `src/cav_v2x/setup.py`, `package.xml` | cav-v2x | + `ego_app` entry point, + `std_msgs` dependency. |
| `src/cav_v2x/launch/testbed.launch.py` | cav-v2x | + `ego_app` node (launch arg `ego_app:=false` disables it); records `(v2x\|cav)/.*`. |
| `tools/ego_route.py` | cav-v2x | Prints the lanelet ids the ego actually drove in a bag → `route_lanelets`. |
| `awsim/Assets/ClaudeBridge/Runtime/EgoRouteDriver.cs` | awsim | Acceleration cap, described in Section 4.2. |

### 4.1 `ego_app`: the trusting ego

`ego_app` implements the trusting ego, that is, the ego of the paper [1] and the baseline that
the thesis must outperform.

- Inputs: `/v2x/rx/ego/{status,intent}` (claims only), plus the ego's own entry of
  `/awsim/ground_truth/actors` as perfect localisation. It must never read the ground truth of
  other actors, `/v2x/tx`, `/v2x/obu` or labels.
- Each tick (10 Hz, simulation time):
  1. It takes fresh neighbours (status ≤ 0.5 s old) and dead-reckons them to the current time.
  2. It lane-matches the claimed pose of each neighbour and finds the encounters on the ego
     route.
  3. It runs `classify()` with the intent if the intent is valid at that time and lies within
     the physical limits; otherwise it runs status-only.
  4. It computes `command()` per pair; the lowest acceleration wins.
- Ticks flagged `incompatible`: some pair requires merge ahead, but the winning command is below
  full throttle. These ticks are flagged, not resolved; joint feasibility remains open.
- Outputs:
  - `/cav/ego/decision` (`std_msgs/String`): one JSON object per tick, with every pair's
    r1, v1, r2, s1, s2, P, Q, p1, p2, q1, q2, tq1, action, accel and age.
  - `/cav/ego/accel_cmd` (`std_msgs/Float64`).
- Parameters:
  - `route_lanelets`: if unset, a straight-ahead fallback is used, which may differ from the
    driven route.
  - Remote limits (a_min [m/s²] / a_max [m/s²] / v_max [m/s]): −3.5 / 3.5 / 17.
  - Ego limits (a_min [m/s²] / a_max [m/s²] / v_max [m/s]) −4 / 1.5 / 8: placeholders, still to be measured. (Since measured and set to −4 / 2.5 / 8; see the status update.)
  - Further parameters: `stop_margin_m` 2, `horizon_m` 100, `use_intent`.

### 4.2 `EgoRouteDriver` acceleration cap

The user chose the acceleration cap as the option with the fewest changes.

- Steering is unchanged.
- The driver subscribes to `/cav/ego/accel_cmd` lazily on the first `UpdateInputs`
  (quality of service (QoS): reliable, volatile, depth 1) and applies
  `min(own pure-pursuit accel, cap)`.
- The ROS callback only stores the value and increments a counter (`Interlocked`); Unity time is
  read on the main thread.
- Before the first cap arrives, the driver keeps its legacy behaviour, so the old demonstration
  still works without Python.
- If no cap arrives for more than 0.5 s after that, the driver brakes at −3 m/s².
- The cap is ignored when the driver is finished or parked.
- Verified by reading: `std_msgs_assembly.dll` and the float64 native libraries ship in
  `Assets/Ros2ForUnity/Plugins`, and ClaudeBridge has no asmdef, so it compiles into
  Assembly-CSharp with ROS2 references available.

### 4.3 Known caveats in 5a

1. Corner speed: the driver slows to 4.5 m/s in corners, which breaks the "full throttle to
   v_max" assumption of merge-ahead for zones in corners. Fix it in one of three ways:
   - set `ego_v_max` ≤ corner speed, or
   - make merge-ahead override the corner limit, or
   - pick routes that go straight through their zones.

   Resolution: superseded by the Python tracker; merge-ahead now overrides the corner speed (the second option).
2. Ego limits: the ego limits are placeholders.
3. No car-following: a remote on the ego's own lane produces no zone.
4. Stopped remotes: with v_min,1 = 0, a remote waiting at a red light makes the ego wait
   (t_q1 = ∞). Right-of-way and signals are not modelled.
5. Several remotes: each pair is analysed alone and the minimum wins; incompatibilities are only
   flagged.
6. Unity frame timing: simulation time advances in render-frame jumps of about 18 ms, so
   end-to-end V2X latency is about 20 ms at best.

---

## 5. Next steps, in order

### 5.A Install and verify 5a

1. Copy the files.
2. Run `./build.sh` and the pytest suite.
3. Over the Unity bridge, issue `refresh`, then check `~/.config/unity3d/Editor.log` for
   `error CS`. The `logs` command of the bridge misses errors during a domain reload.
4. Play the Dense scene. Expect `[EgoRouteDriver] acceleration cap from /cav/ego/accel_cmd`.
5. Run the launch with `record:=true`, and `ros2 topic echo /cav/ego/decision`.
6. Stop the launch mid-drive and expect braking within 0.5 s.
7. Fix any failures.
8. Run `tools/ego_route.py` on the bag and put the ids into `config/testbed.yaml` under
   `ego_app.ros__parameters.route_lanelets`.

### 5.B Measure the ego's limits

Record a run and compute the achieved a_max, a_min and v_max of the Lexus under the driver from
`/vehicle/status/velocity_status` or ground truth. Set the `ego_*` parameters accordingly.
Resolve caveat 1.

### 5.C Honest closed-loop experiment

Write a validator in the style of `check_*.py` that reports the following, and run it on several
seeds:

- actual conflicts (both bodies in a zone at once)
- minimum separation and time to collision (TTC) [10]
- decision distribution and `incompatible` ticks
- maneuver execution time per zone
- status-only versus intent (`use_intent:=false`)

An open item in the build guide stated that the dangerous direction can only be tested with the ego
acting on the charts. This experiment is that test.

### 5.D Attacked runs with the trusting ego

Use `intent_shift`, `const_pos_offset` and `ghost_sybil` at 0.1 / 0.3 attacker fractions. Show
that lures turn into real conflicts or near-misses. This is the "no defence" row of the thesis
results table.

### 5.E Multiple receivers

`channel_emulator.receivers` is a static list of names, but NPC ids are spawn-dynamic. Add a
mode such as `receivers: ["*"]` or `"npc*"` that gives every present station an inbox. In either
case, keep the equivocation targets of the attack injector consistent with it. This is needed
for:

- `intent_equivocation`, which currently degenerates to a shift with one receiver
- local consensus
- GNN edges

Monitor the cost: about N² links per transmission round. Measure the CPU usage.

### 5.F Graph dataset export (for the GNN)

An offline tool: bag → per-tick graphs.

- Nodes: claimed sender ids, including ghosts.
- Node features: only what a receiver can know — claimed kinematics and intent, plus
  consistency features: status versus own intent, kinematic plausibility, gaps / not_newer,
  claimed pose off-lane, and disagreement between receivers.
- Edges: who heard whom (receiver views), plus spatial proximity of claims.
- Labels: from `AttackLabel`, joined on (sender, kind, msg_count, stamp, targets), and stored in
  a separate file.
- Splits: by run or seed, never by tick (leakage).
- Honest senders break their intents about 7% of the time and NPCs brake at up to 20 m/s², so
  features must not treat that as malice.

### 5.G Baselines before the GNN

- Plausibility checks in the style of F2MD [11].
- The simple trust score of the proposal.

### 5.H Defence

GNN or trust score → per-sender confidence → widen the intent envelope of that sender toward the
physical limits, or distrust its status, before `classify()`. Insert it between `NeighborTable`
and the charts in `ego_app`. Recompute the boundaries; never shift them by hand.

---

## 6. Conventions to keep (from the repository)

- Pure ROS-free modules with pytest tests; thin nodes; simulation time everywhere; seeded random
  number generators in YAML.
- Ground truth and labels never reach receiver-side code. Simulator truth may be used for
  evaluation, never as "sensor" evidence for detection.
- Each step ends with a `tools/check_*.py` validator that prints numbers, then a section in
  `docs/reports/cav-v2x-testbed.tex`: what was added, design decisions, a validation table, and problems
  encountered (reported to the documentation session, which maintains `docs/`).
- New AWSIM entities follow `Initialize/OnUpdate/OnFixedUpdate`; read AWSIM internals by
  reflection rather than editing upstream.

## 7. Known pitfalls (do not debug again)

### 7.1 Scenes and launching

- Never open the HDRP scene `AutowareSimulationDemo.unity`. Use the URP or Dense scene.
- Launch Unity via `~/Unity/Hub/Editor/6000.0.61f1/Editor/Unity` (the wrapper that sets the
  Data Distribution Service (DDS) environment). Do not source the host ROS installation in that
  shell.
- The first shader compile takes tens of minutes at high CPU load; do not terminate it.

### 7.2 Compiling and Play mode

- Do not add or modify C# while Play mode is running; the domain reload terminates the session.
- Check `Editor.log` for `error CS`.
- Scene edits made during Play mode are discarded.

### 7.3 Startup problems

- Stale lockfile: `pgrep -x Unity || rm -f ~/Code/awsim/Temp/UnityLockfile`.
- NVIDIA driver/module mismatch after apt upgrades: compare `/proc/driver/nvidia/version` with
  `nvidia-smi`, then reboot.

### 7.4 Simulator behaviour

- AWSIM traffic deadlocks in long Play sessions. Check bags with `tools/traffic_health.py` and
  restart Play mode.
- The AWSIM root GameObject is misspelled `AutowreSimulationDemo` (upstream).

### 7.5 Tooling

- rosbag2 loses about 0.05% of `/v2x/obu` in dense runs, on the recorder side.
- `docker` may require `sg docker -c "..."`.
- Dense 10-minute bags are about 660 MB, and disk space is limited (about 29 GB free). Delete
  old bags.

### 7.6 Machine

- i5-14600KF, 15 GiB RAM + 15 GiB swap, RTX 4060 8 GB, Ubuntu 22.04, X11.

---

## References

[1] H. M. Wang, S. S. Avedisov, T. G. Molnár, A. H. Sakr, O. Altintas, and G. Orosz, "Conflict
analysis for cooperative maneuvering with status and intent sharing via V2X communication,"
*IEEE Trans. Intell. Veh.*, vol. 8, no. 2, pp. 1105–1118, Feb. 2023.

[2] C. Sommer, R. German, and F. Dressler, "Bidirectionally coupled network and road traffic
simulation for improved IVC analysis," *IEEE Trans. Mobile Comput.*, vol. 10, no. 1, pp. 3–15,
Jan. 2011.

[3] Autoware Foundation, "AWSIM: Open-source simulator for autonomous driving, version 2.0.1."
[Online]. Available: https://github.com/autowarefoundation/AWSIM (accessed 2026-12-09).

[4] S. Kato et al., "Autoware on board: Enabling autonomous vehicles with embedded systems," in
*Proc. ACM/IEEE 9th Int. Conf. Cyber-Physical Syst. (ICCPS)*, 2018, pp. 287–296.

[5] Unity Technologies, "Unity 6 (6000.0.61f1)." [Online]. Available: https://unity.com
(accessed 2026-12-09).

[6] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2:
Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, Art. no.
eabm6074, 2022.

[7] R. C. Coulter, "Implementation of the pure pursuit path tracking algorithm," Robotics Inst.,
Carnegie Mellon Univ., Pittsburgh, PA, USA, Tech. Rep. CMU-RI-TR-92-01, 1992.

[8] F. Poggenhans et al., "Lanelet2: A high-definition map framework for the future of automated
driving," in *Proc. 21st Int. Conf. Intell. Transp. Syst. (ITSC)*, 2018, pp. 1672–1679.

[9] J. Kamel, M. Wolf, R. W. van der Heijden, A. Kaiser, P. Urien, and F. Kargl, "VeReMi
extension: A dataset for comparable evaluation of misbehavior detection in VANETs," in *Proc.
IEEE Int. Conf. Commun. (ICC)*, Dublin, Ireland, 2020, pp. 1–6.

[10] J. C. Hayward, "Near-miss determination through use of a scale of danger," *Highway Res.
Rec.*, no. 384, pp. 24–34, 1972.

[11] J. Kamel, M. R. Ansari, J. Petit, A. Kaiser, I. Ben Jemaa, and P. Urien, "Simulation
framework for misbehavior detection in vehicular networks," *IEEE Trans. Veh. Technol.*,
vol. 69, no. 6, pp. 6631–6643, 2020.
