# Thesis documentation index

MSc thesis, Shiraz University of Technology — Alireza Davoodi, supervisor Dr. Omid Boushehrian:
*Proposing a model for enhancing fault tolerance in connected autonomous vehicle environments.*
Baseline: Wang et al., "Conflict Analysis for Cooperative Maneuvering With Status and Intent
Sharing via V2X Communication", IEEE T-IV 8(2), 2023. The thesis drops Wang's assumption that
V2X messages are honest and adds a trust-weighted conflict analysis.

Start here, then read the guide.

## Documents in this repo

| File | What it is | Updated when |
|------|------------|--------------|
| [cav-v2x-guide.html](cav-v2x-guide.html) | **Living build guide, the source of truth.** Architecture, progress table, one section per step with commands and verified results. | Every step or sub-step |
| [awsim-bringup.html](awsim-bringup.html) | Platform bug log: installing AWSIM + Autoware on Linux, and every platform issue hit since (Issues 01–14) with symptom, cause, fix. | A new platform issue is found |
| [HANDOFF-step5.md](HANDOFF-step5.md) | Handoff for step 5 onward: state on 2026-12-09, what step 5a added, what to do next, gotchas. | A new handoff is needed |
| [figures/](figures/) | Figures produced by the tools (`wang_charts.png`: Wang's conflict charts, step 3). | A tool produces a figure |

## Repository layout

Everything is in one git repo: **github.com/alireza-da/awsim-thesis**, branch `thesis/cav-v2x`
(public). It is AWSIM v2.0.1 (Unity 6000.0.61f1, URP, Shinjuku map) plus:

| Path | What |
|------|------|
| `cav-v2x/` | ROS 2 Humble colcon workspace, run in Docker via `./dev.sh` / `./build.sh`. Merged in with full history on 2026-12-09 (`git subtree`); it used to be its own repo at `~/Code/cav-v2x`, which is now a symlink here. |
| `cav-v2x/src/cav_v2x_msgs` | V2X message definitions. |
| `cav-v2x/src/cav_v2x` | OBU, channel, attack injector, ego app, Wang conflict analysis. |
| `cav-v2x/tools/` | Offline validators and analysis scripts run on recorded bags. |
| `cav-v2x/bags/` | Recorded runs (gitignored, several GB, local only). |
| `Assets/CavV2X/` | Unity side: `ActorStatePublisher` (ground truth, `/awsim/ground_truth/actors`) and `NpcPlanPublisher` (`/awsim/ground_truth/plans`). |

Upstream is `origin` = autowarefoundation/AWSIM; the thesis remote is `mine`.

## Documents outside this repo

| Where | What |
|-------|------|
| `~/Code/awsim/HANDOFF.md` (gitignored, local only) | First bring-up handoff (Aug–Oct 2026): machine, Unity MCP bridge, the first failures and fixes. Its "no V2X code exists" is outdated. |
| claude.ai artifacts (private to the author's account) | "Setup + all 8 failures" and "Route driver architecture" (listed in HANDOFF.md §9). |
| `~/Downloads/Alireza Davoodi Proposal.docx` / `.pdf` | Thesis proposal (Persian). |
| `~/Downloads/Conflict_Analysis_for_Cooperative_Maneuvering_.pdf` | Baseline paper. |

## Keeping the docs current

- After each step: update the guide's progress table and its step section (what changed, how it was verified, the numbers).
- Platform problem: add an Issue to `awsim-bringup.html` (symptom, cause, fix/workaround).
- Changes to repo layout, remotes or where things live: update this file.
