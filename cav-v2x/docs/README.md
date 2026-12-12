# Thesis Documentation Index

MSc thesis, Shiraz University of Technology. Author: Alireza Davoodi; supervisor: Dr. Omid Boushehrian.
*Proposing a model for enhancing fault tolerance in connected autonomous vehicle environments.*

The baseline is the conflict analysis of Wang *et al.* [1], which assumes that every
vehicle-to-everything (V2X) message is honest. The thesis drops that assumption and proposes a
trust-weighted conflict analysis for connected autonomous vehicles (CAVs).

All documentation follows the IEEE-based standard in [STYLE.md](STYLE.md).

The project site, https://alireza-da.github.io/fault-tolerant-cav/, presents the reports, progress and verified results. Its source is `pages/` at the repository root; the workflow `.github/workflows/pages.yml` builds both PDFs and deploys the site on every push to `thesis/cav-v2x` that touches `pages/` or `cav-v2x/docs/`.

## 1. Formal Documents (IEEEtran LaTeX)

| Source | Title (short) | Updated when |
|---|---|---|
| [reports/cav-v2x-testbed.tex](reports/cav-v2x-testbed.tex) | Technical report: the V2X testbed's design, implementation and verification. **Primary record of the work.** | After every step or sub-step |
| [reports/awsim-platform-issues.tex](reports/awsim-platform-issues.tex) | Technical note: AWSIM and Autoware deployment, Issues 01–19 with root causes and resolutions | When a platform issue is found |
| [reports/references.bib](reports/references.bib) | Shared bibliography (IEEEtran.bst) | When a source is cited |
| [figures/](figures/) | Figures produced by the analysis tools | When a tool produces a figure |

Build in `docs/reports/`: `latexmk -pdf cav-v2x-testbed.tex` (requires a TeX Live installation that
provides `IEEEtran`). Build outputs, including PDFs, are git-ignored.

## 2. Operational Notes (Markdown)

| File | Purpose |
|---|---|
| [STYLE.md](STYLE.md) | The documentation standard |
| [EXPERIMENTS.md](EXPERIMENTS.md) | Experiment log: one entry per batch of recorded runs (bags, command, commit, validator result, caveats) |
| [HANDOFF-step5.md](HANDOFF-step5.md) | Handoff for work from step 5 onward (state on 2026-12-09, plan for steps 5A–5H) |

The former HTML versions (`cav-v2x-guide.html`, `awsim-bringup.html`) were removed on 2026-12-09 after the LaTeX conversion was reviewed; they remain in the git history.

## 3. Repository Layout

All material is in one public git repository, `github.com/alireza-da/fault-tolerant-cav`, branch
`thesis/cav-v2x`. It is AWSIM 2.0.1 [2] (Unity 6000.0.61f1, Universal Render Pipeline, Shinjuku map) extended with:

| Path | Content |
|---|---|
| `cav-v2x/` | ROS 2 Humble [3] colcon workspace, run in Docker via `./dev.sh` and `./build.sh`. Merged with full history on 2026-12-09 (`git subtree`). `~/Code/cav-v2x` is a symbolic link to this folder. |
| `cav-v2x/src/cav_v2x_msgs` | V2X message definitions |
| `cav-v2x/src/cav_v2x` | On-board unit (OBU) and channel emulators, attack injector, ego application, conflict analysis |
| `cav-v2x/tools/` | Offline validators and analysis scripts for recorded bags |
| `cav-v2x/bags/` | Recorded runs (git-ignored, several gigabytes, local only) |
| `Assets/CavV2X/` | Unity publishers: `ActorStatePublisher` (`/awsim/ground_truth/actors`) and `NpcPlanPublisher` (`/awsim/ground_truth/plans`) |

The remote `origin` is the upstream repository (autowarefoundation/AWSIM); the remote `mine` is the thesis repository.

## 4. Material Outside the Repository

| Location | Content |
|---|---|
| `~/Code/awsim/HANDOFF.md` (git-ignored) | First bring-up handoff (2026-08 to 2026-10): machine, Unity bridge, early failures. Its statement that no V2X code exists is outdated. |
| claude.ai artifacts (private) | "Setup + all 8 failures" and "Route driver architecture" (listed in `HANDOFF.md`, Section 9) |
| `~/Downloads/Alireza Davoodi Proposal.docx` / `.pdf` | Thesis proposal (Persian) |
| `~/Downloads/Conflict_Analysis_for_Cooperative_Maneuvering_.pdf` | Baseline paper [1] |

## References

[1] H. M. Wang, S. S. Avedisov, T. G. Molnár, A. H. Sakr, O. Altintas, and G. Orosz, "Conflict analysis for cooperative maneuvering with status and intent sharing via V2X communication," *IEEE Trans. Intell. Veh.*, vol. 8, no. 2, pp. 1105–1118, Feb. 2023.

[2] Autoware Foundation, "AWSIM: Open-source simulator for autonomous driving, version 2.0.1." [Online]. Available: https://github.com/autowarefoundation/AWSIM

[3] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Sci. Robot.*, vol. 7, no. 66, p. eabm6074, 2022.
