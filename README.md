# FR3 Hybrid Planning platform

A ROS 2 / MoveIt 2 Hybrid Planning platform on Franka FR3 kinematics and dynamics, simulated in MuJoCo. It is the
experimental platform of the *Predictive Physical Realizability* paper. It compares three local planners:
- **B3, predictive and certificate-driven:** checks the joint-torque margin over a receding horizon and responds
  through a graded Level 0-4 hierarchy.
- **B2, a reactive baseline:** checks only the current instant.
- **B1, stock MoveIt Hybrid Planning.**

B2 and B3 are real MoveIt 2 Hybrid Planning C++ plugins that share one dynamics model, executed against
MuJoCo-simulated FR3 dynamics.

All results are **simulation** (MuJoCo, macOS); nothing here has run on a physical FR3.

## Contents

- [How it works](#how-it-works)
- [Packages](#packages)
- [Status and results](#status-and-results)
- [Known limitations](#known-limitations)
- [Installation](#installation)
- [Running](#running)
- [Configuration](#configuration)
- [Experiment scripts](#experiment-scripts)
- [Developer notes](#developer-notes)
- [Development history](#development-history)

## How it works

MoveIt 2 Hybrid Planning splits motion into two parts:
- a **global planner** (OMPL, one plan per goal);
- a **local planner** that runs at 50 Hz, samples the global trajectory and sends commands to the controller.

The local planner has two plug-in points: a *trajectory operator* (which part of the reference the local planner
sees) and a *local constraint solver* (what it does with that part each cycle).

- **B1 (stock)**: `SimpleSampler` + `ForwardTrajectory`, no torque awareness.
- **B2 (reactive)**: a local constraint solver that projects the current commanded acceleration onto the
  torque-feasible set with OSQP whenever the current-instant torque `|tau| > tau_max`.
- **B3 (predictive)**: two plugins.
  - A trajectory operator exposing a real receding horizon of 15 steps x 20 ms = 0.3 s; the stock sampler exposes
    only one waypoint.
  - A constraint solver evaluating the **torque-margin certificate**
    `m_phys = min over the horizon and joints of (tau_max - delta_tau - |tau_required|)`, with
    `tau_required = M(q) qdd + C(q, qd) qd + g(q) - J(q)^T F_ext`.
  - When the margin falls below `m_safe` (2.0 N·m), B3 responds through the hierarchy below.

| Level | Response | Where | When |
|---|---|---|---|
| 0 | Pass the nominal trajectory through | both B3 plugins | margin is healthy |
| 1 | Retime (slow down by a factor in [1, lambda_max], bisection then dense grid) | `HorizonTrajectoryOperator` | once per new route |
| 2 | Reshape (sparse OSQP QP over the horizon's joint accelerations) | route level and online | per route; online every cycle |
| 3 | Reroute through a caller-configured via point (two-segment quintic) | `HorizonTrajectoryOperator` | per route, only if 1 and 2 fail |
| 4 | Brake (sticky) | `B3ConstraintSolver` | every cycle once triggered |

- **Per route:** retime, then reshape, then reroute. Reroute re-runs retime and reshape on the alternate route.
- **Online, per cycle:** reshape, then brake.
- **Reference:** this mirrors the paper's Python reference (`code/local_planner.py`).
- **Level 3** evaluates a **caller-supplied** candidate (`b3.via_point_offset.*`, all zero by default, i.e. no
  candidate); it does not search for one.

## Packages

| Package | Contents |
|---|---|
| `fr3_dynamics` | KDL inverse dynamics (mass matrix, Coriolis + gravity), Jacobian, forward kinematics and the external-force schedule (`ForceSchedule`: ramp or position-triggered spring). Shared by B2 and B3, so both compute torque the same way. |
| `fr3_b2_local_planner` | B2: `B2ConstraintSolver` (`LocalConstraintSolverInterface`), current-instant OSQP torque projection. |
| `fr3_b3_local_planner` | B3: `HorizonTrajectoryOperator` (`TrajectoryOperatorInterface`: receding horizon, route-level Levels 1-3) and `B3ConstraintSolver` (certificate and online Levels 0/2/4), with `torque_margin_certificate`, `route_retime_search`, `reshape_qp` and `via_point_trajectory`. |
| `fr3_replay_global_planner` | `ReplayGlobalPlanner` (`GlobalPlannerInterface`): replays one captured `MotionPlanResponse` instead of calling OMPL, so a sweep runs every baseline on an identical trajectory. |
| `fr3_gravity_ff_controller` | Opt-in `ros2_control` controller: PD(+I) tracking with gravity and Coriolis feedforward from `fr3_dynamics`. |
| `fr3_mujoco_bringup` | URDF/xacro, MJCF model (`fr3.xml`), MoveIt and Hybrid Planning configuration, controller configuration and launch files. A `payload` body/link exists in both the MJCF and the URDF, so the simulated physics and the certificate see the same mass. |
| `scripts/` | Experiment harness, metrics and the experiment scripts (see below). |

## Status and results

Implemented:
- B1, B2, and B3 with Levels 0-4;
- payload and external-force experiments;
- deterministic trajectory replay;
- `/diagnostics` instrumentation;
- a bag-based metrics pipeline;
- a check of predicted against observed margins.

| Experiment | Result (current) |
|---|---|
| Exp1, no regression (`small` goal) | B1, B2 and B3 all succeed with near-identical final error (~0.05 rad joint-space L2, the controller's steady-state tracking floor) and no B2/B3 intervention; B3's minimum margin is 9.62 N·m. |
| Exp2, payload sweep (`large` goal, one replayed trajectory, 0-10 kg) | B3's certificate first intervenes at **6 kg**, B2 at **10 kg**. The minimum margin falls monotonically (9.65, 5.79, 3.21, 1.91, 1.10, -0.10, -2.54 N·m at 0, 3, 5, 6, 7, 8, 10 kg). B2 and B3 trigger on different thresholds (B2 at `|tau| > tau_max`, B3 below `m_safe`), so this is a separation of activation thresholds, not a "4 kg lead from prediction". |
| Exp3, unanticipated force ramp (`small_slow`, replayed trajectory) | B3 detects the coming violation **0.32-0.34 s after local execution starts** (about 0.06 s after the disturbance begins), **T_warning = 0.40-0.41 s** before the nominal route's constraint crossing; **B2 never detects** it. The crossing time is B3's own model evaluated on the unmodified route (`nominal_route_crossing.py`), not an independent ground truth. |
| Prediction accuracy | B3's predicted future margin against the margin later evaluated at the measured robot state: RMSE ~0.19 N·m (`validate_prediction.py`). Both use the same commanded force model, so this validates the prediction under measured state evolution, not the force model. |
| Exp4, known contact transition | Implemented (`exp4_contact_transition.py`, spring-mode injection) but **blocked**: no goal with enough end-effector height change executes reliably yet (see below). |
| Level 3 (reroute) | The mechanism works (candidate, evaluation, retime/reshape cascade, fallthrough); none of the six via points tried improved the tested scenario. |

## Known limitations

- **Large goals do not reach `task_success`.**
  - The long-standing stall on the `large` goal was caused by an unused `<position>` actuator block in `fr3.xml`
    fighting the effort controller. It has been removed (history entry #33).
  - Since the fix the arm converges smoothly, without oscillation, but plateaus at 0.12-0.16 rad joint error. An
    external review reported 0.026 rad; this discrepancy is open.
  - Earlier findings of "physical torque thresholds" on joint 7 and the base joints were measuring that actuator
    conflict, and are retracted.
  - This blocks Exp4. Exp2's task-completion statements should not be used until it is resolved.
- **`m_safe = 2.0 N·m`** comes from the paper's 3-DOF reduced model and has not been calibrated at FR3 scale.
- **OSQP only.** The Python reference falls back to SCS for the large route-level reshape QP; here an OSQP failure is
  reported and the hierarchy falls through to the next level.
- **`mujoco_ros2_control` occasionally crashes 5-25 s after launch.** The cause is unknown, likely GLFW/macOS
  window-server instability after many relaunches. Wait for both the controller-ready log line and the process before
  sending a goal; `run_experiment.py` does this.
- **Local re-timing ignores the goal's velocity/acceleration scaling** unless `FR3_LOCAL_VEL_SCALE` /
  `FR3_LOCAL_ACCEL_SCALE` are set. The original request's scaling does not reach MoveIt's local re-parameterization.
  The response to these factors is not monotonic on short routes, so sweep before choosing one.
- **B1 cannot execute the `large` goal** at any payload, so it is not a baseline in Exp2.
- **Platform:** developed and tested on macOS with RoboStack ROS 2 Humble only.

## Installation

Requirements:
- ROS 2 Humble (developed with [RoboStack](https://robostack.github.io/) in a conda environment on macOS);
- MoveIt 2, MuJoCo, `ros2_control`;
- OSQP / `osqp-eigen` and KDL;
- Python 3 with `rosbag2_py`, for the scripts.

The workspace also needs four third-party trees next to these packages (each its own clone, not tracked here):

| Tree | Source | Local change |
|---|---|---|
| `franka_description` | Franka Robotics | none |
| `moveit_hybrid_planning` | MoveIt 2 | `@loader_path` install RPATH (macOS plugin loading) |
| `mujoco_ros2_control` | `moveit/mujoco_ros2_control` | real-time pacing; the node is added to the controller manager's executor (needed for the force-injection topic); force injection in `update()` |
| `mujoco_menagerie_sparse` | MuJoCo Menagerie | none; provides the FR3 meshes |

- **FR3 assets:** `fr3_mujoco_bringup/mujoco_models/` is ignored by git except `fr3.xml`. Copy the FR3 assets
  (meshes, textures) from MuJoCo Menagerie's `franka_fr3` into it.
- **`mujoco_ros2_control` changes:** these are local and not published. Without them the force-injection
  experiments do not work.

```bash
conda activate <your ROS 2 environment>
cd <workspace>/ros2_ws
colcon build --packages-select fr3_dynamics fr3_b2_local_planner fr3_b3_local_planner \
  fr3_replay_global_planner fr3_gravity_ff_controller fr3_mujoco_bringup moveit_hybrid_planning
source install/setup.zsh
```

On macOS, `mujoco_ros2_control` needs `MUJOCO_DIR` set and `-DCMAKE_FIND_FRAMEWORK=LAST` after a clean CMake cache.

## Running

| Launch file | Planner |
|---|---|
| `fr3_hybrid_planning_demo.launch.py` | B1, stock Hybrid Planning |
| `fr3_b2_demo.launch.py` | B2 |
| `fr3_b3_demo.launch.py` | B3 |
| `fr3_mujoco_demo.launch.py` | MuJoCo with `move_group` and RViz, without Hybrid Planning |

The simplest way to run anything is the harness. It picks a fresh `ROS_DOMAIN_ID`, launches, waits until the
controller is active, records a bag, sends the goal and tears everything down:

```bash
python3 scripts/run_experiment.py --launch-file fr3_b3_demo.launch.py --bag-dir /tmp/b3_small
python3 scripts/compute_metrics.py /tmp/b3_small          # final error, task success, minimum margin, interventions
```

Options:
- `--goal`: one of `small`, `small_slow`, `medium_slow`, `large`.
- `--payload-mass-kg`: sets the payload.
- `--env KEY=VALUE`: passes any variable from the configuration table below.

Notes:
- **Running by hand:** always use an unused `ROS_DOMAIN_ID`, and stop leftover processes from an earlier launch
  first. DDS transient-local messages otherwise leak between launches.
- **Python:** use the conda environment's own `python3` for the scripts.

## Configuration

Environment variables read by the launch files (unset = the default behaviour):

| Variable | Effect |
|---|---|
| `FR3_PAYLOAD_MASS_KG` | End-effector payload [kg] in both the URDF and the MJCF (default 0). |
| `FR3_FORCE_MODE` (`ramp` / `spring`), `FR3_FORCE_T_ONSET`, `FR3_FORCE_RAMP_DURATION`, `FR3_FORCE_FX/FY/FZ`, `FR3_FORCE_CONTACT_Z`, `FR3_FORCE_K_CONTACT` | External end-effector force, applied in MuJoCo and given to B2/B3 from the same values (default off). |
| `FR3_FORCE_KNOWN_AT_PLAN_TIME` | B3 only: route-level Levels 1-3 also see the force schedule (Exp4); otherwise only the online path does (Exp3). |
| `FR3_GLOBAL_PLANNER_YAML`, `FR3_REPLAY_TRAJECTORY_PATH` | Replay a captured trajectory (`config/hybrid_planning/global_planner_replay.yaml` + a file from `capture_trajectory.py`) instead of OMPL. |
| `FR3_LOCAL_VEL_SCALE`, `FR3_LOCAL_ACCEL_SCALE` | Velocity / acceleration scaling of the local re-parameterization (default 1.0). |
| `FR3_B2_TORQUE_LIMITS_YAML`, `FR3_B3_PARAMS_YAML` | Alternative B2 limits / B3 parameters, e.g. the `*_test_low.yaml`, `b3_params_retime_test.yaml`, `b3_params_reshape_test.yaml`, `b3_params_reroute_test.yaml` scenarios in each package's `config/`. |
| `FR3_ARM_CONTROLLER_YAML` | Controller configuration; `fr3_ros_controllers_gravity_ff.yaml` selects the feedforward controller (default: stock `joint_trajectory_controller`). |
| `FR3_MUJOCO_MODEL_FILENAME` | Alternative MJCF file in `mujoco_models/` (default `fr3.xml`). |

B3's parameters (`fr3_b3_local_planner/config/b3_params.yaml`):
- `dt` 0.02 s, `horizon_steps` 15;
- `m_safe` 2.0 N·m, `delta_tau_fraction` 0.05 of `tau_max`;
- the retime and reshape settings, and `progress_stall_timeout_s`.

Debugging:
- `B3_DEBUG_HORIZON=1` logs the margin at every horizon waypoint, with time and end-effector height.
- `B3_DEBUG_PROGRESS=1` logs the trajectory operator's progress decision each cycle.
- `/diagnostics` carries each cycle's state: from B3, `level`, `m_phys`, `binding_step` and `m_phys_observed`; from
  B2, `min_margin_nm` and `intervened`.

## Experiment scripts

| Script | Purpose |
|---|---|
| `run_experiment.py` | Harness: launch, wait ready, record a bag, send a goal, tear down. `run_one(...)` is the reusable entry point. |
| `compute_metrics.py` | Metrics from a bag: final and terminal-window error, task success, minimum margin, intervention episodes and samples, planning latency, execution duration. |
| `capture_trajectory.py` | Plan once with stock OMPL and save the trajectory for replay: `capture_trajectory.py <goal> <output>`. |
| `exp2_payload_sweep.py` | Exp2: B1/B2/B3 over a payload sweep on one replayed trajectory: `exp2_payload_sweep.py [kg ...]`. |
| `exp3_interaction_force.py` | Exp3: unanticipated force ramp; reports detection time, T_warning and the prediction check. |
| `exp4_contact_transition.py` | Exp4: known contact transition (blocked, see limitations). |
| `nominal_route_crossing.py` | Constraint-crossing time of the unmodified route from a `B3_DEBUG_HORIZON` log (B3's own model). |
| `validate_prediction.py` | Predicted versus observed margin: `validate_prediction.py <bag> [--dt 0.02]`. |
| `test_fr3_hybrid_planning.py`, `test_fr3_large_move.py` | Send the small / large goal directly (smoke tests). |
| `sample_progress.py`, `goal_fragility_variance.py` | Diagnostics used for the large-goal investigation. |

## Developer notes

Things that are easy to get wrong when changing this code (details in the development history):

- **Shared parameters.** `HorizonTrajectoryOperator` and `B3ConstraintSolver` load into the same node. A shared
  `b3.*` parameter is declared by the first and read with `has_parameter`/`get_parameter` by the second.
- **The certificate reads the URDF only.** `fr3_dynamics` builds its KDL chain from the URDF, so a body added only to
  the MJCF changes the simulation but not the certificate.
- **Compare baselines on a replayed trajectory.** OMPL is randomized, so any sweep comparing baselines should capture
  once and replay, as Exp2-Exp4 do.
- **macOS plugin loading** needs an `@loader_path` `CMAKE_INSTALL_RPATH` in every package that links another
  package's library. Copy the pattern from an existing `CMakeLists.txt`.
- **New subscriptions in `mujoco_ros2_control`** are only dispatched because its node is added to the controller
  manager's executor.
- **Leaked `ros2cli` daemons** from `ros2 control load_controller` accumulate over long sweeps and can stall DDS.
  `run_experiment.py` cleans them up, so sweep scripts should go through `run_one()`.
- **Regression check:** B3 on the `small` goal reports a minimum margin of 9.62 N·m and `task_success=True`.

## Development history

[docs/DEBUG_HISTORY.md](docs/DEBUG_HISTORY.md) keeps the full record:
- the phase-by-phase development;
- 33 numbered bugs and fixes (the numbers used in commits and code comments);
- the environment gaps;
- the six-pass investigation of the large-goal stall, and its later retraction.
