# Fork Notes — From *AI_race_line_calculator* to *RL Racing Car (ML-Agents)*

## Lineage

This project is a **fork and full architectural rework** of
[`AI_race_line_calculator`](../AI_race_line_calculator) (Unity 6000.3.10f1),
a prototype in which a car learned to follow a waypoint track using
**tabular Q-learning** implemented from scratch in a single script.

The prototype validated the concept (an agent can learn to lap a track from
reward alone) but hit the structural limits of tabular Q-learning:
a discretized state space that cannot represent continuous driving precisely,
6 fixed discrete actions, kinematic movement that ignores real vehicle
dynamics (no slopes, no banking, no grip), and a proximity-based waypoint rule
(< 4 m) that forces the car back to the centerline — making it impossible to
learn true racing lines (wide entry → apex → wide exit).

This fork keeps the **goal** (best lap time on a 3D track with turns, slopes
and curves, obstacle awareness, waypoint-based progress) and rebuilds the
**means** on Unity ML-Agents / PPO with a physics-based car and a
measurement-only waypoint system.

## What changed

| Aspect | Original (`AI_race_line_calculator`) | This fork (RL Racing Car) |
|---|---|---|
| Learning algorithm | Tabular Q-learning, hand-written, static in-memory Q-table | PPO (deep RL) via Unity ML-Agents 4.x + PyTorch |
| State | Discretized string key (coarse sensors) | 49 continuous observations (dynamics, slope/banking, lateral position, 5-waypoint lookahead, 11 layer-filtered rays) |
| Actions | 6 discrete combos (gas/brake × left/straight/right) | 2 continuous actions (steering, throttle/brake) |
| Movement | Kinematic transform updates, forced min speed | Rigidbody + 4 WheelColliders, downforce, speed-sensitive steering — handles slopes and banked curves physically |
| Waypoints | Targets to reach (< 4 m radius) → centerline following | Measurement ruler only: projection-based passing at any lateral position → racing lines can emerge |
| Reward | Distance-to-next-waypoint shaping + fixed bonuses | Progress along track + speed along track tangent + time pressure + lap bonus scaled by lap time |
| Obstacle sensing | 3 raycasts, wall tag check | Configurable ray fan + LayerMask-based obstacle/track separation, collision penalties by layer |
| Persistence | Q-table lost on exit (in-memory static dict) | Trained policy exported to ONNX, versioned checkpoints, TensorBoard metrics |
| Architecture | 1 file, 312 lines (movement + brain + rewards + reset) | Separated components: CarController (physics), CarAgent (RL), WaypointCircuit (track math), HUD, camera |
| Decision rate | Timer every 0.2 s in Update() | ML-Agents DecisionRequester on FixedUpdate (period 5), actions between decisions |
| Training | Single car, editor-time only | Multi-agent on a shared track (Car×Car collisions disabled via Layer Collision Matrix), time-scaled training |

## Measured outcome

- Original prototype: learned to complete laps, but constrained to the
  waypoint corridor; lap times limited by kinematic movement.
- This fork: mean reward −0.6 → 710 within 500k PPO steps;
  lap time **36.2 s** vs **47 s** human baseline on the same 1,440 m oval
  (−23%), with emergent racing lines using the full 14 m track width.

## Why a fork rather than an iteration

The change of learning paradigm (tabular → deep RL), of action space
(discrete → continuous) and of physics model (kinematic → dynamic) invalidated
nearly all existing code paths; only the project goal, the track-building
workflow and the waypoint *concept* survived. Forking preserves the
prototype's history as the Bloc 2 "prototype réalisé" while giving the new
architecture a clean, maintainable structure.
