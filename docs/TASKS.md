# Tasks

Implementation: `backend/openteleop/tasks/tasks.py`. A task is an initial scene, a goal, and a
**deterministic success check evaluated by the backend every control tick from simulator state
only**. The operator never labels a task attempt; the same episode always gets the same verdict.

## `pick_place_red` — Place the red cube in the green zone

Scene `pick_place`: the three cubes plus a visual-only target square (`place_zone` geom, no
collision). The zone is declared per robot in the registry (`RobotSpec.place_zone`) and was chosen
to be IK-reachable at cube height and 8 cm above it, away from joint limits:

| robot | zone centre (x, y) [m] | half-width [m] | cube half-size [m] |
|---|---|---|---|
| SO-101 | (0.20, 0.14) | 0.035 | 0.0125 |
| Franka Panda | (0.45, 0.30) | 0.06 | 0.025 |

Success when **all** of these hold continuously for 0.5 s:

| check | definition |
|---|---|
| `in_zone` | cube centre (x, y) inside the zone square |
| `resting` | cube centre height within 3 mm of its half-size, and linear speed < 0.02 m/s |
| `released` | no active contact between the cube and any robot geom |
| `lifted` | at some point since the start, the cube's bottom was at least one cube width off the table. Pushing a cube into the zone does not count as picking it up (observed: a cube shoved in with a closed gripper, max lift 6.4 mm, was scored a success before this check). Also required for `place_in_box`. |

Failure when: the 120 s time limit (sim time) elapses, or the operator aborts, resets, or switches
robot. There is no other failure condition yet (e.g. knocking other cubes is allowed).

## `handover_red` — Hand the red cube across and place it (multi-arm robots)

Same scene, zone and checks as `pick_place_red`, plus:

| check | definition |
|---|---|
| `all_arms` | every arm has contacted the cube at least once since the task started (contacts attributed per arm via each arm's body subtree) |

Time limit 180 s. On ALOHA the geometry makes the handover necessary, not just checked: with top-down
grasps the left arm cannot reach x = +0.2 m and the right cannot reach x = −0.2 m (IK residuals
64–98 mm), and the red cube starts at x ≈ −0.22 m with the zone at (+0.22, +0.05) m. A table relay
(left sets it down on the centre line, right picks it up) satisfies the check, as does a mid-air
exchange. `pick_place_red` is offered only for single-arm robots.

Tested: a scripted relay handover through the teleop API succeeds; a cube moved into the zone
without both arms touching it does not (`backend/tests/test_bimanual.py`). In the browser the
handover task succeeded in 39.3 s and its episode replayed through the physics with zero divergence.

## `place_in_box`: put the red cube in the box (single arm)

Scene `container`: the cubes plus an open-topped box at the robot's place zone (four static,
colliding walls 4 mm thick and 1.2 cube widths high; inner half-width = the zone's half-width; the
work surface is the box floor). Checks: `in_container` (cube centre inside the inner square and
below the rim, so a cube balanced on a wall does not count), `resting`, `released`.

## `stack_blue_on_red`: stack the blue cube on the red cube (single arm)

Scene `cubes`. Checks:

| check | definition |
|---|---|
| `aligned` | x-y distance between the cube centres ≤ 0.5 × half-size (6.25 mm SO-101, 12.5 mm Panda) |
| `on_top` | height difference within 3 mm of one cube width (blue is resting on red, not on the table) |
| `resting` | red on the surface, both cubes slower than 0.02 m/s |
| `released` | no robot contact with either cube |

`aligned` is a neatness criterion, deliberately stricter than "supported" (which only needs the
offset to be below one half-size). In testing, a scripted SO-101 stack that ended 8.3 mm off-centre
was stable but correctly rejected. The threshold was not loosened to make that attempt pass.

## Seeded starts

`task_start` takes an optional `seed`. With a seed, the cubes are placed uniformly in the robot's
object region, at least 2.2 cube widths apart (room for the gripper), with yaw uniform in ±0.4 rad.
They rest on the surface (checked to settle without moving more than 2 mm), and the layout is
deterministic per seed. A layout that dead-ends is resampled from the same random stream, which was
needed for ALOHA's narrow 60 × 200 mm region; 1000/1000 seeds give valid layouts on every robot.
Without a seed, the scene's fixed default layout is used, as before. The seed is recorded as the
episode's `scene_seed` and shown in the task panel. Command replay stays exact because it restores
the saved initial state (tested). The UI's "Random start (seeded)" option draws the seed from the
browser's CSPRNG.

Tested (`backend/tests/test_task_variety.py`):
- Scripted operator successes: SO-101 box (seed 1) and stack (default layout); Panda box (seed 2)
  and stack (seed 3, with a yaw-matched grasp of a rotated cube).
- Exact-fixture negatives: an off-centre stack, a cube beside the other, a cube on a wall top,
  a cube outside the box.
- Solid walls, layout validity and determinism, task availability, seeds over the API.

## Lifecycle

1. **Start task** reloads the task scene (deterministic initial state) and starts a recording
   whose metadata carries `task_id`, `task_description` and `success_criteria` (the full spec,
   zone and thresholds). Arming is still explicit.
2. The checks and the dwell timer are streamed in `state.task`; the UI shows them live.
3. On a verdict, the episode is closed automatically with `outcome` = `success` / `failure`,
   `end_reason` (`task_success`, `task_timeout`, `aborted`, `reset`, `robot_switch`,
   `max_length`) and a `task_success` / `task_failure` event.
4. While a task runs, manual `record_stop` is rejected (`task_active`); abort is the only way to end
   it early, and it is recorded as a failure.

Tested: real scripted pick-and-place succeeds on both robots; a cube held in the zone, or released
outside it, never succeeds; timeout / abort / reset / switch record failures; start is
deterministic (`backend/tests/test_tasks.py`). Verified in the browser: a 27 s SO-101 attempt was
judged successful and its saved episode replayed through the physics with zero divergence.

## Adding a task

Add a `TaskSpec` to `TASKS`. Today the monitor implements the place-in-zone predicate; a second
task type (e.g. stacking) needs its own predicate. Keep predicates functions of simulator state
only.
