# Webcam hand tracking (control mode D)

Implementation: `apps/web/src/handtracking/`. Runs entirely in the browser tab: MediaPipe Tasks
Vision `HandLandmarker` (v1.2.3, WASM copied from `node_modules`, model fetched by
`scripts/fetch_assets.sh` with a pinned SHA-256). No video leaves the tab; only Cartesian targets and
gripper commands go to the backend, through the same pipeline as every other input
(`source: "webcam"` is recorded with each action).

## Control law

Relative, clutched, screen-aligned position control:

* On engagement the current (filtered) hand pose and the current robot target become the
  **anchor**; the 3D view's horizontal axes are frozen at that moment (orbiting mid-motion cannot
  cause a jump).
* Target = anchor target + `scale` × hand displacement, mapped as
  hand right/left → view right, hand up/down → world +Z, hand toward/away from camera → into/out of
  the view (horizontal).
* `scale` defaults to 1.1 × robot reach per image height (0.50 m for SO-101, 0.94 m for Panda),
  adjustable per robot.
* Depth uses `depthGain · ln(palm size / palm size at anchor)`. **This is a relative, monocular cue
  from apparent hand size; it is not metric depth**, it changes with hand rotation, and it is noisy.
  It can be switched off (motion then stays in the view plane).
* Orientation is not commanded from the hand (position only on both robots in this mode).

Filtering: One Euro filter (min cutoff 1 Hz, β = 2) on palm centre x, y and log palm size.

## Gestures

| gesture | effect |
|---|---|
| open hand | engaged: robot follows |
| fist (finger extension < 0.6 × calibrated, released > 0.75 ×) | clutch: robot holds the last target; reposition the hand; re-opening re-anchors |
| thumb–index pinch (ratio < 0.3 closes, > 0.5 opens) | gripper close / open (only while engaged) |

Ratios are normalised by palm size (mean side of the wrist / index-MCP / pinky-MCP triangle), so
they do not depend on distance to the camera.

## Calibration and activation

1. **Start camera** (browser permission prompt).
2. **Calibrate**: hold an open hand still for ~1 s (30 frames). Records reference palm size,
   open-hand finger extension (for the fist threshold) and measured jitter.
3. Tick **Control active** and **arm** the robot. Control is active only in the webcam mode, while
   armed, and not during replay. Engagement then requires 6 consecutive good frames.

## Tracking loss → safe stop

Any of: no hand, confidence < 0.6, non-finite landmarks, palm-centre jump > 0.12 image heights in
one frame (mis-detection), or no new video frame for 250 ms → **hold**: the target is set to the
robot's *measured* end-effector pose (not the last target, which the velocity-limited robot may not
have reached) and streaming stops. Resuming requires re-acquisition and re-anchors (no jump).
Stopping the camera while engaged also holds. The server's own watchdog and STOP remain in force.

## Both hands (multi-arm robots)

On a robot with two or more arms (ALOHA), "Both hands (one per arm)" makes the operator's **left
hand drive the first arm and the right hand the second**. MediaPipe detects up to two hands. Its
handedness label is not used: it assumes a mirrored selfie image, and we feed raw camera frames.
Instead `twoHands.ts`:
* with no recent history, assigns by side: the operator's left hand appears on the left of the
  mirrored view, which is at larger raw image x;
* while both hands were seen in the last 0.3 s, keeps identities by the nearest previous palm
  centre, so hands crossing the midline keep their arms (a mutation test confirms the test fails
  without this);
* re-sides a lone hand that appears more than 0.25 image heights from its last position.

Each hand runs its own copy of the state machine above, so the clutch, pinch-to-grip, calibration
and tracking-loss **hold are per hand**: losing one hand holds only its arm. Calibrate with both
hands open and still. In single-hand mode the most confident detection drives the selected arm, as
before.

## Verified vs not verified

Verified:

* Pure logic (`handTeleop.test.ts`, 10 tests with synthetic landmark streams): filter noise
  reduction and settling, gesture ratios (scale/position invariant), pinch hysteresis under jitter,
  calibration, exact relative scaling in all three axes, depth toggle, clutch without jumps,
  single hold on each loss type (no hand, low confidence, jump, NaN), re-acquisition.
* In the browser (Apple A18 Pro, Chrome-based pane): MediaPipe loads only same-origin files, runs
  on the GPU delegate at **~5–7 ms per 640×480 frame** after warm-up. The first GPU inference once
  blocked the main thread for 4.6 s (shader compilation), so the landmarker is warmed up on a blank
  frame during loading, before the camera starts.
* In the browser, the real controller fed with *synthetic* landmarks moved the target exactly by the
  expected 50 mm (view-right) + 30 mm (up), the simulated arm followed within 0.3 mm, pinch closed
  the gripper, and a loss frame put the target on the measured EE pose.

**Not verified: tracking a real hand through a real webcam.** Thresholds (pinch 0.3/0.5, fist 0.6/0.75,
jump 0.12, filter parameters, depth gain) are initial values reasoned from landmark geometry, not
tuned on real users. Expect to adjust them after first use. Two-hand mode has only been tested
with synthetic landmarks, not two real hands. Finger retargeting is not implemented.
