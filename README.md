# SPEEDI

A quick guide to calibrating your robot and getting smooth, fast LQR paths.

## Start here

Use the robot's normal wheels, mechanisms and weight, on your usual field surface.
Check that the odometry pods touch the floor and leave room for each test to stop.

Your settings live in [Constants.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Core/Util/Utils/Constants.java).
**Dashboard changes are temporary**, so copy accepted values there before restarting.
Follow the steps in order; the comments in Constants help you find each group.

Tests show results in telemetry and **do not save CSV files**.

## Step 0: Measure the robot

**Run:** no test needed; use a tape measure with mechanisms in their driving position.

**Fill in `Constants`:** `robotWidthInCMs` = left-to-right width;
`robotLengthInCMs` = front-to-back length, both in **cm**.

## Step 1: Check names and motor directions

**Run:** `MotorConfigTest`, then drive with `LocalizationTest` to check forward, strafe and turn.

**Fill in `Constants.DeviceNames`** with the names in your Driver Station hardware configuration:

| Device | Field | Default name |
|---|---|---|
| Left front motor | `leftFrontMotorName` | `LFM` |
| Left back motor | `leftBackMotorName` | `LBM` |
| Right front motor | `rightFrontMotorName` | `RFM` |
| Right back motor | `rightBackMotorName` | `RBM` |
| Pinpoint | `pinPointName` | `odo` |

**Fill in `Constants.MecanumChassisConstants`:** flip the corresponding boolean if the
wheel named by MotorConfigTest turns backward:
`shouldReverseLeftForwardMotor`, `shouldReverseLeftBackMotor`,
`shouldReverseRightForwardMotor`, `shouldReverseRightBackMotor`.
If a positive turn command turns counterclockwise, flip `shouldReverseHeadingPower`.
These are direction choices, not numeric tuner results.

## Step 2: Check localization

**Run:** `LocalizationTest`, then `Odometry Pod Offsets Tuner`, then `LocalizationTest` again.

**Fill in `Constants.LocalizerConstants`:**

| Check or tuner result | Field to fill |
|---|---|
| Your installed pod model | `typeOfEncoders` |
| Forward motion should increase pose Y | Flip `shouldReverseForwardEncoder` if needed |
| Rightward motion should increase pose X | Flip `shouldReverseLateralEncoder` if needed |
| Clockwise turn should increase heading | Flip `shouldReverseHeading` if needed |
| `xPodOffsetInMM (X/forward pod, LEFT positive)` | `xPodOffsetInMM`, in mm |
| `yPodOffsetInMM (Y/strafe pod, FORWARD positive)` | `yPodOffsetInMM`, in mm |

Fix directions before running the offsets tuner. It spins the robot automatically by default;
copy its final results, including their signs. The tuner reads `cmPerTickForward` and `cmPerTickLateral` from `Constants.LocalizerConstants`
and converts them to mm/tick automatically. Set both to match your pods (defaults are for 4-bar pods).
Finish by checking that a 1 m push reads about 1 m and spinning barely changes pose X/Y.
The tuner's raw X/forward and Y/strafe pod labels differ from the robot pose's X/right and Y/forward axes.

## Step 3: Measure GoToPoint friction

**Run all three tests below, in order.** Save these values in `Constants.MecanumChassisConstants`.
Keep `lateralMultiplier`, `forwardMultiplier` and `headingMultiplier` at **1** while tuning.

| Exact test name | What to read | What to fill |
|---|---|---|
| `MinimumPowerToOvercomeFrictionDrivetrainTuner` | Each wheel's final `AVERAGE min power at 13V` (also shown as `min power at 13V`) | `minPowersToOvercomeStaticFriction = new double[]{leftFront, leftBack, rightFront, rightBack}` |
| `Kinetic Kstatic Tuner` | `minPowerToOvercomeKineticFriction at 13V` when velocity settles near 20 cm/s | Copy directly to `minPowerToOvercomeKineticFriction` |
| `SWITCH_FROM_STATIC_TO_KINETIC_FRICTIONTuner` | `Time to start (copy into SWITCH_FROM_STATIC_TO_KINETIC_FRICTION)` | `SWITCH_FROM_STATIC_TO_KINETIC_FRICTION`, as an integer in **ms** |

Both friction tuners display **13 V-normalized** values; copy them directly.
If converting a raw measurement yourself, use `duty * measuredBatteryVoltage / 13`.
The existing saved Step 3 friction values have already been converted from 12 V by multiplying
by `12/13`; don't convert them again. Runtime compensation preserves their physical effect.
The kinetic result includes power needed to maintain speed, so treat it as a starting estimate
and check low-speed motion. The transition tuner converts the saved 13 V powers to actual battery duty; repeat it to check consistency.

## Step 4: Measure braking

**Run:** `Braking Deceleration Tuner` three times, setting its Dashboard `axis` before each run.
Wait for `Phase = DONE` and `Calibration quality` beginning with **REPEATABLE**.
Copy **`Candidate mean deceleration`**, not just the last measurement.

| `axis` | Destination in Constants | Units |
|---|---|---|
| `0` — forward | `GoToPointConstants.forwardDeceleration` | cm/s² |
| `1` — strafe | `GoToPointConstants.lateralDeceleration` | cm/s² |
| `2` — rotation | `LQRSplineConstants.headingBrakingDeceleration` | rad/s² |

Use at least two accepted runs in each direction and repeat at other powers.
Keep **BRAKE** enabled and `GoToPointConstants.shouldUsePhysicalBraking = true`.

**Then run `Test Predicted Pose`:** accelerate, release the sticks and let the robot stop.
Check `Prediction error total (cm)`. If it consistently stops before the predicted point,
recheck/increase the corresponding translation deceleration; if it rolls past, recheck/decrease it.
This verification test produces no new constant to copy.

## Step 5: Tune GoToPoint

**Run:** `ChassisPIDTuner`. Set `xTargetPos`, `yTargetPos` in cm and `angleTargetPos` in degrees
for a clear move. It drives to the target and back. **A** switches to manual driving;
**B** starts again after you've returned to the physical start.

**Tune and save these in `Constants.GoToPointConstants`:**

| Movement to try | Values to tune and copy from Dashboard |
|---|---|
| Translation, e.g. `(0, 100, 0°)`, then strafe `(100, 0, 0°)` | `tPIDCoeff_GoToPoint.p`, `.i`, `.d` |
| Rotation, e.g. `(0, 0, 90°)` | `hPIDCoeff_GoToPoint.p`, `.i`, `.d` |
| Last few cm/degrees of both moves, with `useFinalAdj = true` | `tPIDCoeff_finalAdj.p/.i/.d` and `hPIDCoeff_finalAdj.p/.i/.d` |

These are manual tuning values; the test doesn't calculate a replacement PID for you.
Start with P, aim for a quick stop without wobbling, and add I only for a repeatable residual error.
With predictive braking enabled, leave the main translation D at 0 initially.
Save each triple as `new PIDCoefficients(p, i, d)` in the matching field.

## Step 6: Measure the LQR drive model

**Run:** `LQR Drive Model Tuner` once per Dashboard `axis`, in a clear area with room in both directions.
Wait for the run to finish and `Model validation = PASS held-out checks`.

**Copy the displayed `kS`, `kV`, `kA` into `Constants.LQRSplineConstants`:**

| `axis` | `kS` → | `kV` → | `kA` → |
|---|---|---|---|
| `0` — forward | `forwardKS` | `forwardKV` | `forwardKA` |
| `1` — strafe | `strafeKS` | `strafeKV` | `strafeKA` |
| `2` — heading | `headingKS` | `headingKV` | `headingKA` |

After all three axes pass, set **`modelReferenceVoltage = 13`** and continue to Step 7.
Translation uses cm/s and cm/s²; heading uses rad/s and rad/s².
Steps 3 and 6 both use **13 V**, defined by `Constants.DRIVE_REFERENCE_VOLTAGE`.
Repeat rejected runs. The displayed acceleration and top-speed suggestions are estimates,
not values to copy straight into motion limits.

## Step 7: Calculate LQR gains

**Run:** `LQR Gain Calculator` (the robot stays still).
In that test's Dashboard settings, set **`loopTimeSeconds = measuredLoopMilliseconds / 1000`**.
Use 0.0125 s as the initial 80 Hz estimate, then verify with the benchmark below once tracking works.

**Copy all six telemetry values into the identically named fields in `Constants.LQRSplineConstants`:**

| Motion | Position gain | Velocity gain |
|---|---|---|
| Along the path | `alongKPosition` | `alongKVelocity` |
| Across the path | `crossKPosition` | `crossKVelocity` |
| Heading | `headingKPosition` | `headingKVelocity` |

Recalculate after drive-model changes. To change controller effort, adjust the calculator's
`qPositionAlong/Cross/Heading`, `qVelocityAlong/Cross/Heading` or `rEffortAlong/Cross/Heading`,
then copy the new six gains together. Larger Q is more assertive; larger R is gentler.
`loopTimeSeconds` and Q/R belong to **LQRGainCalculator.java**, not Constants;
save changes there if you want those calculator settings to survive a restart.

## Step 7b: Check straight-line speed

Run **Test LQR Straight Profile** before testing curves.

The default lane goes from **(-120, -120) to (120, -120) cm**, on the audience side
of the hive. It goes below the hive on the field diagram, not underneath the structure.
Check clearance for your robot. You can change `leftX`, `rightX` and `laneY` before starting.

1. Press START to arm the test.
2. Place the robot at the displayed start, always facing **90° toward +X**, including reverse passes.
3. Press **A** for one pass. Reposition manually before the next A. **B or STOP** stops the test.
4. Complete two profile-only passes, then six power-sweep passes: 0.45, 0.65 and 0.85 duty, each in both directions.
5. If a better model passes the independent checks, **X while stopped** applies it in RAM. In
   `Constants.LQRSplineConstants`, copy `8b candidate KS / KV / KA` to **`forwardKS`, `forwardKV`,
   `forwardKA`**, in that order. Copy `8c current along gains (copy after X)` to **`alongKPosition`,
   `alongKVelocity`**, in that order. Save all five together, then repeat the test.
   If no candidate is accepted, keep your existing values.

There is no forward correction; only small lateral/heading corrections remain.
Positive “robot lead over profile” means the robot is ahead of schedule.
The test brakes with room left in the lane, so it isn't an endpoint accuracy test.

Rejected sweep passes can be retried with A. Keep Dashboard settings fixed during the session.
If the lane is too short to establish steady speed, the report says so.
This test validates the forward model; cornering grip comes later.

## Step 8: Try the spline

Run **Test LQR Spline**. This is a tracking check, so there are no calculated values to copy.
For the initial run, temporarily set `Constants.LQRSplineConstants.profilePowerBudget` lower, around **0.5**,
then increase it once tracking is clean.

The default BIOBUZZ loop is about **8.82 m** long. Start at **(0, -120) cm, heading 90°**.
Field coordinates have +X toward blue and +Y away from the audience.
The route assumes a **40 × 40 cm robot with mechanisms retracted**; check the whole route
against your actual field and footprint.

**A** restarts after you return the robot to its physical start. **B** stops.
Restart the path after changing planning limits or `useGoToPointEndgame`.

Watch these telemetry groups:

| Group | What it tells you |
|---|---|
| 2 · Tracking | Cross-track and heading errors, RMS and peak |
| 3 · Power | Whether the requested corrections and feedforward fit |
| 4 · Speed | Planned/actual speed, profile rate and duration |
| 5 · Endpoint | Which controller is finishing the move |
| 6 · Health | Battery voltage and achieved refresh rate |

## Step 9: Remove a repeatable offset

**Run:** `Test LQR Spline` in both directions. **Tune/save in `Constants.LQRSplineConstants`:**
`crossIntegralGain` for a sideways offset and `headingIntegralGain` for a heading offset.
There is no measured number to copy; leave both at 0 when there is no repeatable bias.

Check localization and the drive model first, then increase the relevant integral gain gently.

## Step 10: Build up speed

**Run:** `Test LQR Spline`, repeating clean runs after each change.
**Tune/save in `Constants.LQRSplineConstants`:**

| Field | How to choose it |
|---|---|
| `profilePowerBudget` | Increase in small steps while checking tracking error |
| `maxAcceleration` (cm/s²) | Use repeatable acceleration measurements; Step 6's estimate is only a starting point |
| `maxDeceleration` (cm/s²) | Use a conservative limit supported by Step 4 in the travel directions you use |
| `maxLateralAcceleration` (cm/s²) | Increase gradually on curves; back off if grip or tracking worsens |

There is no dedicated cornering-grip tuner or automatic value to copy.
Leave smoothing, sampling and recovery thresholds at their defaults for the first passes.

Increase **`profilePowerBudget` by about 0.05** after clean runs.
Keep the fastest setting that repeatedly gives **peak cross error ≤5 cm**, preferably **RMS ≤3 cm**.
Check physical position too; telemetry accuracy depends on localization.

If **profile rate is below 1**, inspect tracking error and power allocation before raising speed.

Leave some power for corrections. The planner derives speed from the motor model,
voltage and curve limits; changing coefficients just to request more speed defeats the calibration.

## Step 11: Finish accurately

**Run:** `Test LQR Spline` to check arrivals; return to `ChassisPIDTuner` if endpoint gains need tuning.
**Choose/save these settings** (they are your requirements, not measured tuner outputs):

| Group in Constants | Fields and starting settings |
|---|---|
| `LQRSplineConstants` | `useGoToPointEndgame = true`, `endgamePositionTolerance = 3` cm, `endgameHeadingTolerance = 3` degrees, `endgameBlendSeconds = 0.15` s |
| `GoToPointConstants` | `velocityThreshold = 7` cm/s, `holdFinalPoint = true`, `stuckTimeoutSeconds = 3` s |
| `LQRSplineConstants` | `angularVelocityTolerance = 10` degrees/s |

For PID changes, copy the four coefficient triples from Step 5. Leave the legacy LQR endgame
coefficients alone when using GoToPoint.

With **`useGoToPointEndgame = true`**, the calibrated GoToPoint controller takes over after
the profile's braking phase. Live pose, velocity and stopping prediction are preserved.

For wobbling, revisit braking and the GoToPoint/final-adjustment gains from Steps 4–5.
`LQR Endgame PID Tuner` is for the optional legacy endgame only.

Brief blocks and pushes don't end the trajectory. **Three continuous seconds** below both
speed thresholds stops the motors and sets `robotIsStuck` and `isDone()` true.
Movement resets that timer; a new target/path resets the stuck state.
The timeout is `GoToPointConstants.stuckTimeoutSeconds`.

## Step 12: Check it on different paths

**Run:** `Test LQR Spline` with varied paths, then your actual autonomous routines.
**Fill in:** nothing new; this step checks the saved calibration.

Repeat with forward/reverse motion, strafes, diagonals, curves and chained paths.
Try both a charged and a lower battery. Keep settings that work consistently,
including the final stop.

## Benchmark LQR Auto Loop

This moving autonomous test measures the actual drive loop without the normal 80 Hz pacing.

1. Place the robot at the same start as Test LQR Spline and press START. **B** stops.
2. Read the timing report after it stops.
3. If the checks pass, **X** applies candidate gains in RAM. Validate them with Test LQR Spline,
   then copy `alongKPosition`, `alongKVelocity`, `crossKPosition`, `crossKVelocity`,
   `headingKPosition`, and `headingKVelocity` into `Constants.LQRSplineConstants`.
   If using the period manually, take **Actual LQR interval → median**, convert ms to seconds,
   and enter it as `LQRGainCalculator.loopTimeSeconds`. Accepted benchmark results also transfer
   that period in RAM.

The report includes timing variation and candidate gains, and saves a **text report** at the
displayed path. It measures the drive alone; other autonomous work can change the final loop rate.
Regular tests target 80 Hz, adjustable from 60–100 Hz, and use actual elapsed time.

## Quick troubleshooting

| What you notice | What to check first |
|---|---|
| Slow everywhere | Battery voltage, power budget and profile rate |
| Slides wide in curves | Cornering limit and grip |
| Repeated left/right corrections | Localization and LQR gains |
| Stops short or wobbles at the end | GoToPoint friction, braking prediction and final-adjustment gains |
| Pauses mid-path | Tracking error, lag, mandatory stops or sustained stall |

## Use it in autonomous

Create `SpeediDrive` first, then declare each path's heading type during INIT. All types use the
same start call: `drive.setSpline_withLQR(path)`.

```java
BezierSpline path = BezierSpline.withTangentialHeading(curve1, curve2);
// Later, in your autonomous state machine:
drive.setSpline_withLQR(path);
while (opModeIsActive() && !drive.isDone()) {
    drive.update();
}
```

Choose the factory for your path (all angles are radians, clockwise positive):

| Declaration | Robot heading |
|---|---|
| `BezierSpline.withTangentialHeading(curves...)` | Front follows the direction of travel |
| `BezierSpline.withReversedTangentialHeading(curves...)` | Back follows the direction of travel |
| `BezierSpline.withFixedHeading(Math.toRadians(90), curves...)` | Holds 90° throughout |
| `BezierSpline.withHeadingInterpolation(start, end, curves...)` | Turns along the whole path, independent of travel direction |
| `BezierSpline.withHeadingInterpolation(start, end, 0.2, 0.9, curves...)` | Turns between 20% and 90% of path length |

For smooth C2 paths through knots, the same factories accept a start derivative, end derivative,
and knots instead of curves. For example:

```java
BezierSpline path = BezierSpline.withTangentialHeading(startDerivative, endDerivative, knots);
```

The first control point (or knot) defines the intended trajectory start. It does **not** reset the
robot's odometry, and the robot does not need to be at exactly that pose. The drive uses measured
position and velocity every update. With a large initial offset it first uses the calibrated
GoToPoint controller to approach the declared start, holding the profile at 0%. It starts following
once within 3 cm and 3° and at rest. This preserves the full route instead of skipping ahead to a
possibly different branch of a loop. `drive.isAcquiringSpline()` reports this phase; `isDone()` stays
false throughout recovery and following. Sensor faults and sustained-stall detection still apply.

Small initial offsets go straight to normal LQR correction. Recovery starts beyond the larger of
3 cm and `crossTrackSlowdownStart`, or the larger of 3° and `headingSlowdownStart`. After recovery,
the profile is rebuilt for the actual entry speed and current planning settings. Keep localization
initialized to your best estimate of the robot's real placement; a path cannot detect an odometry
error that the sensors themselves do not report.

Interpolated turns take the shorter angle. Partial windows ease in and out; full-path turns change
heading at a constant rate per cm. As before, a standalone interpolated path replans from the measured
heading if it differs from the declared start by more than 3°. Chains preserve their declared headings.

To run several paths as one continuous route, declare `SplineChain route = new SplineChain(a, b, c)`
and run `drive.setSpline_withLQR(route)`. Each part keeps its own heading type. Joins must share a
position and heading; abrupt direction, curvature or heading-rate changes require a stop.

Bezier paths are planned in the background for their declared type. A ready profile is reused when
geometry, start state, calibration and battery budget still match; otherwise it replans at handover.
An unfinished background job can still delay the start. Chains can be prepared explicitly:

```java
SpeediDrive.PlannedPath next = drive.planSpline_withLQR(route); // during INIT
// Later:
drive.setSpline_withLQR(next);
```

Prepared handles can be started once. Invalid geometry, settings or localization still reject a start.
The old mode-specific LQR start/plan methods are removed: move their heading choice into the path
factory and use `setSpline_withLQR` / `planSpline_withLQR` for every type.
