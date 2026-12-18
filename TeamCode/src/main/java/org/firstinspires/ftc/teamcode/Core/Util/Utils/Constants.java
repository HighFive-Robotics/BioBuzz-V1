package org.firstinspires.ftc.teamcode.Core.Util.Utils;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Util.Hardware.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;

/*
This file is ordered to match the calibration in README.md. Work top to bottom: every group is marked
with the step that fills it and the opmode the numbers come from. A group marked FILL IN holds values
you measure or calculate; a group marked CHOOSE holds values you tune and validate.

  Step 0  robot geometry ....................... Constants (below)
  Step 1  names and motor directions ........... DeviceNames, MecanumChassisConstants
  Step 2  Pinpoint localizer ................... LocalizerConstants
  Step 3  GoToPoint friction ................... MecanumChassisConstants
  Step 4  physical braking ..................... GoToPointConstants, LQRSplineConstants
  Step 5  GoToPoint PID ........................ GoToPointConstants
  Step 6  LQR drive model ...................... LQRSplineConstants
  Step 7  LQR gains ............................ LQRSplineConstants
  Step 9  repeatable bias ...................... LQRSplineConstants
  Step 10 speed and curve limits ............... LQRSplineConstants
  Step 11 endpoint ............................. LQRSplineConstants

Steps 8 and 12 change nothing here: they drive and validate what the steps above produced.
Dashboard edits are lost at the next restart. Write a good value in here, with its date and the
battery voltage it was measured at.
*/
@Config
public class Constants {
    // Shared normalization convention for friction and drive-model calibration.
    public static final double DRIVE_REFERENCE_VOLTAGE = 13.0;
    // ---- Step 0: robot geometry -----------------------------------------------------------------
    // FILL IN with a tape measure; used for drawing and for path clearance.
    public static double robotWidthInCMs = 388;//LEFT TO RIGHT DISTANCE(positive always)
    public static double robotLengthInCMs = 432;//FRONT TO BACK DISTANCE(positive always)

    // Not calibration: competition switches.
    public static boolean useDashboard = true;//TODO Should be false after the autos is done so loop time is better
    public static boolean disableWarningErrors = false; //TODO Should be true after the autos is done so no crashes happen during comps
    public static final double WAIT_TIME_VARIABLE = 99999999.991; //IGNORE

    // ---- Step 1: hardware names -----------------------------------------------------------------
    // FILL IN to match the Driver Station configuration.
    @Config
    public static class DeviceNames {
        public static String leftFrontMotorName = "LFM";
        public static String leftBackMotorName = "LBM";
        public static String rightFrontMotorName = "RFM";
        public static String rightBackMotorName = "RBM";
        public static String ptoServoName = "PTO";
        public static String blockerServoName = "B";
        public static String armLeftServoName = "FAL";
        public static String armRightServoName = "FAR";
        public static String intakeMotorName = "IM";
        public static String transferMotorName = "TM";
        public static String breakBeamNameUp = "BU";
        public static String breakBeamNameDown = "BD";
        public static String hoodServoName = "H";
        public static String flywheelMotorName = "SM";
        public static String turretServoName = "T";
        public static String ledName = "L";
        public static String pinPointName = "odo";
    }

    @Config
    public static class MecanumChassisConstants {
        // ---- Step 1: motor directions -----------------------------------------------------------
        // FILL IN from "MotorConfigTest": flip the flag of any wheel that spins backwards there.
        // Then drive by hand: if a positive turn goes counter-clockwise, flip shouldReverseHeadingPower.
        public static boolean shouldReverseLeftForwardMotor = false;
        public static boolean shouldReverseRightForwardMotor = true;
        public static boolean shouldReverseLeftBackMotor = false;
        public static boolean shouldReverseRightBackMotor = true;
        public static boolean shouldReverseHeadingPower = false;

        // ---- Step 3: GoToPoint friction ---------------------------------------------------------
        // FILL IN from "MinimumPowerToOvercomeFrictionDrivetrainTuner", voltage corrected to 13V
        // (measuredPower * measuredVoltage / 13). Order is leftFront, leftBack, rightFront, rightBack.
        // Only the GoToPoint wrapper uses these; the LQR follower uses its own kS from Step 6.
        // Existing Step 3 values converted once from 12V by multiplying by 12/13.
        public static double[] minPowersToOvercomeStaticFriction = new double[]{
                0.2967456246153847,// leftFront
                0.35436478769230767,// leftBack
                0.3109573702564103,// rightFront
                0.39258516// rightBack
        };
        // FILL IN from "Kinetic Kstatic Tuner", already normalized to the same 13V convention.
        public static double minPowerToOvercomeKineticFriction = 0.13938461538461538;
        // FILL IN from "SWITCH_FROM_STATIC_TO_KINETIC_FRICTIONTuner".
        public static final int SWITCH_FROM_STATIC_TO_KINETIC_FRICTION = 94;//In MS

        // Not calibration: optional slow-down multipliers for GoToPoint. Keep at 1 while calibrating.
        // The final copies hold the value to return to, so each pair must stay in this order.
        public static double lateralMultiplier = 1;
        /// In case u want slower heading rate of change at GoToPoint
        public static final double Lateral = lateralMultiplier;
        /// In case u want slower lateral rate of change(can also correct strafing imperfections)
        public static double forwardMultiplier = 1;
        public static final double Forward = forwardMultiplier;
        /// In case u want slower heading rate of change at GoToPoint
        public static double headingMultiplier = 1;
        public static final double Heading = headingMultiplier;

        public static void resetMultipliers() {
            headingMultiplier = Heading;
            lateralMultiplier = Lateral;
            forwardMultiplier = Forward;
        }
    }

    @Config
    public static class LocalizerConstants {
        // ---- Step 2: Pinpoint localizer ---------------------------------------------------------
        // SPEEDI frame: X right positive, Y forward positive, heading CLOCKWISE positive.
        // FILL IN the pod type, then fix the three directions in "LocalizationTest" by pushing the
        // robot: forward -> Y up, right -> X up, turn right -> heading up.
        public static GoBildaPinpointDriver.GoBildaOdometryPods typeOfEncoders = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        //turn the robot RIGHT by hand: if the heading number goes DOWN instead of UP, flip this flag
        //(it is the ONLY place the heading direction is decided, everything else follows from it)
        public static boolean shouldReverseHeading = true;
        public static boolean shouldReverseLateralEncoder = true;
        public static boolean shouldReverseForwardEncoder = false;

        // FILL IN from "Odometry Pod Offsets Tuner" AFTER the directions above are right.
        //how far SIDEWAYS (mm) from the robot's center of rotation the X (forward) pod is: LEFT of center is positive, RIGHT is negative
        public static double xPodOffsetInMM = 0;
        //how far FORWARD (mm) from the robot's center of rotation the Y (strafe) pod is: FORWARD of center is positive, BACKWARDS is negative
        public static double yPodOffsetInMM = 52;

        // Pod travel in cm per tick, also used by "Odometry Pod Offsets Tuner".
        // Match your installed pods: 4-bar = 1 / (19.89436789 * 10), swingarm = 1 / (13.26291192 * 10).
        public static final double cmPerTickForward = 1.0 / (19.89436789 * 10.0);
        public static final double cmPerTickLateral = 1.0 / (19.89436789 * 10.0);

        // Not used by the Pinpoint path: TwoWheelLocalizer only.
        public static double perpXTicks = 0.0; // x position of the perpendicular encoder (in tick units)
        public static double parYTicks = 0.0; // y position of the parallel encoder (in tick units)
        public static RevHubOrientationOnRobot.LogoFacingDirection logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
        public static RevHubOrientationOnRobot.UsbFacingDirection usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    @Config
    public static class GoToPointConstants {
        // ---- Step 4: physical braking -----------------------------------------------------------
        // FILL IN from "Braking Deceleration Tuner": axis 0 gives forwardDeceleration, axis 1 gives
        // lateralDeceleration (cm/s^2). Check the prediction in "Test Predicted Pose" before moving on.
        public static double forwardDeceleration = 327.2165639987773; //Deceleration for velocity-based stopping
        public static double lateralDeceleration = 317.42280055717083;
        public static boolean shouldUsePhysicalBraking = true;//TODO IF THIS IS TRUE DO NOT ADD kD TO THE tPIDCoeff_GoToPoint AND ADJUST (xDeceleration and yDeceleration) INSTEAD

        // ---- Step 5: GoToPoint PID --------------------------------------------------------------
        // CHOOSE with "ChassisPIDTuner": raise p until the robot arrives fast without oscillating.
        public static PIDCoefficients
                tPIDCoeff_GoToPoint = new PIDCoefficients(0.13, 0, 0.0),
                hPIDCoeff_GoToPoint = new PIDCoefficients(1, 0, 0.005);

        //slower, precise PID used near the target for the final adjustment
        public static boolean useFinalAdj = true;
        public static PIDCoefficients
                tPIDCoeff_finalAdj = new PIDCoefficients(0.1, 0, 0.005),
                hPIDCoeff_finalAdj = new PIDCoefficients(0.7, 0, 0.0075);

        // Not calibration: when GoToPoint considers itself stopped and whether it keeps holding.
        public static double velocityThreshold = 7; //velocity treshold for knowing when the robot is stopped quicker than becoming 0
        public static boolean holdFinalPoint = true;
        // A bump or a brief block must not terminate an auto. Any translation/rotation resets this.
        public static double stuckTimeoutSeconds = 3.0;
    }

    @Config
    public static class LQRSplineConstants {
        // ---- Step 4: physical braking (heading) -------------------------------------------------
        // FILL IN from "Braking Deceleration Tuner" axis 2, in rad/s^2. 0 uses the kS/kV/kA model instead.
        public static double headingBrakingDeceleration = 24.211416263346;

        // ---- Step 6: LQR drive model ------------------------------------------------------------
        // FILL IN all nine together from "LQR Drive Model Tuner" (axis 0 forward, 1 strafe, 2 heading),
        // only from runs that report PASS. Model: powerAt13V = kS*sign(v) + kV*v + kA*a.
        // Translation is cm/s and cm/s^2, heading is rad/s and rad/s^2.
        // Step 7b "Test LQR Straight Profile" can refine these three using independent passes.
        // After X, copy the forward model AND its two recalculated along gains together.
        public static double forwardKS = 0.0558387119544784;//axis 0
        public static double forwardKV = 0.003753833306129859;
        public static double forwardKA = 0.001408239770415398;
        public static double strafeKS = 0.15373822162232273;//axis 1
        public static double strafeKV = 0.004239533626939282;
        public static double strafeKA = 0.0016345499458966847;
        public static double headingKS = 0.08367732548814154;//axis 2
        public static double headingKV = 0.126818022836983;
        public static double headingKA = 0.015967508556188285;
        // The voltage the nine values above are normalized to. 0 means unknown: no compensation.
        public static double modelReferenceVoltage = DRIVE_REFERENCE_VOLTAGE;

        // ---- Step 7: LQR gains -----------------------------------------------------------------
        // FILL IN all six from "LQR Gain Calculator", recomputed after ANY drive model change.
        // Each axis is one solution: never edit a single gain, change the weights and regenerate.
        public static double alongKPosition = 0.017581812850126166;
        public static double alongKVelocity = 0.005153825550976613;
        public static double crossKPosition = 0.024675891472963028;
        public static double crossKVelocity = 0.007144268795420041;
        public static double headingKPosition = 1.1923800322349059;
        public static double headingKVelocity = 0.22458315744783364;

        // ---- Step 9: repeatable bias -----------------------------------------------------------
        // CHOOSE from zero upwards in "Test LQR Spline", only once Step 8 tracking is stable:
        // cross for a constant sideways offset, heading for a constant heading offset.
        public static double crossIntegralGain = 0;
        public static double headingIntegralGain = 0;
        public static double crossIntegralPowerLimit = 0.1;
        public static double headingIntegralPowerLimit = 0.07;
        public static double pathIntegralLeak = 0.4;
        //cm/s: how the static friction feedforward fades in with planned axis velocity. It is also the
        //speed under which the endgame treats the robot as standing still. Raise it if the robot
        //chatters while nearly stopped
        public static double frictionVelocityDeadband = 3;
        public static double frictionOmegaDeadband = 0.3;//rad/s under which the heading kS term fades to 0

        // ---- Step 10: speed and curve limits ---------------------------------------------------
        // CHOOSE in "Test LQR Spline". The max velocity follows from the model in Step 6, so there is
        // no max velocity to set here. Keep the budget above the three kS values added together.
        public static double profilePowerBudget = 0.85;//Planning duty budget; leaves 15% headroom. Validate peak/RMS error after raising.
        //Share of full duty a plan made in the background must still leave for feedback when the battery
        //has sagged since planning; otherwise the path is replanned at the handover. At 0.85 budget a
        //0.10 reserve allows about a 5.5% voltage drop; at 0.90 or above, any drop forces a replan.
        public static double planCorrectionReserve = 0.10;
        public static double maxAcceleration = 326.30007267108255;//cm/s^2 along the path; verify repeatable acceleration/grip, not just an observed peak
        public static double maxDeceleration = 250;//cm/s^2 along the path; keep margin against measured braking in all travel directions
        //cm/s^2 SIDEWAYS: how hard the robot can corner before the wheels slip. This is what makes the
        //robot slow down for tight curves. Lower it if the robot slides wide in curves, raise it for more speed
        public static double maxLateralAcceleration = 218.9737760701186;
        //Sampling count for the complete path/chain, planned before driving. Increase for long chains
        //or sharp features; validate the planned path and tracking after changing it.
        public static int profileSamples = 200;

        // Error recovery settings: these scale the planned speed, not the trajectory's top-speed limit.
        // A scale of 1 means full planned speed, which may already be lower in curves.
        // The larger of the sideways/heading slowdown demands wins, then the lag multiplier applies.
        // Motor saturation can also request slowdown; rate smoothing and physical limits still apply.

        // Normal slowdown floor, from 0 to 1: 0.25 means 25% of planned speed during large errors.
        // Raise to retain more speed during recovery; lower to give corrections more time.
        // Lag is applied separately and can reduce the final scale below this floor, down to zero.
        public static double minPathSpeedScale = 0.25;

        // Allowed lag behind the moving profile target, in cm; must be positive.
        // With 4: no lag slowdown through 4 cm, half rate at 6 cm, pause requested at 8 cm.
        // A profile pause still allows motor corrections to catch up; it does not declare completion.
        // Raise to allow the target farther ahead before slowing; lower to keep it closer to the robot.
        public static double alongLagTolerance = 4;

        // Sideways error in cm where slowdown STARTS. Corrections still act below this threshold.
        // Raise to tolerate more sideways error at full planned speed; lower to slow sooner.
        public static double crossTrackSlowdownStart = 5;

        // Sideways error in cm where slowdown reaches minPathSpeedScale; keep above Start.
        // Slowdown blends smoothly from Start to End. Raise End for a more gradual reduction.
        // This is a recovery threshold, not the desired tracking accuracy or an allowed-error limit.
        public static double crossTrackSlowdownEnd = 10;

        // Absolute heading error in DEGREES where slowdown starts; heading correction always acts.
        // Raise to tolerate more heading error before slowing; lower to slow sooner.
        public static double headingSlowdownStart = 5;

        // Heading error in DEGREES where slowdown reaches minPathSpeedScale; keep above Start.
        // Raise End to spread the slowdown over a wider heading-error range.
        public static double headingSlowdownEnd = 12;

        // Maximum decrease in profile scale per second (positive), NOT acceleration in cm/s^2.
        // At 2, dropping from 1.0 to 0.25 takes at least 0.375 s; smoothing/limits may take longer.
        // Raise for quicker slowdown when errors grow; lower for gentler, slower recovery response.
        public static double pathScaleDropRate = 2;

        // Maximum increase in profile scale per second (positive) as tracking recovers.
        // At 2, rising from 0.25 to 1.0 takes at least 0.375 s; smoothing/limits may take longer.
        // Raise to regain planned speed sooner; lower for a gentler return to speed.
        public static double pathScaleRiseRate = 2;

        // Caps along-path and sideways feedback EACH at +/- this model-reference power value,
        // before battery compensation and wheel allocation. Also caps each legacy XY PID command.
        // Planned driving power is separate. Raise for more corrective authority; too much can
        // cause sharp corrections and leave less wheel power for progress. Lower softens recovery.
        public static double maxCorrectionPower = 0.4;

        // Rotational power cap (0..1) during allocation, AFTER battery compensation; includes
        // planned rotation plus heading correction. This is not a turning-speed limit in deg/s.
        // Raise for more turning authority; lower reserves more room for translation but may
        // increase heading lag. Rotation and translation still share the same wheel-power limits.
        public static double maxHeadingPower = 0.9;
        //how much of the heading PID is allowed BEFORE the handover (translation gets none until then)
        public static double headingPidAuthorityOnPath = 0;//LQR already controls heading during motion
        // Response settings, not measured robot constants. Physical power/braking limits still apply.
        public static double pathRateResponseSeconds = 0.15;
        public static double frictionResponseSeconds = 0.06;
        // Two averaging windows produce consistent, continuous s/v/a for rest-to-rest profiles. Tuned for
        // speed: the whole smoothed path is slowed to satisfy its single worst point, so the jerk limit
        // sets most of smoothing's cost. At 0.08s / 4000 smoothing added 1.71s to the 5-path test auto;
        // 0.05s / 8000 adds 0.65s. Going further (0.04s / 10000) saves only 0.14s more for 25% more jerk.
        // If the robot visibly jerks or slips at acceleration changes, step back towards 0.08s / 4000.
        public static double profileSmoothingSeconds = 0.05;
        public static double maxProfileJerk = 8000;//cm/s^3, nominal tangential profile (before feedback retiming)

        // ---- Step 11: the endpoint -------------------------------------------------------------
        // Reuse Step 5's calibrated GoToPoint after the LQR profile finishes its braking phase.
        public static boolean useGoToPointEndgame = true;
        public static double endgamePositionTolerance = 5;//cm; separate from the path tracking band
        public static double endgameHeadingTolerance = 3;//degrees
        public static double endgameBlendSeconds = 0.15;//one-way command transition, no odometry reset
        // The settings below are only for the legacy LQR endgame when the option above is false.
        // CHOOSE with "LQR Endgame PID Tuner", in this order: breakaway power, then p, then d, then i.
        //Power the follower may add at the very END of the path to break the wheels loose from a
        //standstill. Once the profile runs out of path the feedforward is gone and the LQR gains alone
        //are worth ~0.02 power per cm and per degree, far below the ~0.2 it takes to start moving, so
        //without this the robot freezes short of the endpoint and nudges around it until it times out.
        //Raise it if the last centimeters never close, lower it if the robot jitters on the spot, 0 disables it
        public static double terminalBreakawayPower = 0.1;
        //The PID trim is the ENDGAME controller. The LQR owns the path; the PID owns the last bit of it,
        //where the feedforward has faded to nothing and the LQR gains alone are too weak to move the
        //robot. It is held back for most of the trajectory so it can never fight the LQR or wind its I
        //term up, then ramped in over the tail
        public static PIDCoefficients xyPIDCoeff_LQR = new PIDCoefficients(0.25, 0.02, 0);
        public static PIDCoefficients hPIDCoeff_LQR = new PIDCoefficients(1.2, 0.1, 0);
        //Fraction after which PID trim may ramp in, also limited to pidHandoverDistance from the end.
        public static double pidHandoverFraction = 0.9;
        public static double pidHandoverDistance = 15;//cm: keep endpoint PID out of long-path cruising

        // CHOOSE the accuracy an auto has to reach before a path counts as finished.
        public static double positionTolerance = 5;//cm
        public static double headingTolerance = 5;//degrees
        public static double velocityTolerance = 15;//cm/s
        public static double angularVelocityTolerance = 10;//degrees/s

        // Legacy: read by nothing in the current follower, kept so old configs still compile.
        @Deprecated public static double slowdownDemandThreshold = 0.5;//legacy; recovery now uses geometric error
        @Deprecated public static double frictionPowerDeadband = 0.10;//legacy measured-velocity friction shaping
    }

    // Not part of the calibration order: the optional vectorial spline follower, plus the sampling
    // resolution every spline uses for its length table.
    @Config
    public static class FollowerConstants {
        public final static int resolution = 1000;
        public static double TotalMassOfRobot = 9.5; //In KG
        public static double CentripetalScalingFactor = 0.00032;
        public static boolean shouldBrake = true;
        public static PIDCoefficients
                tPIDCoeff_SplineFollower = new PIDCoefficients(0.11, 0, 0.001),
                hPIDCoeff_SplineFollower = new PIDCoefficients(0.5, 0, 0.001);
    }

    public enum Color{
        Blue,
        Red,
        Yellow,
        Green,
        Purple,
        None
    }

    public static class IntakeConstants {

        @Config
        public static class IntakeSensorsConstants {
            public static double safetyPercentage = 90; // %
            public static double sensorTime = 300; //in ms
            public static double maxCurrentDrawnIntake = 2.5; //in Amps
        }

        @Config
        public static class ArmIntake {
            public static double collectPose = 0.87;
            public static double waitPose = 0.2;
        }

        @Config
        public static class IntakePowers {
            public static double collectPowerIntake = 1;
            public static double antiControlPowerIntake = 0.5;
            public static double reversePowerIntake = -1;
            public static double waitPowerIntake = 0;
        }

        @Config
        public static class TransferPowers {
            public static double powerTransfer = 1;
            public static double powerTransferBaseTransfer = 0.85;
            public static double collectPowerTransfer = 0.8;
            public static double reversePowerTransfer = -1;
            public static double waitPowerTransfer = 0;
        }

        @Config
        public static class PTOPositions {
            public static double coupledPose = 0.3;
            public static double uncoupledPose = 0;
        }

        @Config
        public static class BlockerPositions {
            public static double openPose = 0.1;
            public static double closedPose = 0.3;
        }
    }

    public static class OuttakeConstants{

        @Config
        public static class TurretConstants {
            public static double centerToCornerDistance = 7.5;//in cm
            public static double minimumErrorAngleForWalls = Math.PI / 5;
            public static double targetAngleFlowerCenter = -Math.PI / 2;
            public static double targetAngleFlowerLeft = -Math.PI / 4;
            public static double targetAngleFlowerRight = - 3 * Math.PI / 4;
            public static double targetAngleAudienceCenter = Math.PI / 2;
            public static double targetAngleAudienceLeft = 3 * Math.PI / 4;
            public static double targetAngleAudienceRight = Math.PI / 4;

            public static Pose RedHiveAudienceCenter = new Pose(-147.5,150, DistanceUnit.CM);
            public static Pose RedHiveAudienceLeft = new Pose(RedHiveAudienceCenter.getX(DistanceUnit.CM),RedHiveAudienceCenter.getY(DistanceUnit.CM) - centerToCornerDistance, DistanceUnit.CM);
            public static Pose RedHiveAudienceRight = new Pose(RedHiveAudienceCenter.getX(DistanceUnit.CM),RedHiveAudienceCenter.getY(DistanceUnit.CM) + centerToCornerDistance, DistanceUnit.CM);
            public static Pose RedHiveFlowerCenter = new Pose(-205,150, DistanceUnit.CM);
            public static Pose RedHiveFlowerLeft = new Pose(RedHiveFlowerCenter.getX(DistanceUnit.CM),RedHiveFlowerCenter.getY(DistanceUnit.CM) - centerToCornerDistance, DistanceUnit.CM);
            public static Pose RedHiveFlowerRight = new Pose(RedHiveFlowerCenter.getX(DistanceUnit.CM),RedHiveFlowerCenter.getY(DistanceUnit.CM) + centerToCornerDistance, DistanceUnit.CM);

            public static final double encoderResolution = 8192;
            public static final double encoderResolutionHalf = 4096;

            public static double ticksTolerance = 20;
            public static double distanceXFromCenter = 0, distanceYFromCenter = 0.4;
            public static double minTurretPose = 0.015, maxTurretPose = 0.985;
            public static double  angleRadiansConstant = 17 * Math.PI / 18;
            public static double  angleDegreesConstant = 170;

            public static double positionTest = 0.5, degreeTest = 0;
        }

        @Config
        public static class FlywheelConstants {
            public static double ticksPerMotorRev = 28;
            public static double targetTest = 3250;

            public static double kS = 0.1;
            public static double kV = 0.000135;
            public static double kA = 0.0003;

            public static double kP = 0.003;
            public static double kI = 0.0;
            public static double kD = 0.0;
            public static double maxAccelerationRpmS = 3250;
            public static double tolerance = 40;

            /*
            public static double shotDropFraction = 0.03;
            public static double maxSpeedFraction = 0.95;
            public static double manualRpmMultiplier = 1.0;*/

            public static double[] curveDistanceM = {0.750, 1.000, 1.500, 2.000, 2.500, 3.000, 3.500};
            public static double[] curveRpm = {2307.0, 2367.0, 2516.0, 2695.0, 2875.0, 3050.0, 3239.0};
            public static double[] curveSlope = {220.666667, 262.726531, 325.256098, 358.997214, 354.929577, 363.461538, 392.000000};
        }
    }
}
