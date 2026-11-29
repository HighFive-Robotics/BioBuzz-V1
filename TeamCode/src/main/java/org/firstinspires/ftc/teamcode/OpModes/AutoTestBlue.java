package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Core.Modules.DriveModule.Follower.SpeediDrive;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.BezierSpline;
import org.firstinspires.ftc.teamcode.Core.Util.Algorithm.SplineGenerator.CubicBezierCurve;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Pose;
import org.firstinspires.ftc.teamcode.Core.Util.Math.Vector;

@Autonomous
public class AutoTestBlue extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Pose startPose = new Pose(-162.88, -89.90, DistanceUnit.CM, 0, AngleUnit.DEGREES);
        SpeediDrive drive = new SpeediDrive(hardwareMap, startPose, telemetry, true);

        Pose trajectory1 = new Pose(-32.53681768558952, -130.24397652838428, DistanceUnit.CM, 0, AngleUnit.DEGREES);

        BezierSpline trajectory2 = BezierSpline.withTangentialHeading(
                new CubicBezierCurve(new Vector(-32.53681768558952, -130.24397652838428), new Vector(-32.53681768558952, -104.24894194430654), new Vector(-129.36708405823543, -66.76130731441049), new Vector(-148.79588973799127, -66.76130731441049)));

        BezierSpline trajectory3 = BezierSpline.withReversedTangentialHeading(
                new CubicBezierCurve(new Vector(-148.79588973799127, -66.76130731441049), new Vector(-141.6171100740681, -66.76130731441049), new Vector(-126.71852741256166, -60.06129653956205), new Vector(-118.05655021834062, -38.38439956331878)),
                new CubicBezierCurve(new Vector(-118.05655021834062, -38.38439956331878), new Vector(-109.39457302411958, -16.707502587075506), new Vector(-106.96920129718396, 19.946280590562612), new Vector(-100.0312172489083, 44.026088973799126)),
                new CubicBezierCurve(new Vector(-100.0312172489083, 44.026088973799126), new Vector(-93.09323320063265, 68.10589735703564), new Vector(-81.64263683101699, 79.61173094587056), new Vector(-72.17839246724891, 87.50875545851528)),
                new CubicBezierCurve(new Vector(-72.17839246724891, 87.50875545851528), new Vector(-62.71414810348084, 95.40577997116), new Vector(-55.236255745560356, 99.69399540761454), new Vector(-48.09590376335827, 103.93902391359654)),
                new CubicBezierCurve(new Vector(-48.09590376335827, 103.93902391359654), new Vector(-40.95555178115619, 108.18405241957855), new Vector(-34.15274017467249, 112.38589399508805), new Vector(-34.15274017467249, 119.85278384279476)));

        BezierSpline trajectory4 = BezierSpline.withHeadingInterpolation(Math.toRadians(-180), Math.toRadians(0), 0, 0.9,
                new CubicBezierCurve(new Vector(-34.15274017467249, 119.85278384279476), new Vector(-46.543174324755675, 120.31640957968936), new Vector(-51.76431558947164, 124.7885842870493), new Vector(-54.71925491266376, 129.0039574235808)),
                new CubicBezierCurve(new Vector(-54.71925491266376, 129.0039574235808), new Vector(-57.67419423585587, 133.2193305601123), new Vector(-58.36293161752413, 137.17790212581536), new Vector(-58.41403930131005, 140.47076965065503)),
                new CubicBezierCurve(new Vector(-58.41403930131005, 140.47076965065503), new Vector(-58.46514698509596, 143.7636371754947), new Vector(-57.87862497099953, 146.39080065947093), new Vector(-60.62828875545852, 159.29314683406113)));

        BezierSpline trajectory5 = BezierSpline.withHeadingInterpolation(Math.toRadians(0), Math.toRadians(-180), 0.2, 1,
                new CubicBezierCurve(new Vector(-60.62828875545852, 159.29314683406113), new Vector(-61.076904115602524, 152.75356930935246), new Vector(-56.08876611204546, 140.8683154235146), new Vector(-52.58299126637555, 128.7274099344978)),
                new CubicBezierCurve(new Vector(-52.58299126637555, 128.7274099344978), new Vector(-49.07721642070564, 116.58650444548104), new Vector(-47.05380473292289, 104.18994735328536), new Vector(-33.77527565502184, 96.7307423580786)));

        Pose trajectory6 = new Pose(-144.23823962882096, 118.66735807860263, DistanceUnit.CM, -180, AngleUnit.DEGREES);

        // SpeediDrive plans every spline in the background as soon as it is built, during INIT.
        int state = 1;
        telemetry.addLine("Ready to rumble");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            drive.stop();
            return;
        }
        drive.setTargetPose(trajectory1, true);

        while (opModeIsActive()) {
            if (drive.robotIsStuck || drive.sensorFault) {
                drive.stop();
                break;
            }
            switch (state) {
                case 1:
                    if (drive.isDone()) {
                        // Add completed-path mechanism actions here.
                        drive.setSpline_withLQR(trajectory2);
                        state++;
                    }
                    break;
                case 2:
                    if (drive.isDone()) {
                        // Add completed-path mechanism actions here.
                        drive.setSpline_withLQR(trajectory3);
                        state++;
                    }
                    break;
                case 3:
                    if (drive.isDone()) {
                        // Add completed-path mechanism actions here.
                        drive.setSpline_withLQR(trajectory4);
                        state++;
                    }
                    break;
                case 4:
                    if (drive.isDone()) {
                        // Add completed-path mechanism actions here.
                        drive.setSpline_withLQR(trajectory5);
                        state++;
                    }
                    break;
                case 5:
                    if (drive.isDone()) {
                        // Add completed-path mechanism actions here.
                        drive.setTargetPose(trajectory6, true);
                        state++;
                    }
                    break;
                case 6:
                    if (drive.isDone()) {
                        drive.stop();
                        state++;
                    }
                    break;
            }
            drive.update();
        }
        drive.stop();
    }
}