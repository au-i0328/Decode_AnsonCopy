package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;

@TeleOp
public class TeleoperatedV1 extends LinearOpMode {
    private final FtcDashboard dash;

    {
        dash = FtcDashboard.getInstance();
    }

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(hardwareMap, RobotHardware.Alliance.RED);
        MultipleTelemetry telemetry = new MultipleTelemetry(this.telemetry, dash.getTelemetry());
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);

        State state = State.INIT;
        Gamepad gamepad = new Gamepad();
        Gamepad lastGamepad = new Gamepad();

        Pose2d currentPose, startPose = new Pose2d(0, 0, Math.toRadians(90.00));
        ElapsedTime timer1 = new ElapsedTime();
        ElapsedTime deltaTime = new ElapsedTime();
        ElapsedTime debounce = new ElapsedTime();

        double vertical, horizontal, pivot;
        boolean intakeOn = false, intakeReversed = false;
        boolean overrideStinger;

        waitForStart();
        drive.setPoseEstimate(startPose);
        robot.resetIMU();
        deltaTime.reset();
        currentPose = startPose;

        while (opModeIsActive()) {
            lastGamepad.copy(gamepad);
            gamepad.copy(gamepad1);
            vertical = -gamepad.left_stick_y;
            horizontal = gamepad.left_stick_x;
            pivot = -gamepad.right_stick_x;
            overrideStinger = gamepad.left_trigger > 0;
            currentPose = drive.getPoseEstimate();

            if (state == State.INIT) {
                if (gamepad.right_bumper && !lastGamepad.right_bumper) {
                    state = State.INTAKE;
                    robot.intakeOn();
                    intakeOn = true;
                    timer1.reset();
                }
            }

            else if (state == State.INTAKE) {
                if (intakeReversed) {
                    robot.intakeReverse();
                    robot.transferReverse();
                    robot.shooter.reverseLower();
                } else {
                    if (intakeOn) robot.intakeOff(); else robot.intakeOn();
                    robot.transferHold();
                    robot.shooter.powerOff();
                }

                if (gamepad.triangle && !lastGamepad.triangle) intakeOn = !intakeOn;

                if (gamepad.circle && !lastGamepad.circle) intakeReversed = !intakeReversed;

                if (gamepad.right_trigger > 0 && !(lastGamepad.right_trigger > 0)) {
                    state = State.ALIGNING;
                    timer1.reset();
                }
            }

            else if (state == State.ALIGNING) {
                robot.intakeHold();
                robot.transferHold();

                robot.shooter.setPowerCompensated(currentPose.vec());
                pivot = robot.imuX.align(currentPose.vec(), -pivot, deltaTime.seconds());

                if (robot.shooter.charged() || overrideStinger) {
                    state = State.FIRE;
                    timer1.reset();
                }

                if ((gamepad.left_bumper && !lastGamepad.left_bumper)
                        || (lastGamepad.right_trigger > 0 && !(gamepad.right_trigger > 0))) {
                    state = State.INTAKE;
                    robot.shooter.powerOff();
                    timer1.reset();
                }
            }

            else if (state == State.FIRE) {
                gamepad1.rumble(100);
                robot.intakeHold();

                robot.shooter.setPowerCompensated(currentPose.vec());
                pivot = robot.imuX.align(currentPose.vec(), -pivot, deltaTime.seconds());

                if (gamepad.right_bumper) {
                    if (!lastGamepad.right_bumper) debounce.reset();
                    robot.intakeFeed();

                    if (debounce.milliseconds() > 450 && robot.shooter.charged()) {
                        robot.shooter.feed();
                        debounce.reset();
                    } else if (debounce.milliseconds() > 200) robot.transferOff();
                    else robot.shooter.feed();
                } else {
                    robot.shooter.suspend();
                    robot.intakeHold();
                    robot.transferHold();
                    debounce.reset();
                }

                if ((gamepad.left_bumper && !lastGamepad.left_bumper)
                        || (lastGamepad.right_trigger > 0 && !(gamepad.right_trigger > 0))) {
                    robot.shooter.powerOff();
                    state = State.INTAKE;
                    timer1.reset();
                }

//                if (!overrideStinger && !robot.shooter.charged()) {
//                    state = State.ALIGNING;
//                    timer1.reset();
//                }
            }

            if (gamepad.touchpad && !lastGamepad.touchpad) {robot.resetIMU();}

            if (gamepad.dpad_left) robot.alliance = RobotHardware.Alliance.RED;
            if (gamepad.dpad_right) robot.alliance = RobotHardware.Alliance.BLUE;

            robot.imuX.controller.setCoefficients(
                    AQuickConfig.HEADING_P,
                    AQuickConfig.HEADING_I,
                    AQuickConfig.HEADING_D
            );

            robot.drivetrain.remote(vertical, horizontal, -pivot, robot.getIMU());
            drive.update();
            telemetry.addLine("XM1A1E2-" + robot.alliance);
            telemetry.addData("State", state);
            telemetry.addData("Pose", drive.getPoseEstimate());
            telemetry.addLine();
            telemetry.addLine(robot.shooter.charged() ? ">> CHARGED" : ">> ---");
            telemetry.addLine(robot.imuX.lockedOn() ? ">> LOCKED-ON" : ">> ---");
            telemetry.addLine();
            telemetry.addLine(overrideStinger ?
                    "||| OVERRIDDEN |||" : "AIM ASSIST || " + robot.imuX.getTelemetry()
            );
            telemetry.addData("Distance (m)", robot.shooter.getCalculatedDistX());
            telemetry.addData("Heading", Math.toDegrees(robot.getIMU())
                + " << " + robot.imuX.getTarget()
                + " (" + robot.imuX.getError() + ")"
            );
            telemetry.addData("Vel/Ang", robot.shooter.getCalculatedAngVel()
                + " << " + robot.shooter.getVelocity()
                + " (" + robot.shooter.getVelocityError() + ")"
            );
            telemetry.addData("Power", robot.shooter.getTargetPower()
                    + " << " + robot.shooter.getPower()
                    + " (" + robot.shooter.getPowerError() + ")"
            );
            telemetry.update();
            deltaTime.reset();
        }
    }

    enum State {
        INIT,
        INTAKE,
        ALIGNING,
        FIRE
    }
}
