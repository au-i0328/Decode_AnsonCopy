package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.drive.SampleMecanumDrive;

@Autonomous
public class AutonomousRedClose extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware(hardwareMap, RobotHardware.Alliance.RED);
        State state = State.INIT;
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
        MultipleTelemetry telemetry = new MultipleTelemetry(this.telemetry, FtcDashboard.getInstance().getTelemetry());

        PartialRoadrunnerHelper roadrunner = new PartialRoadrunnerHelper(
                drive, robot.drivetrain::remote,
                new JoystickCoefficients(1, -1, 1)
        );
        roadrunner.setPIDCoefficients(Axis.X, 0.12, 0.0001, 0.0001);
        roadrunner.setPIDCoefficients(Axis.Y, 0.07, 0.0001, 0.0001);
        roadrunner.setPIDCoefficients(Axis.HEADING, 0.8, 0, 0);
        roadrunner.setToleranceX(0.5);
        roadrunner.setToleranceY(0.5);

        ElapsedTime timer1 = new ElapsedTime();

        Pose2d currentPose, startPose = new Pose2d(-62.80, 32.95, Math.toRadians(270.00));
        Pose2d shootPose1 = new Pose2d(-17.37, 25.44, Math.toRadians(325.00));
        Pose2d shootPose2 = new Pose2d(55.61, 22.17, Math.toRadians(342.50));
        Pose2d parkPose = new Pose2d(36.05, 17.64, Math.toRadians(90.00));

        Pose2d[] intakePoses = {
                new Pose2d(),
                new Pose2d(-13.30, 15.94, Math.toRadians(270.00)),
                new Pose2d(9.50, 15.94, Math.toRadians(270.00)),
                new Pose2d(31.50, 15.94, Math.toRadians(270.00))
        };

        int cycle = 1;

        waitForStart();
        robot.resetIMU();
        roadrunner.setPoseEstimate(startPose);
        while (opModeIsActive()) {
            currentPose = roadrunner.getPoseEstimate();
            if (state == State.INIT) {state = State.PATH; timer1.reset();}

            else if (state == State.PATH) {
                roadrunner.setTarget(intakePoses[cycle]);
                robot.transferHold();

                if (roadrunner.isInPosition() || timer1.milliseconds() > 2500) {
                    state = State.INTAKE;
                    roadrunner.enablePowerLimit();
                    timer1.reset();
                }
            }

            else if (state == State.INTAKE) {
                if (timer1.milliseconds() > 400) {
                    roadrunner.setTargetY(60.41);
                    robot.intakeOn();
                    robot.shooter.setPowerCompensated(currentPose.vec());

                    if (roadrunner.isInPosition() || timer1.milliseconds() > 2000) {
                        state = State.LOCK_ON;
                        robot.intakeOff();
                        roadrunner.disablePowerLimit();
                        timer1.reset();
                    }
                }
            }

            else if (state == State.LOCK_ON) {
                roadrunner.setTarget(cycle == 3 ? shootPose2 : shootPose1);
                robot.shooter.setPower(cycle == 3 ? 0.54 : 0.4);
                robot.transferHold();

                if (roadrunner.isInPosition() || timer1.milliseconds() > 2500) {
                    state = State.FIRE;
                    timer1.reset();
                }
            }

            else if (state == State.FIRE) {
                if (timer1.milliseconds() > 1201) {
                    if (cycle == 3) {
                        state = State.PARK;
                        robot.intakeOff();
                    } else {
                        cycle += 1;
                        state = State.PATH;
                    }
                    robot.intakeOff();
                    robot.shooter.powerOff();
                    timer1.reset();
                }
                else if (timer1.milliseconds() > 1200) {robot.intakeOff(); robot.transferHold();}
                else if (timer1.milliseconds() > 1000) {robot.intakeFeed(); robot.shooter.feed();}
                else if (timer1.milliseconds() > 700) {robot.intakeOff(); robot.transferHold();}
                else if (timer1.milliseconds() > 500) {robot.intakeFeed(); robot.shooter.feed();}
                else if (timer1.milliseconds() > 200) {robot.intakeOff(); robot.transferHold();}
                else {robot.intakeFeed(); robot.shooter.feed();}
            }

            else if (state == State.PARK) {
                roadrunner.setTarget(parkPose);
                robot.shooter.powerOff();
                robot.transferOff();
                robot.intakeOff();
                if (roadrunner.isInPosition()) {roadrunner.kill(); state = State.END;}
            }

            roadrunner.update();
            telemetry.addLine("XM1A2/A, Red, Close");
            telemetry.addData("State", state);
            telemetry.addLine(roadrunner.toTelemetry());
            telemetry.update();
        }
    }

    enum State {
        INIT,
        PATH,
        INTAKE,
        LOCK_ON,
        FIRE,
        PARK,
        END
    }
}
