package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Objects;

public class RobotHardware {
    Alliance alliance;
    DcMotorEx frontLeft, frontRight, backLeft, backRight;
    DcMotorEx intake, transfer, shooterUpper, shooterLower;
    IMU imu;
    IMUAlignModule imuX;
    Drivetrain drivetrain;
    Shooter shooter;

    public static final Vector2d GOAL_RED = new Vector2d(-69.50, 69.50);
    public static final Vector2d GOAL_BLUE = new Vector2d(69.50, 69.50);

    public static final double G = 9.80665;  // ms^-2
    public static final double SHOOTER_ANGLE = 43.029558;  // with horizontal
    public static final double SHOOTER_HEIGHT = 0.27568787;  // metres
    public static final double SHOOTER_OFFSET = 0.09821811;  // metres
    public static final double SHOOTER_RADIUS = 1.5 / 39.37;  // metres
    public static final double SHOOTER_RPM = 1150;
    public static final double SHOOTER_MAX_ANG_VEL = SHOOTER_RPM / 60 * 2 * Math.PI;  // rad/s
    public static final double GOAL_HEIGHT = 46.25 / 39.37;  // metres
    public static final double DISTANCE_SCALING_DEFAULT = 2.306;  // metres
    public static final double FRICTION_COMPENSATION = 1.105;

    public RobotHardware(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        shooterUpper = hardwareMap.get(DcMotorEx.class, "shooterUpper");
        shooterLower = hardwareMap.get(DcMotorEx.class, "shooterLower");
        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
        )));

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterLower.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterUpper.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        drivetrain = new Drivetrain(frontLeft, frontRight, backLeft, backRight);
        shooter = new Shooter(shooterUpper, shooterLower, transfer, SHOOTER_RPM);
        imuX = new IMUAlignModule(imu);
    }

    public void intakeOn() {
        intake.setPower(0.7);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intakeOff() {
        intake.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intakeHold() {
        intake.setPower(0.01);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intakeFeed() {
        intake.setPower(1);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intakeReverse() {
        intake.setPower(-1);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void transferOn() {
        transfer.setPower(1);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void transferOff() {
        transfer.setPower(0);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void transferHold() {
        transfer.setPower(-0.5);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void transferReverse() {
        transfer.setPower(-1);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public double getIMU() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void resetIMU() {imu.resetYaw();}

    public class Shooter {
        private final DcMotorEx upper, lower, feed;
        private final double RPM;
        private double targetPower;
        private double calculatedDistX = 0;
        private double calculatedAngVel = 0;

        public Shooter(DcMotorEx upper, DcMotorEx lower, DcMotorEx feed, double rpm) {
            this.upper = upper;
            this.lower = lower;
            this.feed = feed;
            RPM = rpm;
        }

        public double calculate(double distX) {
            // Everything in SI units, i.e. metres, kilograms, seconds
            // Calculated with physics, assuming constant acceleration and negligible friction
            double distY = GOAL_HEIGHT - SHOOTER_HEIGHT;  // metres
            double t = Math.sqrt(2 * (distX * Math.tan(Math.toRadians(SHOOTER_ANGLE)) - distY) / G);
            double velocity = distX / (t * Math.cos(Math.toRadians(SHOOTER_ANGLE)));
            this.calculatedAngVel = velocity / SHOOTER_RADIUS / 2 / 39.37 * FRICTION_COMPENSATION;
            return calculatedAngVel;
        }

        public double calculateDistX(Vector2d pose) {
            calculatedDistX = pose.distTo(alliance == Alliance.RED ? GOAL_RED : GOAL_BLUE) / 39.37;
            return calculatedDistX;
        }

        public void setPower(double power) {
            targetPower = power;
            upper.setPower(power);
            lower.setPower(power);
            upper.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        public void setVelocity(double angularVel) {
            targetPower = angularVel / getMaxVelocity();
            upper.setVelocity(angularVel, AngleUnit.RADIANS);
            lower.setVelocity(angularVel, AngleUnit.RADIANS);
            upper.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        public double setPower(Vector2d pose) {
            double distX = calculateDistX(pose);
            setVelocity(calculate(distX) * (1 + 0.05 * Math.log(distX / DISTANCE_SCALING_DEFAULT)));
            return distX;
        }

        public void setPowerCompensated(Vector2d pose) {
            double distX = calculateDistX(pose);
            setVelocity(calculate(distX + SHOOTER_OFFSET)
                    * (1 + 0.05 * Math.log(distX / DISTANCE_SCALING_DEFAULT)));
        }

        public void powerOff() {
            upper.setPower(0);
            lower.setPower(0);
        }

        private double rpmToVelocity(double rpm) {return rpm * 2 * Math.PI / 60;}
        public double getMaxVelocity() {return rpmToVelocity(RPM);}

        public double getVelocity() {
            return Math.min(upper.getVelocity(AngleUnit.RADIANS),
                    lower.getVelocity(AngleUnit.RADIANS));
        }

        public double getTargetVelocity() {return getMaxVelocity() * targetPower;}
        public double getVelocityError() {return getVelocity() - getTargetVelocity();}

        public boolean charged(double threshold) {
            return getTargetVelocity() <= getVelocity() + threshold;
        }

        public boolean charged() {return charged(0.005);}

        public double getPower() {return upper.getPower();}
        public double getPowerError() {return getPower() - targetPower;}
        public double getTargetPower() {return targetPower;}
        public double getCalculatedDistX() {return calculatedDistX;}
        public double getCalculatedAngVel() {return calculatedAngVel;}

        public void feed() {feed.setPower(1); feed.setMode(DcMotor.RunMode.RUN_USING_ENCODER);}
        public void suspend() {
            feed.setPower(-0.01);
            feed.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        public void reverseLower() {
            lower.setPower(-1);
            lower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    public class IMUAlignModule {
        private final IMU imu;
        private boolean enabled;
        private double toleranceDeg;
        private Double target;

        public final PIDController controller = new PIDController(
                AQuickConfig.HEADING_P,
                AQuickConfig.HEADING_I,
                AQuickConfig.HEADING_D
        );

        public IMUAlignModule(IMU imu) {this.imu = imu; target = 0.0;}

        public double align(Double target, double joystick, double dt) {
            this.target = target;

            if (Objects.nonNull(target)) {
                double pivot = joystick;
                assert target != null;

                double current = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                double smallerAngle = Math.min(
                        Math.abs(current - target),
                        360 - Math.abs(current - target)
                );

                double resultant1 = current - smallerAngle;
                if (resultant1 <= -180) resultant1 += 360;
                double resultant2 = current + smallerAngle;
                if (resultant2 > 180) resultant2 -= 360;

                if (resultant1 == target) pivot = Math.toRadians(smallerAngle);
                else if (resultant2 == target) pivot = Math.toRadians(-smallerAngle);

                enabled = true;
                return controller.calculate(0, pivot, dt);
            } else {
                enabled = false;
                controller.reset();
                return joystick;
            }
        }

        public double align(Vector2d pose, double joystick, double dt) {
            Vector2d goal = alliance == Alliance.RED ? GOAL_RED : GOAL_BLUE;
            double offset = 0;
            double result = Math.toDegrees(Math.atan2(
                    goal.getY() - pose.getY(),
                    goal.getX() - pose.getX()
            ));
            double normalised = result + 90 + (result > 90 ? -360 : 0);
            return align(normalised + offset, joystick, dt);
        }

        public double getDeg() {
            return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        }

        public double getError() {
            return target - getDeg();
        }

        public boolean lockedOn(double toleranceDeg) {
            this.toleranceDeg = toleranceDeg;
            return Math.abs(getError()) <= toleranceDeg;
        }

        public boolean lockedOn() {return lockedOn(toleranceDeg);}

        public double getTarget() {return target;}

        public boolean isEnabled() {return enabled;}

        public String getTelemetry() {
            StringBuilder string = new StringBuilder("  >>  ");
            if (isEnabled()) string.append(lockedOn() ? "--<     >--" : "--<  +  >--");
            else string.append("           ");
            string.append("  <<  ");
            return string.toString();
        }
    }

    public static class Drivetrain {
        private final DcMotor frontLeft, frontRight, backLeft, backRight;

        public Drivetrain(DcMotor fL, DcMotor fR, DcMotor bL, DcMotor bR) {
            this.frontLeft = fL;
            this.frontRight = fR;
            this.backLeft = bL;
            this.backRight = bR;
        }

        public void remote(double vertical, double horizontal, double pivot, double heading) {
            double rotX = horizontal * Math.cos(-heading) - vertical * Math.sin(-heading) * 1.1;
            double rotY = horizontal * Math.sin(-heading) + vertical * Math.cos(-heading);
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(pivot), 1);

            double frontLeftPower = (rotY + rotX + pivot) / denominator;
            double backLeftPower = (rotY - rotX + pivot) / denominator;
            double frontRightPower = (rotY - rotX - pivot) / denominator;
            double backRightPower = (rotY + rotX - pivot) / denominator;

            frontLeft.setPower(frontLeftPower);
            frontRight.setPower(frontRightPower);
            backLeft.setPower(backLeftPower);
            backRight.setPower(backRightPower);

            frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public static class PIDController {
        double kP, kI, kD, setpoint, lastError;
        private double integral;
        private double lastTime;
        ElapsedTime t;

        public PIDController(double kP, double kI, double kD) {
            this.kP = kP; this.kI = kI; this.kD = kD;
            setpoint = 0;
            lastError = 0;
            integral = 0;
            t = new ElapsedTime();
        }

        public void reset() {
            lastError = 0;
            integral = 0;
            t.reset();
        }

        public double calculate(double setpoint, double input, double dt) {
            final double error = setpoint - input;
            this.integral += error * dt;
            final double derivative = (error - lastError) / dt;
            final double output = kP * error + kI * integral + kD * derivative;
            lastError = error;

            return output;
        }

        public void setCoefficients(double kP, double kI, double kD) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
        }
    }

    public enum Alliance {RED, BLUE}
    public enum FireMode {SEMI_AUTOMATIC, AUTOMATIC}
}
