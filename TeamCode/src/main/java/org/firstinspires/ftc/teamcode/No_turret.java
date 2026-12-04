package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "TOLSTYAK TELEOP (NO TURRET)", group = "Drive")
public class No_turret extends LinearOpMode {

    public static double nominalVoltage = 13.0; // напряжение, при котором настраивал kF

    private VoltageSensor battery;
    private double voltage = 12.0;
    private long lastVoltageRead = 0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake1, intake2;

    // ===== LAUNCHER =====
    private DcMotorEx launcher, launcher2;
    private Servo stopper, ramp;

    // ===== ODOMETRY =====
    private GoBildaPinpointDriver pinpoint;

    // ===== LAUNCHER PIDF =====
    public static double kF = 0.000;
    public static double kP = 0.004;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double filterAlpha = 0.0; // сглаживание скорости
    public static double iMax = 0.15;        // лимит интеграла (в мощности)
    public static double iZone = 75.0;       // интеграл копится только при малой ошибке

    private double integral = 0, lastError = 0;
    private double filteredVel = 0, lastTarget = 0;
    private long lastTime = 0;
    private double targetVelocity = 0;

    // ===== CHASSIS AUTO-AIM =====
    public static double aimKp = 0.8;
    public static double maxAutoTurn = 0.5;
    public static double aimDeadbandRad = Math.toRadians(1.5);
    // Установите 0, если перед робота смотрит прямо на цель (0 rad), или Math.PI, если стреляет назад
    public static double shooterHeadingOffsetRad = 0.0;

    public static double OPEN = 0.0;
    public static double CLOSE = 0.15;
    public static double RAMP = 0.4;
    public static double RAMP_RETRACT = 1.0;

    // ===== FIELD =====
    public static double StartX = 6.5;
    public static double StartY = 7.0;

    public static double perpX = -5.038070866;
    public static double parY = 2.96708661;

    public static double shooterOffsetX = 0.23531496; // дюймы вперед от центра трекинга
    public static double shooterOffsetY = 0.0;          // дюймы влево/вправо от центра трекинга

    public double lgoalX;
    public static double lgoalY = 84.0;

    public double rgoalX;
    public static double rgoalY = 60.0;
    public static double pgoalX = 64.0;
    public static double cgoalX = 62.0;
    public static double mgoalX = 60.0;
    public static double fgoalX = 57.0;

    public static double p = 64.0;
    public static double c = 62.0;
    public static double m = 60.0;
    public static double f = 57.0;

    public double goalX;
    public double goalY;

    public static double d1 = 30.0;
    public static double d2 = 35.0;
    public static double d3 = 40.0;
    public static double d4 = 45.0;
    public static double d5 = 50.0;
    public static double d6 = 55.0;
    public static double d7 = 60.0;
    public static double d8 = 65.0;
    public static double d9 = 70.0;

    public static double v1 = 2100.0;
    public static double v2 = 2100.0;
    public static double v3 = 2100.0;
    public static double v4 = 2110.0;
    public static double v5 = 2125.0;
    public static double v6 = 2150.0;
    public static double v7 = 2200.0;
    public static double v8 = 2215.0;
    public static double v9 = 2235.0;

    public static double farSpeedBoost = 45.0; // доп. скорость при левом бампере

    public static int LEFT_TAG = 35;
    public static int RIGHT_TAG = 32;
    public int AIM;

    private double normalize(double a) {
        while (a > Math.PI) {
            a -= 2.0 * Math.PI;
        }
        while (a < -Math.PI) {
            a += 2.0 * Math.PI;
        }
        return a;
    }

    public double getVelocityFromTable(double distance) {
        double[] distances = {d1, d2, d3, d4, d5, d6, d7, d8, d9};
        double[] velocities = {v1, v2, v3, v4, v5, v6, v7, v8, v9};

        if (distance <= distances[0]) {
            return velocities[0];
        }
        if (distance >= distances[distances.length - 1]) {
            return velocities[velocities.length - 1];
        }

        for (int i = 0; i < distances.length - 1; i++) {
            if (distance >= distances[i] && distance <= distances[i + 1]) {
                double dStart = distances[i];
                double dEnd = distances[i + 1];
                double vStart = velocities[i];
                double vEnd = velocities[i + 1];
                double t = (distance - dStart) / (dEnd - dStart);
                return vStart + t * (vEnd - vStart);
            }
        }

        return velocities[0];
    }

    public double getHeadingErrorToGoal(double robotX, double robotY, double robotHeading) {
        double cos = Math.cos(robotHeading);
        double sin = Math.sin(robotHeading);

        double shooterX = robotX + shooterOffsetX * cos - shooterOffsetY * sin;
        double shooterY = robotY + shooterOffsetX * sin + shooterOffsetY * cos;

        double dx = goalX - shooterX;
        double dy = goalY - shooterY;

        double targetAngle = Math.atan2(dy, dx);
        double alignedHeading = normalize(robotHeading + shooterHeadingOffsetRad);
        return normalize(targetAngle - alignedHeading);
    }

    public void moveRobot(double heading, boolean autoAimActive, double headingError) {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate;

        if (autoAimActive) {
            if (Math.abs(headingError) < aimDeadbandRad) {
                rotate = 0.0;
            } else {
                rotate = Range.clip(headingError * aimKp, -maxAutoTurn, maxAutoTurn);
            }
        } else {
            rotate = gamepad1.right_stick_x * 0.7;
        }

        double cos = Math.cos(heading);
        double sin = Math.sin(heading);

        double globalForward = forward * cos - strafe * sin;
        double globalStrafe = forward * sin + strafe * cos;

        double[] newWheelSpeeds = new double[4];
        newWheelSpeeds[0] = globalForward + globalStrafe + rotate;
        newWheelSpeeds[1] = globalForward - globalStrafe - rotate;
        newWheelSpeeds[2] = globalForward - globalStrafe + rotate;
        newWheelSpeeds[3] = globalForward + globalStrafe - rotate;

        double maxMag = 1.0;
        for (double speed : newWheelSpeeds) {
            maxMag = Math.max(maxMag, Math.abs(speed));
        }

        frontLeft.setPower(newWheelSpeeds[0] / maxMag);
        frontRight.setPower(newWheelSpeeds[1] / maxMag);
        backLeft.setPower(newWheelSpeeds[2] / maxMag);
        backRight.setPower(newWheelSpeeds[3] / maxMag);
    }

    @Override
    public void runOpMode() {
        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();

        ramp = hardwareMap.get(Servo.class, "ramp");
        stopper = hardwareMap.get(Servo.class, "stopper");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        frontLeft = hardwareMap.get(DcMotor.class, "leftFront");
        frontRight = hardwareMap.get(DcMotor.class, "rightFront");
        backLeft = hardwareMap.get(DcMotor.class, "leftBack");
        backRight = hardwareMap.get(DcMotor.class, "rightBack");

        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher2 = hardwareMap.get(DcMotorEx.class, "launcher2");

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher2.setDirection(DcMotorSimple.Direction.REVERSE);

        pinpoint.setOffsets(parY, perpX, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        Pose2D startPose = new Pose2D(DistanceUnit.INCH, StartX, StartY, AngleUnit.DEGREES, 0.0);
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Init: resetting pinpoint...");
        telemetry.addLine("pls dont move/start the robot");
        telemetry.addLine("for 3-5 seconds");
        telemetry.update();

        waitForStart();

        pinpoint.setPosition(startPose);

        while (opModeIsActive()) {
            pinpoint.update();

            Pose2D pos = pinpoint.getPosition();
            double rHead = normalize(pos.getHeading(AngleUnit.RADIANS));
            double robotX = pos.getX(DistanceUnit.INCH);
            double robotY = pos.getY(DistanceUnit.INCH);

            if (robotY >= 72.0) {
                AIM = LEFT_TAG;
                if (robotX > 48.0 && robotX < 72.0) {
                    lgoalX = mgoalX;
                } else if (robotX < 48.0 && robotX > 24.0) {
                    lgoalX = cgoalX;
                } else if (robotX >= 72.0) {
                    lgoalX = fgoalX;
                } else {
                    lgoalX = pgoalX;
                }
                goalX = lgoalX;
                goalY = lgoalY;
            } else {
                AIM = RIGHT_TAG;
                if (robotX > 48.0 && robotX < 72.0) {
                    rgoalX = m;
                } else if (robotX < 48.0 && robotX > 24.0) {
                    rgoalX = c;
                } else if (robotX >= 72.0) {
                    rgoalX = f;
                } else {
                    rgoalX = p;
                }
                goalX = rgoalX;
                goalY = rgoalY;
            }

            double cos = Math.cos(rHead);
            double sin = Math.sin(rHead);
            double shooterX = robotX + shooterOffsetX * cos - shooterOffsetY * sin;
            double shooterY = robotY + shooterOffsetX * sin + shooterOffsetY * cos;

            double dx = goalX - shooterX;
            double dy = goalY - shooterY;
            double distance = Math.hypot(dx, dy);
            double headingError = getHeadingErrorToGoal(robotX, robotY, rHead);

            boolean autoAimActive = gamepad1.right_bumper || gamepad1.left_bumper;
            moveRobot(rHead, autoAimActive, headingError);

            if (gamepad1.y) {
                ramp.setPosition(RAMP);
            } else if (gamepad1.a) {
                ramp.setPosition(RAMP_RETRACT);
            }

            if (gamepad1.dpad_right) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 6.5, 7.0, AngleUnit.DEGREES, 0.0));
            }
            if (gamepad1.dpad_left) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 6.5, 134.6, AngleUnit.DEGREES, 0.0));
            }
            if (gamepad1.dpad_down) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 6.5, 58.9, AngleUnit.DEGREES, 0.0));
            }

            double tableVel = getVelocityFromTable(distance);
            if (gamepad1.right_bumper) {
                targetVelocity = tableVel;
            } else if (gamepad1.left_bumper) {
                targetVelocity = tableVel + farSpeedBoost;
            } else {
                targetVelocity = 0.0;
            }

            // ===== LAUNCHER PIDF =====
            double rawVelocity = launcher.getVelocity();
            filteredVel = filterAlpha * filteredVel + (1.0 - filterAlpha) * rawVelocity;
            double currentVelocity = filteredVel;

            if (Math.abs(targetVelocity - lastTarget) > 50.0) {
                integral = 0.0;
            }
            lastTarget = targetVelocity;

            double error = targetVelocity - filteredVel;

            long now = System.nanoTime();
            double dt = (lastTime == 0) ? 0.0 : (now - lastTime) / 1e9;
            lastTime = now;

            if (dt > 0.0 && targetVelocity > 0.0) {
                if (Math.abs(error) < iZone) {
                    integral += error * dt * kI;
                    integral = Range.clip(integral, -iMax, iMax);
                } else {
                    integral = 0.0;
                }
            } else if (targetVelocity <= 0.0) {
                integral = 0.0;
            }

            double derivative = (dt > 0.0) ? (error - lastError) / dt : 0.0;
            lastError = error;

            long nowMs = System.currentTimeMillis();
            if (nowMs - lastVoltageRead > 100) {
                voltage = 0.8 * voltage + 0.2 * battery.getVoltage();
                lastVoltageRead = nowMs;
            }

            double voltageScale = nominalVoltage / Math.max(voltage, 8.0);
            double output;
            if (targetVelocity <= 0.0 && Math.abs(currentVelocity) < 25.0) {
                output = 0.0;
            } else {
                output = kF * targetVelocity * voltageScale
                        + kP * error
                        + integral
                        + kD * derivative;
            }
            output = Range.clip(output, -1.0, 1.0);

            launcher.setPower(output);
            launcher2.setPower(output);

            // ===== INTAKE =====
            if (Math.abs(gamepad2.left_trigger - gamepad2.right_trigger) > 0.1) {
                double p = gamepad2.left_trigger - gamepad2.right_trigger;
                intake1.setPower(p);
                intake2.setPower(-p);
                stopper.setPosition(OPEN);
            } else {
                double p = gamepad1.left_trigger - gamepad1.right_trigger;
                intake1.setPower(p);
                intake2.setPower(-p);
                stopper.setPosition(CLOSE);
            }

            telemetry.addData("X", robotX);
            telemetry.addData("Y", robotY);
            telemetry.addData("H", Math.toDegrees(rHead));
            telemetry.addData("AimErrDeg", Math.toDegrees(headingError));
            telemetry.addData("AutoAim", autoAimActive);
            telemetry.addData("Distance", distance);
            telemetry.addData("Output", output);
            telemetry.addData("error", error);
            telemetry.addData("curVel", currentVelocity);
            telemetry.addData("tarVel", targetVelocity);
            telemetry.addData("integral", integral);
            telemetry.addData("voltage", voltage);
            telemetry.update();
        }
    }
}