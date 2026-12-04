package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class FieldCentricAlanZHOPA extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor leftFront = hardwareMap.dcMotor.get("fl");
        DcMotor leftBack = hardwareMap.dcMotor.get("bl");
        DcMotor rightFront = hardwareMap.dcMotor.get("fr");
        DcMotor rightBack = hardwareMap.dcMotor.get("br");

        DcMotor intake = hardwareMap.dcMotor.get("intake");

        DcMotorEx flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        //DcMotorEx flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        //Servo servo = hardwareMap.get(Servo.class, "servo");
        Servo stopper = hardwareMap.get(Servo.class,"stopper");

        //flywheel2.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel1.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        //servo.setDirection(Servo.Direction.REVERSE);

        flywheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        //flywheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        // Initialize IMU for field-centric drive (update directions to match Hub mounting)
        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
        imu.initialize(imuParameters);

        double kP = 0.0067   ;  //0.013
        double kI = 0; //0.000001
        double kD = 0.0; //0.0001
        double kF = 0.000365; //крч делим наш поуер на таргемтики окей
        // kF 0.000422 = 3500 rpm
        double integral = 0;
        double lastError = 0;

        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        imu.resetYaw();
        timer.reset();

        while (opModeIsActive()) {
            // Optional: press Y to reset field-centric forward heading to 0
            if (gamepad1.y) {
                imu.resetYaw();
            }

            double y = gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
            double rx = -gamepad1.right_stick_x;
            boolean pomosh = gamepad1.b;

            // Rotate joystick vector by current robot heading (yaw)
            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double flPower = (rotY + rotX + rx) / denominator;
            double frPower = (rotY - rotX - rx) / denominator;
            double blPower = (rotY - rotX + rx) / denominator;
            double brPower = (rotY + rotX - rx) / denominator;

            leftFront.setPower(flPower);
            leftBack.setPower(blPower);
            rightFront.setPower(frPower);
            rightBack.setPower(brPower);

            int high = 2950; //dalniy
            double TPR = 28.0;
            double targetRPM = 2950; // default

            if (gamepad1.left_trigger > 0.5) {
                targetRPM = high;
            }

            double targetTicksPerSec = (targetRPM / 60.0) * TPR;
            double currentVelocity = flywheel1.getVelocity();
            double error = targetTicksPerSec - currentVelocity;

            if (gamepad1.left_trigger > 0.5) {
                double dt = Math.max(timer.seconds(), 1e-6);
                timer.reset();

                integral += error * dt;
                double derivative = (error - lastError) / dt;
                lastError = error;

                double output = kP * error + kI * integral + kD * derivative + kF * targetTicksPerSec;
                output = Math.max(-1, Math.min(1, output));

                flywheel1.setPower(output);
                //flywheel2.setPower(output);

                telemetry.addData("Output Power", output);
            } else {
                flywheel1.setPower(0);
                //flywheel2.setPower(0);
                integral = 0;
                lastError = 0;
                timer.reset();

                telemetry.addData("Output Power", 0.0);
            }

            // intake
            boolean in = gamepad1.right_bumper;
            boolean out = gamepad1.a;

            if (out) {
                intake.setPower(-1.0);
            } else if (in) {
                intake.setPower(1.0);
            } else {
                intake.setPower(0.0);
            }

            // servos
            // if (pomosh) {
            // servo.setPosition(0.2);
            // } else {
            //    servo.setPosition(0.9);
            //}


            if (gamepad1.left_bumper) {
                stopper.setPosition(0.15);
            } else {
                stopper.setPosition(0.65);
            }


            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Target (ticks/s)", targetTicksPerSec);
            telemetry.addData("Current out 1 velocity", currentVelocity);
            // telemetry.addData("Current out 2 velocity", flywheel2.getVelocity());
            telemetry.addData("outtake 1 pow", flywheel1.getPower());
            //telemetry.addData("outtake 2 pow", flywheel2.getPower());
            telemetry.addData("RPM", (currentVelocity / 28.0) * 60.0);
            telemetry.update();
        }
    }
}