package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class Alan extends LinearOpMode {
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
        //Servo stopper = hardwareMap.get(Servo.class,"stopper");

        //flywheel2.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel1.setDirection(DcMotorEx.Direction.FORWARD);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        //servo.setDirection(Servo.Direction.REVERSE);

        flywheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        //flywheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel1.setDirection(DcMotorSimple.Direction.FORWARD);


        waitForStart();

        double kP = 0.0028;  //0.013
        double kI = 0; //0.000001
        double kD = 0.0; //0.0001
        double kF = 0.0004205; //крч делим наш поуер на таргемтики окей
        // kF 0.000422 = 3500 rpm
        double integral = 0;
        double lastError = 0;

        ElapsedTime timer = new ElapsedTime();
        waitForStart();
        timer.reset();

        while (opModeIsActive()) {

            double y = gamepad1.left_stick_y; // Remember, Y stick value is reversed
            double x = -gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
            double rx = -gamepad1.right_stick_x;
            boolean pomosh = gamepad1.b;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double flPower = (y + x + rx) / denominator;
            double frPower = (y - x - rx) / denominator;
            double blPower = (y - x + rx) / denominator;
            double brPower = (y + x - rx) / denominator;

            leftFront.setPower(flPower);
            leftBack.setPower(blPower);
            rightFront.setPower(frPower);
            rightBack.setPower(brPower);


            int high = 2850; //dalniy


            double TPR = 28.0;
            double targetRPM = 2850; // default


            if (gamepad1.left_trigger > 0.5) {
                targetRPM = high;
            }



            // PID (unchanged structure)
            double targetTicksPerSec = (targetRPM / 60.0) * TPR;

            double currentVelocity = flywheel1.getVelocity();
            double error = targetTicksPerSec - currentVelocity;

            double dt = timer.seconds();
            timer.reset();

            integral += error * dt;
            double derivative = (error - lastError) / Math.max(dt, 1e-6);
            lastError = error;

            double output = kP * error + kI * integral + kD * derivative + kF * targetTicksPerSec;
            output = Math.max(-1, Math.min(1, output));
// Enable condition: run motors when either trigger is held (they now both select target and enable)
            if (gamepad1.left_trigger > 0.5) {
                flywheel1.setPower(output);
                //stopper.setPosition(0.35);
                //flywheel2.setPower(output);
            } else {
                flywheel1.setPower(0);
                //stopper.setPosition(0.35);
                //flywheel2.setPower(0);
                integral = 0;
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

         /*   if (gamepad1.left_bumper) {
                stopper.setPosition(0.35);
            } else {
                stopper.setPosition(0.5);
            }
*/
            telemetry.addData("Target (ticks/s)", targetTicksPerSec);
            telemetry.addData("Current out 1 velocity", flywheel1.getVelocity());
            // telemetry.addData("Current out 2 velocity", flywheel2.getVelocity());
            telemetry.addData("outtake 1 pow", flywheel1.getPower());
            //telemetry.addData("outtake 2 pow", flywheel2.getPower());
            telemetry.addData("Output Power", output);
            telemetry.addData("RPM", (currentVelocity / 28.0) * 60.0);
            telemetry.update();

        }
    }
}