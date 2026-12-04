package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auto", group = "Autonomous")
public class Auto extends LinearOpMode {

    private static final long START_INITIAL_WAIT_MS = 1400L;
    private static final long START_REMAINING_WAIT_MS = 1400L;
    private static final long STOP_HOLD_MS = 2300L;
    private static final double INTAKE_POWER = 0.8; // Adjust power and direction as needed

    private static final double FLYWHEEL_TPR = 28.0;
    private static final double DEFAULT_FLYWHEEL_RPM = 3070.0;
    private static final double KP = 0.0067;
    private static final double KI = 0.0;
    private static final double KD = 0.0;
    private static final double KF = 0.000365;

    private Follower follower;
    private DcMotor intakeMotor;
    private DcMotorEx flywheel1;

    private boolean flywheelEnabled = false;
    private double targetRPM = DEFAULT_FLYWHEEL_RPM;
    private double integral = 0.0;
    private double lastError = 0.0;
    private ElapsedTime flywheelTimer;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose cominToPickUp = poseFactory.of(18.7398, 19.6765, 260);
    private final Pose pickUpPose1Start = poseFactory.of(18.7398, 19.6765, 260);
    private final Pose pickUpPose1 = poseFactory.of(11.7, 9.2, 262);
    private final Pose shootPose2Start = poseFactory.of(10.5604, 9.4369, 262);
    private final Pose shootPose2 = poseFactory.of(60.81, 128.88, 90);
    private final Pose shootPose2Control1 = poseFactory.of(16.7055, 84.3097, 0);

    private final Pose point4Start = poseFactory.of(60.81, 128.88, 90);
    private final Pose point4 = poseFactory.of(52.45, 119.903, 90);
    private final Pose point5Start = poseFactory.of(52.45, 119.903, 90);
    private final Pose point5 = poseFactory.of(52.45, 131.8722, 90);
    private final Pose point6 = poseFactory.of(60.6955, 124.9181, 90); // Confirm exact shooting heading (deg)
    private final Pose point6Control1 = poseFactory.of(55.0, 127.0, 90); // Smooth control point toward point6

    private Command startIntake() {
        return instant(() -> intakeMotor.setPower(INTAKE_POWER));
    }

    private Command stopIntake() {
        return instant(() -> intakeMotor.setPower(0.0));
    }

    private Command startFlywheel(double rpm) {
        return instant(() -> {
            targetRPM = rpm;
            integral = 0.0;
            lastError = 0.0;
            if (flywheelTimer != null) {
                flywheelTimer.reset();
            }
            flywheelEnabled = true;
        });
    }

    private Command stopFlywheel() {
        return instant(() -> {
            flywheelEnabled = false;
            integral = 0.0;
            lastError = 0.0;
            if (flywheel1 != null) {
                flywheel1.setPower(0.0);
            }
        });
    }

    private void updateFlywheel() {
        double targetTicksPerSec = (targetRPM / 60.0) * FLYWHEEL_TPR;
        double currentVelocity = flywheel1.getVelocity();

        if (!flywheelEnabled) {
            flywheel1.setPower(0.0);
            integral = 0.0;
            lastError = 0.0;
            if (flywheelTimer != null) {
                flywheelTimer.reset();
            }
            telemetry.addData("Flywheel Target (ticks/s)", targetTicksPerSec);
            telemetry.addData("Flywheel Velocity", currentVelocity);
            telemetry.addData("Flywheel RPM", (currentVelocity / FLYWHEEL_TPR) * 60.0);
            telemetry.addData("Flywheel Power", 0.0);
            return;
        }

        double error = targetTicksPerSec - currentVelocity;
        double dt = Math.max(flywheelTimer.seconds(), 1e-6);
        flywheelTimer.reset();

        integral += error * dt;
        double derivative = (error - lastError) / dt;
        lastError = error;

        double output = KP * error + KI * integral + KD * derivative + KF * targetTicksPerSec;
        output = Math.max(-1.0, Math.min(1.0, output));
        flywheel1.setPower(output);

        telemetry.addData("Flywheel Target (ticks/s)", targetTicksPerSec);
        telemetry.addData("Flywheel Velocity", currentVelocity);
        telemetry.addData("Flywheel RPM", (currentVelocity / FLYWHEEL_TPR) * 60.0);
        telemetry.addData("Flywheel Power", output);
    }


    public Command autoRoutine() {
        return sequential(
                // 1. Shoot from start pose
                startFlywheel(DEFAULT_FLYWHEEL_RPM),
                waitMs(START_INITIAL_WAIT_MS),
                waitUntil(() -> flywheelAtSpeed(DEFAULT_FLYWHEEL_RPM)),
                startIntake(),
                waitMs(START_REMAINING_WAIT_MS),
                stopIntake(),

                // 2. Drive to pickup (flywheel stays spinning)
                follow(follower, cominToPickUp()),
                follow(follower, pickUpPose1()),
                startIntake(),
                waitMs(STOP_HOLD_MS),
                stopIntake(),

                // 3. Drive to shootPose2 and shoot
                follow(follower, shootPose2()),
                waitUntil(() -> flywheelAtSpeed(DEFAULT_FLYWHEEL_RPM)),
                startIntake(),
                waitMs(STOP_HOLD_MS),
                stopIntake(),

                // 4. Intermediate paths (flywheel stays spinning)
                follow(follower, path4()),
                waitMs(STOP_HOLD_MS),
                follow(follower, path5()),
                startIntake(),
                waitMs(STOP_HOLD_MS),
                stopIntake(),

                // 5. Drive to path6 and shoot
                follow(follower, path6()),
                waitUntil(() -> flywheelAtSpeed(DEFAULT_FLYWHEEL_RPM)),
                startIntake(),
                waitMs(STOP_HOLD_MS),

                // Clean up at end of routine
                stopIntake(),
                stopFlywheel()
        );
    }
    @Override
    public void runOpMode() {
        Scheduler.reset();

        intakeMotor = hardwareMap.get(DcMotor.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setPower(0.0);

        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flywheel1.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheel1.setPower(0.0);

        flywheelTimer = new ElapsedTime();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        flywheelTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            updateFlywheel();

            Pose currentPose = follower.pose();
            if (currentPose != null) {
                telemetry.addData("x", "%.2f", currentPose.x());
                telemetry.addData("y", "%.2f", currentPose.y());
                telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(currentPose.heading()));
            }

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", "%.2f", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
    private boolean flywheelAtSpeed(double rpm) {
        double currentRpm = (flywheel1.getVelocity() / FLYWHEEL_TPR) * 60.0;
        return Math.abs(rpm - currentRpm) < 120.0;
    }
    public Path cominToPickUp() {
        return Paths.line(start, cominToPickUp).linear(start, cominToPickUp);
    }

    public Path pickUpPose1() {
        return Paths.line(pickUpPose1Start, pickUpPose1).linear(pickUpPose1Start, pickUpPose1);
    }

    public Path shootPose2() {
        return Paths.curve(shootPose2Start, shootPose2Control1, shootPose2).linear(shootPose2Start, shootPose2);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).linear(point5, point6);
    }
}