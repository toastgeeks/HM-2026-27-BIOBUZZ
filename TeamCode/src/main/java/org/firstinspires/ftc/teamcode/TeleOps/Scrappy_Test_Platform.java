package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subSystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.subSystems.IntakeCode;
import org.firstinspires.ftc.teamcode.subSystems.OLD_SHOOTER_TRANSFER;
import org.firstinspires.ftc.teamcode.subSystems.OpModeStorage;
import org.firstinspires.ftc.teamcode.subSystems.Misc.Alliance;

@TeleOp(name = "fancy like")
public class Scrappy_Test_Platform extends OpMode {

    private static final double AIM_KP = 1.5;
    private static final double MAX_TURN_POWER = 0.7;
    private static final double RED_HIVE_X = 58.0;
    private static final double RED_LEFT_HIVE_Y = 55.0;
    private static final double RED_RIGHT_HIVE_Y = 84.0;
    private static final double BLUE_HIVE_X = 84.0;
    private static final double BLUE_LEFT_HIVE_Y = 55.0;
    private static final double BLUE_RIGHT_HIVE_Y = 84.0;
    private static final double SHOT_FLIGHT_TIME = 0.7;
    private static final double INTAKE_DEADBAND = 0.0;
    private static final double SHOOTER_TRIGGER_DEADBAND = 0.1;
    private static final double MANUAL_TRANSFER_POWER = 0.5;
    private static final double FIRE_TRANSFER_TIME_MS = 1000;
    private static final double VELOCITY_STEP = 10;
    PolygonZone redParkingZoneSideShootZone = new PolygonZone(new Point(70, 124.6), 142, 32);
    PolygonZone blueParkingZoneSideShootZone = new PolygonZone(new Point(70, 16), 142, 32);
    private final PolygonZone blueSideLaunchZone = new PolygonZone(new Point(48, 0), new Point(72, 24), new Point(96, 0));
    private final PolygonZone robotZone = new PolygonZone(18, 18);
    private static final Pose LOCALIZATION_RESET_POSE =
            new Pose(10.5, 10.5, Math.toRadians(90));

    // Distance from shooter exit to hive cell (inches)
    private static final double[] SHOT_DISTANCES = {
            47.0, 58.9, 71.9, 84.8
    };

    // Corresponding flywheel velocities (ticks/sec)
    private static final double[] SHOT_VELOCITIES = {
            1620, 1770, 1830, 2070
    };

    // Distance from robot center to shooter exit (inches).
    // Measure this on your robot.
    private static final double SHOOTER_FORWARD_OFFSET = 0.0;

    private double manualVelocityOffset = 0;
    private long lastAutoAimTime = 0;
    private static final long AUTO_AIM_VELOCITY_HOLD_MS = 5000;

    private Follower follower;
    private IntakeCode intake;
    private FlowerIntake arm;
    private OLD_SHOOTER_TRANSFER shooter;
    private boolean armRaised = true;

    private double getVelocityForDistance(double distance) {

        // Handle distances below calibration range
        if (distance <= SHOT_DISTANCES[0]) {
            return SHOT_VELOCITIES[0];
        }

        // Handle distances above calibration range
        int last = SHOT_DISTANCES.length - 1;

        if (distance >= SHOT_DISTANCES[last]) {
            return SHOT_VELOCITIES[last];
        }

        // Find the two calibration points surrounding our distance
        for (int i = 0; i < last; i++) {

            double d1 = SHOT_DISTANCES[i];
            double d2 = SHOT_DISTANCES[i + 1];

            if (distance >= d1 && distance <= d2) {

                double v1 = SHOT_VELOCITIES[i];
                double v2 = SHOT_VELOCITIES[i + 1];

                double t = (distance - d1) / (d2 - d1);

                return v1 + t * (v2 - v1);
            }
        }

        return 1620;
    }

    private double getTargetHiveY(Pose pose) {
        double lowerHiveY;
        double upperHiveY;

        if (OpModeStorage.autonomousAlliance == Alliance.RED) {
            lowerHiveY = RED_LEFT_HIVE_Y;
            upperHiveY = RED_RIGHT_HIVE_Y;
        } else {
            lowerHiveY = BLUE_LEFT_HIVE_Y;
            upperHiveY = BLUE_RIGHT_HIVE_Y;
        }

        return Math.abs(pose.y() - lowerHiveY)
                < Math.abs(pose.y() - upperHiveY) ? lowerHiveY : upperHiveY;
    }

    private double getTargetHiveX() {
        return OpModeStorage.autonomousAlliance == Alliance.RED
                ? RED_HIVE_X
                : BLUE_HIVE_X;
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        intake = new IntakeCode(hardwareMap);
        arm = new FlowerIntake(hardwareMap);
        shooter = new OLD_SHOOTER_TRANSFER(hardwareMap);

        shooter.stop().schedule();
        Scheduler.execute();
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        arm.raiseArm().schedule();
        shooter.newServoPose(OLD_SHOOTER_TRANSFER.GATE_CLOSED_POSITION);
        Scheduler.execute();
    }

    @Override
    public void loop() {
        updateDrive();
        updateIntake();
        updateArm();
        updateShooter();
        Scheduler.execute();
    }

    private void updateDrive() {
        if (gamepad1.startWasPressed()) {
            follower.setPose(LOCALIZATION_RESET_POSE);
        }
        follower.update();

        Pose pose = follower.pose();

        // Check if auto aim is being used
        if (gamepad1.right_bumper) {
            lastAutoAimTime = System.currentTimeMillis();
        }

        double turnPower;

        if (gamepad1.right_bumper) {
            turnPower = calculateAimPower(pose);
        } else {
            turnPower = -gamepad1.right_stick_x;
        }

        if (!gamepad1.right_bumper) {
            telemetry.addLine("AUTO AIM: OFF");
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turnPower,
                pose.heading()
        );
        follower.manual(powers);

        pose = follower.pose();
        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(pose.heading()));
    }

    private double calculateAimPower(Pose pose) {
        double targetY = getTargetHiveY(pose);
        double targetX = getTargetHiveX();

        double vx = follower.velocity().vx;
        double vy = follower.velocity().vy;
        double leadX = targetX - pose.x() - vx * SHOT_FLIGHT_TIME;
        double leadY = targetY - pose.y() - vy * SHOT_FLIGHT_TIME;
        double targetHeading = Math.atan2(leadY, leadX) + Math.PI;
        double headingError = angleWrap(targetHeading - pose.heading());

        telemetry.addLine("AUTO AIM: ON");
        telemetry.addData("Alliance", OpModeStorage.autonomousAlliance);
        telemetry.addData("Target Hive", "(%.1f, %.1f)", targetX, targetY);
        telemetry.addData("Heading Error", "%.1f degrees", Math.toDegrees(headingError));

        return clip(headingError * AIM_KP, -MAX_TURN_POWER, MAX_TURN_POWER);
    }

    private double getShootingDistance(Pose pose) {

        double shooterX = pose.x()
                + SHOOTER_FORWARD_OFFSET * Math.cos(pose.heading());

        double shooterY = pose.y()
                + SHOOTER_FORWARD_OFFSET * Math.sin(pose.heading());

        double targetY = getTargetHiveY(pose);
        double targetX = getTargetHiveX();

        return Math.hypot(
                targetX - shooterX,
                targetY - shooterY
        );
    }



    private void updateIntake() {
        double intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        intake.run(intakePower).schedule();
        telemetry.addLine(intakePower > INTAKE_DEADBAND ? "Intake Active" : "Intake Not Active");
    }

    private void updateArm() {
        if (gamepad1.triangle) {
            setArmRaised(true);
            telemetry.addLine("Raising Arm");
        }

        if (gamepad1.crossWasPressed()) {
            setArmRaised(false);
            telemetry.addLine("Lowering Arm");
        }

        if (gamepad1.leftBumperWasPressed()) {
            setArmRaised(!armRaised);
            telemetry.addLine(armRaised ? "Raising Arm (toggle)" : "Lowering Arm (toggle)");
        }
    }

    private void setArmRaised(boolean raised) {
        armRaised = raised;
        if (raised) {
            arm.raiseArm().schedule();
        } else {
            arm.lowerArm().schedule();
        }
    }



    private void updateShooter() {
        boolean firing = shooter.isFiring();
        boolean revving = gamepad2.right_trigger > SHOOTER_TRIGGER_DEADBAND;
        // Read every loop so taps made during a shot are consumed and discarded
        boolean firePressed = gamepad2.crossWasPressed();

        Pose pose = follower.pose();

        double distance = getShootingDistance(pose);

        double automaticVelocity = getVelocityForDistance(distance);

        // Check whether auto aim is currently active or was active within the last 5 seconds
        long currentTime = System.currentTimeMillis();

        boolean autoAimRecentlyUsed =
                currentTime - lastAutoAimTime <= AUTO_AIM_VELOCITY_HOLD_MS;

        // Choose the flywheel velocity
        double baseVelocity;

        if (autoAimRecentlyUsed) {
            baseVelocity = automaticVelocity;
        } else {
            baseVelocity = 1620;
        }

        // Apply manual velocity adjustment
        double finalVelocity = baseVelocity + manualVelocityOffset;

        // Set shooter velocity
        shooter.setTargetVelocity(finalVelocity);

        telemetry.addData("Shooting Distance", "%.1f inches", distance);
        telemetry.addData("Automatic Velocity", "%.0f", automaticVelocity);
        telemetry.addData("Manual Offset", "%.0f", manualVelocityOffset);

        if (!firing) {
            (gamepad2.square ? shooter.openGate() : shooter.closeGate()).schedule();

            if (revving != shooter.isShooterOn()) {
                (revving ? shooter.rev() : shooter.stop()).schedule();
            }

            if (gamepad2.left_trigger > SHOOTER_TRIGGER_DEADBAND) {
                shooter.transfer(MANUAL_TRANSFER_POWER).schedule();
                telemetry.addLine("Transfer Active");
            } else {
                shooter.transferStop().schedule();
                telemetry.addLine("Transfer Inactive");
            }

            if (firePressed) {
                shooter.fire(FIRE_TRANSFER_TIME_MS).schedule();
            }
        }

        if (gamepad2.dpadUpWasPressed()) {
            manualVelocityOffset += VELOCITY_STEP;
        }

        if (gamepad2.dpadDownWasPressed()) {
            manualVelocityOffset -= VELOCITY_STEP;
        }

        boolean ready = shooter.isShooterReady();
        if (ready) {
            gamepad2.rumble(1.0, 1.0, 100);
        } else {
            gamepad2.stopRumble();
        }

        telemetry.addLine(revving ? "Flywheel Active" : "Flywheel Inactive");
        String shooterStatus = ready
                ? "READY!"
                : shooter.isShooterOn() ? "SPINNING UP" : "OFF";
        telemetry.addData("Shooter Ready", shooterStatus);
        telemetry.addData("Target Velocity", shooter.getTargetVelocity());
        telemetry.addData("Servo Position", shooter.getServoPose());
        telemetry.addData("Shooter1 Speed", shooter.getShooterVelocity());
        telemetry.addData("Shooter2 Speed", shooter.getShooter2Velocity());
    }

    private double angleWrap(double angle) {
        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        return angle;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
