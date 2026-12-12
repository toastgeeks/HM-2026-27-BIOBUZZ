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
    // Start revving when this close to the shooting zone
    private static final double AUTO_REV_DISTANCE = 24.0;

    // Maximum heading error allowed before firing
    private static final double AUTO_AIM_TOLERANCE_DEGREES = 2.0;

    // Automatic shooting state
    private boolean inShootingZone = false;
    private boolean shouldAutoRev = false;
    private boolean autoAimAligned = false;
    private boolean autoShotTriggered = false;

    private double distanceToShootZone = 0;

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

    private PolygonZone getAllianceShootingZone() {

        if (OpModeStorage.autonomousAlliance == Alliance.RED) {
            return redParkingZoneSideShootZone;
        } else {
            return blueParkingZoneSideShootZone;
        }
    }

    private void updateZoneState(Pose pose) {

        PolygonZone shootingZone = getAllianceShootingZone();

        // Update robot zone to match localization
        robotZone.setPosition(pose.x(), pose.y());
        robotZone.setRotation(pose.heading());

        // Check if robot is inside the shooting zone
        inShootingZone = robotZone.isInside(shootingZone);

        // Distance between robot and shooting zone
        distanceToShootZone = robotZone.distanceTo(shootingZone);

        // Start revving within the approach distance
        shouldAutoRev = inShootingZone ||
                distanceToShootZone <= AUTO_REV_DISTANCE;

        // Reset automatic shot permission after leaving
        if (!inShootingZone) {
            autoShotTriggered = false;
        }

        telemetry.addData("In Shooting Zone", inShootingZone);
        telemetry.addData("Distance To Zone", "%.1f", distanceToShootZone);
        telemetry.addData("Auto Rev", shouldAutoRev);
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

    private double getAimHeadingError(Pose pose) {

        double targetY = getTargetHiveY(pose);
        double targetX = getTargetHiveX();

        double vx = follower.velocity().vx;
        double vy = follower.velocity().vy;

        double leadX = targetX - pose.x() - vx * SHOT_FLIGHT_TIME;
        double leadY = targetY - pose.y() - vy * SHOT_FLIGHT_TIME;

        double targetHeading = Math.atan2(leadY, leadX) + Math.PI;

        return angleWrap(targetHeading - pose.heading());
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

        // Update zone detection
        updateZoneState(pose);

        // Automatic aim inside shooting zone,
        // or manual auto aim with right bumper
        boolean autoAimActive = inShootingZone || gamepad1.right_bumper;

        if (gamepad1.right_bumper) {
            lastAutoAimTime = System.currentTimeMillis();
        }

        double turnPower;

        if (autoAimActive) {
            turnPower = calculateAimPower(pose);
        } else {
            turnPower = -gamepad1.right_stick_x;
        }

        // Check whether robot is accurately aimed
        double headingError = getAimHeadingError(pose);

        autoAimAligned =
                Math.abs(Math.toDegrees(headingError))
                        <= AUTO_AIM_TOLERANCE_DEGREES;

        telemetry.addData("Auto Aim Active", autoAimActive);
        telemetry.addData("Aim Error", "%.2f degrees",
                Math.toDegrees(headingError));
        telemetry.addData("Aim Aligned", autoAimAligned);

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

        double headingError = getAimHeadingError(pose);

        telemetry.addLine("AUTO AIM: ON");
        telemetry.addData("Alliance", OpModeStorage.autonomousAlliance);

        return clip(
                headingError * AIM_KP,
                -MAX_TURN_POWER,
                MAX_TURN_POWER
        );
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

        // Driver holds right trigger to enable automatic shooting
        boolean autoShootEnabled =
                gamepad1.right_trigger > SHOOTER_TRIGGER_DEADBAND;

        // Manual controls
        boolean manualRev =
                gamepad2.right_trigger > SHOOTER_TRIGGER_DEADBAND;

        boolean firePressed = gamepad2.crossWasPressed();
        // Driver can re-enable automatic firing
        // while remaining inside the shooting zone
        if (gamepad1.circleWasPressed() && inShootingZone) {
            autoShotTriggered = false;
        }

        Pose pose = follower.pose();

        // Calculate distance and automatic flywheel velocity
        double distance = getShootingDistance(pose);
        double automaticVelocity = getVelocityForDistance(distance);

        // Automatically use distance-based velocity when approaching
        double baseVelocity = shouldAutoRev
                ? automaticVelocity
                : 1620;

        double finalVelocity = baseVelocity + manualVelocityOffset;

        shooter.setTargetVelocity(finalVelocity);

        // Rev if approaching the zone or manually requested
        boolean revving = shouldAutoRev || manualRev;

        if (!firing) {

            if (revving != shooter.isShooterOn()) {
                (revving ? shooter.rev() : shooter.stopRev()).schedule();
            }

            // Manual gate control
            (gamepad2.square
                    ? shooter.openGate()
                    : shooter.closeGate()).schedule();

            // Manual transfer control
            if (gamepad2.left_trigger > SHOOTER_TRIGGER_DEADBAND) {
                shooter.transfer(MANUAL_TRANSFER_POWER).schedule();
            } else {
                shooter.transferStop().schedule();
            }

        }

        // Manual velocity adjustments
        if (gamepad2.dpadUpWasPressed()) {
            manualVelocityOffset += VELOCITY_STEP;
        }

        if (gamepad2.dpadDownWasPressed()) {
            manualVelocityOffset -= VELOCITY_STEP;
        }

        // Check flywheel readiness
        boolean ready = shooter.isShooterReady();

        // Automatic firing conditions
        boolean automaticFire =
                autoShootEnabled &&
                        inShootingZone &&
                        autoAimAligned &&
                        ready &&
                        !firing &&
                        !autoShotTriggered;

        if (!firing) {

            if (automaticFire) {

                telemetry.addLine("AUTO FIRE!");

                // Prevent another automatic shot this zone entry
                autoShotTriggered = true;

                shooter.fire(FIRE_TRANSFER_TIME_MS).schedule();

            } else if (firePressed) {

                // Preserve manual firing
                shooter.fire(FIRE_TRANSFER_TIME_MS).schedule();
            }
        }

        // Controller feedback
        if (ready) {
            gamepad2.rumble(1.0, 1.0, 100);
        } else {
            gamepad2.stopRumble();
        }

        // Telemetry
        telemetry.addLine(revving
                ? "Flywheel Active"
                : "Flywheel Inactive");

        telemetry.addData("Shooting Distance", "%.1f", distance);
        telemetry.addData("Automatic Velocity", "%.0f", automaticVelocity);
        telemetry.addData("Final Velocity", "%.0f", finalVelocity);
        telemetry.addData("Manual Offset", "%.0f", manualVelocityOffset);

        telemetry.addData("Shooter Ready", ready);
        telemetry.addData("Shooter Firing", firing);
        telemetry.addData("Auto Shot Triggered", autoShotTriggered);

        telemetry.addData("Shooter1 Speed", shooter.getShooterVelocity());
        telemetry.addData("Shooter2 Speed", shooter.getShooter2Velocity());
        telemetry.addData("Alliance", Alliance.values());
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
