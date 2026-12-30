package org.firstinspires.ftc.teamcode.subSystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.Range;

public class TurretClass {

    // ==========================================
    // HARDWARE
    // ==========================================

    private final CRServo leftServo;
    private final CRServo rightServo;

    private final AnalogInput axonEncoder;
    private final DigitalChannel hall_effect_sensor;

    private final OLD_SHOOTER_TRANSFER newShooter;

    // ==========================================
    // CONFIGURATION
    // ==========================================

    public static double SERVO_TO_TURRET_RATIO = 2.75;

    // Change to -1.0 if encoder direction is reversed.
    public static double ENCODER_DIRECTION = 1.0;

    // Physical turret travel from home.
    // Can be changed to 360.0 later.
    public static double MAX_ANGLE = 540.0;

    public static double KP = 0.012;
    public static double MAX_POWER = 0.65;
    public static double MIN_POWER = 0.08;

    public static double HOMING_POWER = 0.15;
    public static double TOLERANCE = 2.0;

    // Direction the shooter faces at turret home,
    // relative to the robot's forward direction.
    public static double SHOOTER_ANGLE_OFFSET = 0.0;

    // ==========================================
    // STATE
    // ==========================================

    private boolean homed = false;

    private double targetAngle = 0;
    private double currentAngle = 0;

    private double lastServoAngle = 0;
    private double totalServoAngle = 0;

    // ==========================================
    // CONSTRUCTOR
    // ==========================================

    public TurretClass(
            CRServo leftServo,
            CRServo rightServo,
            AnalogInput axonEncoder,
            DigitalChannel limitSwitch,
            OLD_SHOOTER_TRANSFER shooter
    ) {

        this.leftServo = leftServo;
        this.rightServo = rightServo;
        this.axonEncoder = axonEncoder;
        this.hall_effect_sensor = limitSwitch;
        this.newShooter = shooter;

        rightServo.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        limitSwitch.setMode(
                DigitalChannel.Mode.INPUT
        );

        lastServoAngle = getRawServoAngle();

        stop();
    }

    // ==========================================
    // AXON ENCODER
    // ==========================================

    private double getRawServoAngle() {

        return axonEncoder.getVoltage()
                / axonEncoder.getMaxVoltage()
                * 360.0;
    }

    private void updateEncoder() {

        double newAngle = getRawServoAngle();

        double delta = newAngle - lastServoAngle;

        // Handle crossing the encoder's 0/360 boundary.
        if (delta > 180.0) {
            delta -= 360.0;
        } else if (delta < -180.0) {
            delta += 360.0;
        }

        totalServoAngle += delta;
        lastServoAngle = newAngle;

        currentAngle =
                totalServoAngle
                        / SERVO_TO_TURRET_RATIO
                        * ENCODER_DIRECTION;
    }

    public double getCurrentAngle() {
        return currentAngle;
    }

    public double getRawEncoderAngle() {
        return getRawServoAngle();
    }

    public double getTotalServoAngle() {
        return totalServoAngle;
    }

    public boolean isHomed() {
        return homed;
    }

    // ==========================================
    // HOMING
    // ==========================================

    public void startHoming() {

        homed = false;
        targetAngle = 0;

        lastServoAngle = getRawServoAngle();
        totalServoAngle = 0;
        currentAngle = 0;
    }

    public void home() {

        if (homed) {
            stop();
            return;
        }

        updateEncoder();

        // False = Hall effect sensor triggered.
        if (!hall_effect_sensor.getState()) {

            stop();

            // Establish the turret's zero position.
            lastServoAngle = getRawServoAngle();

            totalServoAngle = 0;
            currentAngle = 0;
            targetAngle = 0;

            homed = true;

        } else {

            setServoPower(-HOMING_POWER);
        }
    }

    // ==========================================
    // ANGLE NORMALIZATION
    // ==========================================

    private double normalizeAngle(double angle) {

        return ((angle % 360.0) + 360.0) % 360.0;
    }

    // ==========================================
    // SMART TARGET SELECTION
    // ==========================================

    public void setTargetAngle(double degrees) {

        if (!homed) return;

        // Convert the requested angle to 0-360.
        double normalized = normalizeAngle(degrees);

        double bestTarget = -1;
        double shortestDistance = Double.MAX_VALUE;

        // Find every equivalent angle within the
        // turret's physical range.
        for (double candidate = normalized;
             candidate <= MAX_ANGLE;
             candidate += 360.0) {

            double distance =
                    Math.abs(candidate - currentAngle);

            if (distance < shortestDistance) {

                shortestDistance = distance;
                bestTarget = candidate;
            }
        }

        // Only accept physically reachable targets.
        if (bestTarget >= 0) {
            targetAngle = bestTarget;
        }
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    // ==========================================
    // SHOOTER READINESS
    // ==========================================

    public boolean isReadyToShoot() {

        if (!homed) return false;

        double angleError =
                Math.abs(targetAngle - currentAngle);

        boolean turretAligned =
                angleError <= TOLERANCE;

        boolean shooterReady =
                newShooter.isShooterReady();

        return turretAligned && shooterReady;
    }

    // ==========================================
    // SHOOTING ON THE MOVE
    // ==========================================

    public void aimAtTarget(
            Pose robotPose,
            double robotVelocityX,
            double robotVelocityY,
            Pose target,
            double flightTime
    ) {

        if (!homed || flightTime <= 0) return;

        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();

        // Compensate for robot movement.
        double shotVX =
                dx / flightTime - robotVelocityX;

        double shotVY =
                dy / flightTime - robotVelocityY;

        double fieldAngle =
                Math.atan2(shotVY, shotVX);

        double relativeAngle = Math.toDegrees(
                fieldAngle - robotPose.heading()
        );

        relativeAngle -= SHOOTER_ANGLE_OFFSET;

        // Automatically select the shortest valid path.
        setTargetAngle(relativeAngle);
    }

    // ==========================================
    // FIELD AIMING
    // ==========================================

    public void aimAtFieldPoint(
            double robotX,
            double robotY,
            double robotHeadingRadians,
            double targetX,
            double targetY
    ) {

        if (!homed) return;

        double fieldAngle = Math.toDegrees(
                Math.atan2(
                        targetY - robotY,
                        targetX - robotX
                )
        );

        double relativeAngle = fieldAngle
                - Math.toDegrees(robotHeadingRadians)
                - SHOOTER_ANGLE_OFFSET;

        setTargetAngle(relativeAngle);
    }

    // ==========================================
    // UPDATE / POSITION CONTROL
    // ==========================================

    public void update() {

        updateEncoder();

        if (!homed) {
            stop();
            return;
        }

        double error = targetAngle - currentAngle;

        // Stop when aligned.
        if (Math.abs(error) <= TOLERANCE) {
            stop();
            return;
        }

        double power = error * KP;

        power = Range.clip(
                power,
                -MAX_POWER,
                MAX_POWER
        );

        // Overcome static friction.
        if (Math.abs(power) < MIN_POWER) {
            power = Math.signum(error) * MIN_POWER;
        }

        // Prevent movement beyond physical limits.
        if (currentAngle <= 0 && power < 0) {
            stop();
            return;
        }

        if (currentAngle >= MAX_ANGLE && power > 0) {
            stop();
            return;
        }

        setServoPower(power);
    }

    // ==========================================
    // SERVO CONTROL
    // ==========================================

    private void setServoPower(double power) {

        leftServo.setPower(power);
        rightServo.setPower(power);
    }

    public void stop() {
        setServoPower(0);
    }

    public void disable() {
        stop();
    }
}