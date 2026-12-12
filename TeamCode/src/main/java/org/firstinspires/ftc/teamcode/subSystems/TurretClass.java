
package org.firstinspires.ftc.teamcode.subSystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.subSystems.Field.Hive;

public class TurretClass {

    // Hardware
    private final CRServo leftServo;
    private final CRServo rightServo;
    private final DcMotorEx encoder;
    private final DigitalChannel limitSwitch;

    // ==========================================
    // CONFIGURATION
    // ==========================================

    private OLD_SHOOTER_TRANSFER newShooter;
    // Encoder calibration
    // Replace with your encoder's actual calibration.
    public static double TICKS_PER_TURRET_REV = 8192.0;

    // Maximum physical turret travel from home.
    public static double MAX_ANGLE = 270.0;

    // PID-style proportional control
    public static double KP = 0.012;
    public static double MAX_POWER = 0.65;
    public static double MIN_POWER = 0.08;

    // Homing speed
    public static double HOMING_POWER = 0.15;

    // How close we need to get to the target
    public static double TOLERANCE = 2.0;

    // SOTM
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

        // Required projectile velocity relative to the robot.
        double shotVX = dx / flightTime - robotVelocityX;
        double shotVY = dy / flightTime - robotVelocityY;

        // Desired field-relative firing direction.
        double fieldAngle = Math.atan2(shotVY, shotVX);

        // Convert to robot-relative direction.
        double relativeAngle = Math.toDegrees(
                fieldAngle - robotPose.heading()
        );

        // Normalize angle.
        relativeAngle = ((relativeAngle % 360) + 360) % 360;

        setTargetAngle(relativeAngle);
    }


    // ==========================================
    // STATE
    // ==========================================

    private boolean homed = false;
    private double targetAngle = 0;

    // ==========================================
    // CONSTRUCTOR
    // ==========================================

    public TurretClass(
            CRServo leftServo,
            CRServo rightServo,
            DcMotorEx encoder,
            DigitalChannel limitSwitch,
            OLD_SHOOTER_TRANSFER shooter
    ) {

        this.leftServo = leftServo;
        this.rightServo = rightServo;
        this.encoder = encoder;
        this.limitSwitch = limitSwitch;
        this.newShooter = shooter;

        // Depending on your mechanical mounting,
        // one servo may need to be reversed.
        rightServo.setDirection(DcMotorSimple.Direction.REVERSE);

        limitSwitch.setMode(DigitalChannel.Mode.INPUT);

        encoder.setMode(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        encoder.setMode(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        stop();
    }

    // ==========================================
    // HOMING
    // ==========================================

    public void startHoming() {
        homed = false;
    }

    public void home() {

        if (homed) {
            stop();
            return;
        }

        // Standard REV digital input:
        // false = switch pressed (normally-open wiring).
        if (!limitSwitch.getState()) {

            stop();

            encoder.setMode(
                    com.qualcomm.robotcore.hardware.DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );

            encoder.setMode(
                    com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER
            );

            targetAngle = 0;
            homed = true;

        } else {

            // Slowly move toward the home switch.
            setServoPower(-HOMING_POWER);
        }
    }

    // ==========================================
    // ENCODER
    // ==========================================

    public double getCurrentAngle() {

        return encoder.getCurrentPosition()
                * 360.0 / TICKS_PER_TURRET_REV;
    }

    public int getCurrentTicks() {
        return encoder.getCurrentPosition();
    }

    public boolean isHomed() {
        return homed;
    }

    // ==========================================
    // TARGET CONTROL
    // ==========================================

    public boolean isReadyToShoot() {

        if (!homed) return false;

        double angleError =
                Math.abs(targetAngle - getCurrentAngle());

        boolean turretAligned =
                angleError < TOLERANCE;

        boolean shooterReady =
                newShooter.isShooterReady();

        return turretAligned && shooterReady;
    }
    public void setTargetAngle(double degrees) {

        if (!homed) return;

        targetAngle = Range.clip(degrees, 0, MAX_ANGLE);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    // ==========================================
    // FIELD AIMING (PEDRO PATHING)
    // ==========================================

    public void aimAtFieldPoint(
            double robotX,
            double robotY,
            double robotHeadingRadians,
            double targetX,
            double targetY
    ) {

        if (!homed) return;

        // Angle from robot to target.
        double fieldAngle = Math.toDegrees(
                Math.atan2(
                        targetY - robotY,
                        targetX - robotX
                )
        );

        // Convert field angle into robot-relative angle.
        double relativeAngle = fieldAngle
                - Math.toDegrees(robotHeadingRadians);

        // Normalize to 0-360.
        relativeAngle = ((relativeAngle % 360) + 360) % 360;

        // Account for the turret's physical travel limits.
        setTargetAngle(relativeAngle);
    }

    // ==========================================
    // UPDATE / POSITION CONTROL
    // ==========================================

    public void update() {

        if (!homed) {
            stop();
            return;
        }

        double currentAngle = getCurrentAngle();

        double error = targetAngle - currentAngle;

        // Stop when sufficiently close.
        if (Math.abs(error) <= TOLERANCE) {
            stop();
            return;
        }

        // Proportional control.
        double power = error * KP;

        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        // Avoid insufficient servo power to overcome friction.
        if (Math.abs(power) < MIN_POWER) {
            power = Math.signum(error) * MIN_POWER;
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
