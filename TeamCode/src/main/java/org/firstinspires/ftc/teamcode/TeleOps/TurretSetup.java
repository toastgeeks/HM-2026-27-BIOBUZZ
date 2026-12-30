
package org.firstinspires.ftc.teamcode.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Setup & Tuning", group = "Testing")
public class TurretSetup extends LinearOpMode {

    // ================= HARDWARE =================

    private CRServo leftServo;
    private CRServo rightServo;
    private AnalogInput encoder;
    private DigitalChannel homeSensor;

    // Change these to match your hardware configuration
    private static final String LEFT_SERVO = "turretLeft";
    private static final String RIGHT_SERVO = "turretRight";
    private static final String ENCODER = "turretEncoder";
    private static final String HOME_SENSOR = "turretHome";

    // ================= CONSTANTS =================

    private static final double GEAR_RATIO = 2.75;
    private static final double MAX_ANGLE = 540.0;

    private static final double DEFAULT_KP = 0.012;
    private static final double MAX_POWER = 0.65;
    private static final double MIN_POWER = 0.08;
    private static final double HOME_POWER = 0.15;
    private static final double TOLERANCE = 2.0;

    // Change to -1 if encoder direction is backwards
    private static final double ENCODER_DIRECTION = 1.0;

    // ================= STATE =================

    private double kp = DEFAULT_KP;
    private double targetAngle = 0;
    private double currentAngle = 0;
    private double previousVoltage = 0;
    private double accumulatedRotation = 0;
    private double motorPower = 0;

    private boolean automatic = false;
    private boolean homing = false;
    private boolean homed = false;

    private boolean lastCross, lastCircle, lastTriangle;
    private boolean lastSquare, lastUp, lastDown;
    private boolean lastLeft, lastRight;
    private boolean lastL1, lastR1, lastOptions;

    @Override
    public void runOpMode() {

        // ================= INITIALIZATION =================

        leftServo = hardwareMap.get(CRServo.class, LEFT_SERVO);
        rightServo = hardwareMap.get(CRServo.class, RIGHT_SERVO);

        encoder = hardwareMap.get(AnalogInput.class, ENCODER);

        homeSensor = hardwareMap.get(
                DigitalChannel.class, HOME_SENSOR);

        homeSensor.setMode(DigitalChannel.Mode.INPUT);

        // Reverse one servo because they are mirrored
        rightServo.setDirection(
                CRServo.Direction.REVERSE);

        previousVoltage = encoder.getVoltage();

        stopTurret();

        telemetry.setMsTransmissionInterval(50);

        telemetry.addLine("TURRET SETUP");
        telemetry.addLine("Keep the turret clear of obstacles.");
        telemetry.addLine("Press START to begin.");
        telemetry.addData("Encoder Voltage", "%.3f",
                encoder.getVoltage());
        telemetry.addData("Home Sensor", isHome());
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ================= MAIN LOOP =================

        while (opModeIsActive()) {

            updateEncoder();
            handleControls();

            if (homing) {
                if (isHome()) {
                    stopTurret();
                    resetEncoder();

                    homing = false;
                    homed = true;
                    automatic = false;

                } else {
                    setPower(-HOME_POWER);
                }

            } else if (automatic) {
                updateAutomatic();

            } else {
                double power = -gamepad1.left_stick_x * 0.3;

                if (Math.abs(power) < 0.05) {
                    power = 0;
                }

                // Software limits after homing
                if (homed) {
                    if (currentAngle <= 0 && power < 0)
                        power = 0;

                    if (currentAngle >= MAX_ANGLE && power > 0)
                        power = 0;
                }

                setPower(power);
            }

            showTelemetry();
        }

        stopTurret();
    }

    // ================= ENCODER =================

    private void updateEncoder() {

        double voltage = encoder.getVoltage();
        double maxVoltage = encoder.getMaxVoltage();

        double difference = voltage - previousVoltage;

        // Handle analog encoder wrapping
        if (difference > maxVoltage / 2.0) {
            difference -= maxVoltage;
        } else if (difference < -maxVoltage / 2.0) {
            difference += maxVoltage;
        }

        accumulatedRotation +=
                (difference / maxVoltage) * 360.0;

        currentAngle = accumulatedRotation
                / GEAR_RATIO * ENCODER_DIRECTION;

        previousVoltage = voltage;
    }

    private void resetEncoder() {
        accumulatedRotation = 0;
        currentAngle = 0;
        targetAngle = 0;
        previousVoltage = encoder.getVoltage();
    }

    // ================= HOME SENSOR =================

    private boolean isHome() {
        // Active-low Hall effect sensor
        return !homeSensor.getState();
    }

    // ================= MOTOR CONTROL =================

    private void setPower(double power) {

        motorPower = Range.clip(power, -MAX_POWER, MAX_POWER);

        leftServo.setPower(motorPower);
        rightServo.setPower(motorPower);
    }

    private void stopTurret() {
        setPower(0);
    }

    // ================= AUTOMATIC CONTROL =================

    private void updateAutomatic() {

        double error = targetAngle - currentAngle;

        if (Math.abs(error) <= TOLERANCE) {
            stopTurret();
            return;
        }

        double power = kp * error;

        if (Math.abs(power) < MIN_POWER) {
            power = Math.copySign(MIN_POWER, power);
        }

        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        // Prevent movement beyond physical limits
        if (currentAngle <= 0 && power < 0)
            power = 0;

        if (currentAngle >= MAX_ANGLE && power > 0)
            power = 0;

        setPower(power);
    }

    // ================= CONTROLLER =================

    private void handleControls() {

        // Cross: Home turret
        if (gamepad1.cross && !lastCross) {
            homing = true;
            automatic = false;
            homed = false;
        }

        // Circle: Emergency stop
        if (gamepad1.circle && !lastCircle) {
            homing = false;
            automatic = false;
            stopTurret();
        }

        // Triangle: Toggle automatic mode
        if (gamepad1.triangle && !lastTriangle) {
            if (homed) {
                automatic = !automatic;
                homing = false;
                targetAngle = currentAngle;
            }
        }

        // Square: Manually zero encoder
        if (gamepad1.square && !lastSquare) {
            automatic = false;
            homing = false;
            stopTurret();
            resetEncoder();
            homed = true;
        }

        // D-pad: Target angle
        if (automatic) {

            if (gamepad1.dpad_left && !lastLeft)
                targetAngle -= 5;

            if (gamepad1.dpad_right && !lastRight)
                targetAngle += 5;

            if (gamepad1.left_bumper && !lastL1)
                targetAngle -= 1;

            if (gamepad1.right_bumper && !lastR1)
                targetAngle += 1;

            targetAngle = Range.clip(
                    targetAngle, 0, MAX_ANGLE);
        }

        // D-pad up/down: Tune proportional gain
        if (gamepad1.dpad_up && !lastUp)
            kp += 0.001;

        if (gamepad1.dpad_down && !lastDown)
            kp -= 0.001;

        kp = Range.clip(kp, 0, 0.1);

        // Options: Restore default kP
        if (gamepad1.options && !lastOptions)
            kp = DEFAULT_KP;

        // Save button states
        lastCross = gamepad1.cross;
        lastCircle = gamepad1.circle;
        lastTriangle = gamepad1.triangle;
        lastSquare = gamepad1.square;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastL1 = gamepad1.left_bumper;
        lastR1 = gamepad1.right_bumper;
        lastOptions = gamepad1.options;
    }

    // ================= TELEMETRY =================

    private void showTelemetry() {

        telemetry.addLine("===== TURRET STATUS =====");

        telemetry.addData("Mode",
                homing ? "HOMING" :
                        automatic ? "AUTOMATIC" : "MANUAL");

        telemetry.addData("Homed", homed);
        telemetry.addData("Home Sensor", isHome());
        telemetry.addData("Encoder Voltage", "%.3f V",
                encoder.getVoltage());

        telemetry.addLine();

        telemetry.addData("Current Angle", "%.2f deg",
                currentAngle);
        telemetry.addData("Target Angle", "%.2f deg",
                targetAngle);
        telemetry.addData("Error", "%.2f deg",
                targetAngle - currentAngle);

        telemetry.addData("Servo Power", "%.3f", motorPower);
        telemetry.addData("kP", "%.4f", kp);
        telemetry.addData("Max Angle", "%.0f", MAX_ANGLE);

        telemetry.addLine();
        telemetry.addLine("===== PS5 CONTROLS =====");
        telemetry.addLine("Left Stick X: Manual movement");
        telemetry.addLine("X: Home turret");
        telemetry.addLine("O: Stop turret");
        telemetry.addLine("Triangle: Toggle automatic");
        telemetry.addLine("Square: Zero encoder");
        telemetry.addLine("D-pad L/R: Target +/- 5 deg");
        telemetry.addLine("L1/R1: Target +/- 1 deg");
        telemetry.addLine("D-pad U/D: kP +/- 0.001");
        telemetry.addLine("Options: Reset kP");

        telemetry.update();
    }
}
