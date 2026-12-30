package org.firstinspires.ftc.teamcode.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "Hall Effect Sensor Test", group = "Sensors")
public class HallEffectSensorOpMode extends LinearOpMode {

    // Declare the sensor as a DigitalChannel
    private DigitalChannel hallEffectSensor;

    @Override
    public void runOpMode() {
        // Initialize the sensor from the hardwareMap
        hallEffectSensor = hardwareMap.get(DigitalChannel.class, "hall_effect");

        // Set the digital channel to INPUT mode
        hallEffectSensor.setMode(DigitalChannel.Mode.INPUT);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean isMagnetDetected = !hallEffectSensor.getState();

            if (isMagnetDetected) {
                telemetry.addData("Magnet Status", "DETECTED (Triggered)");
                // Add mechanism logic here (e.g., stop a lift motor or reset an encoder)
            } else {
                telemetry.addData("Magnet Status", "Not Detected");
            }

            telemetry.update();
        }
    }
}
