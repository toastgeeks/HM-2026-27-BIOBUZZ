
package org.firstinspires.ftc.teamcode.DiscoverFestAutos.java.LM1_AUTOS;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;
import org.firstinspires.ftc.teamcode.HiveVision.AprilTagConfig;
import org.firstinspires.ftc.teamcode.HiveVision.AprilTagTargeting;
import org.firstinspires.ftc.teamcode.HiveVision.LimelightBridge;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subSystems.*;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import static com.pedropathing.ivy.groups.Groups.race;

import java.util.List;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;



@Autonomous(name = "Hive Vision Test Auto")
public class Hive_Vision_Auto extends OpMode {

    private IntakeCode intake;
    private NEW_SHOOTER_TRANSFER newShooter;
    private Follower follower;
    private FlowerIntake arm;
    private AprilTagConfig config;
    private Limelight3A limelight;
    private boolean retryUsed = false;

    //Hive tag stuff
    List<AprilTagDetection> detections =
            LimelightBridge.toDetections(
                    limelight.getLatestResult(),
                    config
            );



    // ==============================
    // MARROW PROMPTER CONFIGURATION
    // ==============================

    private enum Alliance {
        RED,
        BLUE
    }

    private enum ParkLocation {
        LEFT,
        RIGHT
    }

    private Prompter prompter;

    private Alliance selectedAlliance = Alliance.RED;
    private ParkLocation selectedPark = ParkLocation.LEFT;

    private double delaySeconds = 0.0;
    private boolean promptsComplete = false;

    // Checks whether the nearest visible AprilTag indicates
    // that the hive has tipped.
    private boolean isHiveTipped() {

        if (limelight == null || config == null) {
            return false;
        }

        List<AprilTagDetection> detections =
                LimelightBridge.toDetections(
                        limelight.getLatestResult(),
                        config
                );

        if (detections == null || detections.isEmpty()) {
            return false;
        }

        AprilTagDetection nearest = null;

        for (AprilTagDetection detection : detections) {

            if (detection.ftcPose != null &&
                    (nearest == null ||
                            detection.ftcPose.range < nearest.ftcPose.range)) {

                nearest = detection;
            }
        }

        if (nearest == null) {
            return false;
        }

        return AprilTagConfig.isTipped(
                nearest.ftcPose.pitch,
                config.hiveBaselinePitchDeg,
                config.hiveTippedThresholdDeg
        );
    }


    private void setupPrompter() {

        prompter = new Prompter(this);

        prompter.prompt(
                        "alliance",
                        new OptionPrompt<>("Select Alliance",
                                Alliance.RED,
                                Alliance.BLUE)
                ).label("Alliance")

                .prompt(
                        "delay",
                        new ValuePrompt<>("Start Delay (seconds)",
                                Double.class,
                                0.0,
                                20.0,
                                0.0,
                                1.0)
                ).label("Start Delay")

                .prompt(
                        "park",
                        new OptionPrompt<>("Select Parking Position",
                                ParkLocation.LEFT,
                                ParkLocation.RIGHT)
                ).label("Parking Position")

                .showSummary()

                .onComplete(() -> {

                    selectedAlliance = prompter.get("alliance");
                    delaySeconds = prompter.get("delay");
                    selectedPark = prompter.get("park");

                    promptsComplete = true;

                });

    }

    // ==============================
    // POSES
    // ==============================

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose =
            poseFactory.of(55.5, 8.4, 270);

    private final Pose goToIntakeFromFlower1 =
            poseFactory.of(23.1224, 46.518, 180);

    private final Pose goToIntakeFromFlower1Control1 =
            poseFactory.of(57.2165, 24.522, 0);

    private final Pose intakeFromFlower1 =
            poseFactory.of(14.5228, 46.5714, 180);

    private final Pose backUpFromFlower1 =
            poseFactory.of(22.8507, 46.7545, 180);

    private final Pose goShoot1Start =
            poseFactory.of(22.8507, 46.7545, 180);

    private final Pose goShoot1 =
            poseFactory.of(60.9503, 130.6471, 90);

    private final Pose goShoot1Control1 =
            poseFactory.of(21.7767, 115.867, 0);

    private final Pose goShoot1Control2 =
            poseFactory.of(62.261, 114.3159, 0);

    private final Pose goToIntakeFromFlower2 =
            poseFactory.of(47.2125, 113.7953, 90);

    private final Pose goToIntakeFromFlower2Control1 =
            poseFactory.of(55.4944, 105.8768, 0);

    private final Pose intakeFromFlower2 =
            poseFactory.of(47.2125, 127.8455, 90.0001);

    private final Pose backUpFromFlower2 =
            poseFactory.of(47.0293, 113.5205, 90);

    private final Pose goShoot2Start =
            poseFactory.of(47.0293, 113.5205, 90);

    private final Pose goShoot2 =
            poseFactory.of(61.3167, 130.006, 90);

    private final Pose goShoot2Control1 =
            poseFactory.of(55.443, 104.9952, 0);

    private final Pose goParkStart =
            poseFactory.of(61.3167, 130.006, 90);

    private final Pose goParkControl1 =
            poseFactory.of(56.7729, 110.0926, 0);

    // Dynamically selected parking destination
    private Pose getParkPose() {

        if (selectedPark == ParkLocation.LEFT) {
            return poseFactory.of(13.78, 115.9, 0);
        } else {
            return poseFactory.of(13.78, 98.0, 0);
        }
    }

    // ==============================
    // PATHS
    // ==============================

    public Path goToIntakeFromFlower1() {
        return Paths.curve(
                startPose,
                goToIntakeFromFlower1Control1,
                goToIntakeFromFlower1
        ).linear(startPose, goToIntakeFromFlower1);
    }

    public Path intakeFromFlower1() {
        return Paths.line(
                goToIntakeFromFlower1,
                intakeFromFlower1
        ).constant(intakeFromFlower1);
    }

    public Path backUpFromFlower1() {
        return Paths.line(
                intakeFromFlower1,
                backUpFromFlower1
        ).constant(backUpFromFlower1);
    }

    public Path goShoot1() {
        return Paths.curve(
                goShoot1Start,
                goShoot1Control1,
                goShoot1Control2,
                goShoot1
        ).linear(goShoot1Start, goShoot1);
    }

    public Path goToIntakeFromFlower2() {
        return Paths.curve(
                goShoot1,
                goToIntakeFromFlower2Control1,
                goToIntakeFromFlower2
        ).constant(goToIntakeFromFlower2);
    }

    public Path intakeFromFlower2() {
        return Paths.line(
                goToIntakeFromFlower2,
                intakeFromFlower2
        ).tangent();
    }

    public Path backUpFromFlower2() {
        return Paths.line(
                intakeFromFlower2,
                backUpFromFlower2
        ).constant(backUpFromFlower2);
    }

    public Path goShoot2() {
        return Paths.curve(
                goShoot2Start,
                goShoot2Control1,
                goShoot2
        ).linear(goShoot2Start, goShoot2);
    }

    public Path goPark() {
        return Paths.curve(
                goParkStart,
                goParkControl1,
                getParkPose()
        ).linear(goParkStart, getParkPose());
    }

    // Return from the first flower pickup to starting position
    public Path returnToStart() {
        return Paths.line(
                backUpFromFlower1,
                startPose
        ).constant(startPose);
    }

    // New route from starting position to shooting position
    public Path goShoot1FromStart() {
        return Paths.line(
                startPose,
                goShoot1
        ).constant(goShoot1);
    }

    // Parking route if the hive fails to tip
    public Path parkFromStart() {
        return Paths.line(
                startPose,
                getParkPose()
        ).constant(getParkPose());
    }




    // path timeout
    private Command followWithTimeout(Path path, long timeoutMs) {

        return lazy(() -> {

            long startTime = System.currentTimeMillis();

            return sequential(

                    follow(follower, path).until(
                            () -> System.currentTimeMillis() - startTime >= timeoutMs
                    ),

                    instant(() -> {

                        if (System.currentTimeMillis() - startTime >= timeoutMs) {
                            follower.stop();
                        }

                    })
            );
        });
    }


    private Command afterHiveTippedRoutine() {

        return sequential(

                // Choose the correct route based on whether we retried
                conditional(
                        () -> retryUsed,

                        sequential(
                                follow(follower, goShoot1FromStart())
                        ),

                        sequential(
                                follow(follower, goShoot1())
                        )
                ),

                waitMs(500),
                newShooter.fire(2500),

                // Second flower
                follow(follower, goToIntakeFromFlower2()),

                arm.lowerArm(),
                waitMs(500),

                followWithTimeout(intakeFromFlower2(), 1500),

                waitMs(1500),

                follow(follower, backUpFromFlower2()),

                arm.raiseArm(),
                newShooter.rev(),

                follow(follower, goShoot2()),

                newShooter.fire(2500),
                newShooter.stopRev(),

                // Existing selected LEFT/RIGHT parking route
                follow(follower, goPark()),

                intake.run(0.0)
        );
    }


    private Command parkAfterFailedTip() {

        return sequential(

                newShooter.stopRev(),

                intake.run(0.0),

                // Robot is back at startPose after the retry
                follow(follower, parkFromStart())
        );
    }


    private Command autoRoutine() {

        retryUsed = false;

        return sequential(

                // Starting delay
                waitMs((long) (delaySeconds * 1000)),

                // Initial preload shot
                newShooter.rev(),
                waitMs(1000),
                newShooter.fire(2500),

                // First flower
                intake.run(1.0),

                follow(follower, goToIntakeFromFlower1()),

                arm.lowerArm(),
                waitMs(500),

                followWithTimeout(intakeFromFlower1(), 1500),

                waitMs(1500),

                follow(follower, backUpFromFlower1()),

                arm.raiseArm(),
                newShooter.rev(),

                // FIRST TIP CHECK: maximum 3 seconds
                race(
                        waitUntil(() -> isHiveTipped()),
                        waitMs(3000)
                ),

                // RETRY if the first attempt failed
                conditional(
                        () -> !isHiveTipped(),

                        sequential(

                                instant(() -> retryUsed = true),

                                follow(follower, returnToStart()),

                                newShooter.rev(),
                                waitMs(1000),

                                newShooter.fire(2500)
                        ),

                        instant(() -> {})
                ),

                // SECOND TIP CHECK: maximum 3 seconds
                race(
                        waitUntil(() -> isHiveTipped()),
                        waitMs(3000)
                ),

                // FINAL DECISION
                conditional(
                        () -> isHiveTipped(),

                        // Success: continue the normal autonomous
                        afterHiveTippedRoutine(),

                        // Failure: skip the other side and park
                        parkAfterFailedTip()
                )
        );
    }


    // ==============================
    // INIT
    // ==============================

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        intake = new IntakeCode(hardwareMap);

        newShooter = new NEW_SHOOTER_TRANSFER(hardwareMap);

        arm = new FlowerIntake(hardwareMap);

        newShooter.closeGate().schedule();
        arm.raiseArm().schedule();

        config = new AprilTagConfig();

        config.cameraMode = AprilTagConfig.MODE_LIMELIGHT;
        config.limelightName = "limelight";


        limelight = hardwareMap.get(
                Limelight3A.class,
                config.limelightName
        );

        limelight.setPollRateHz(config.limelightPollHz);
        limelight.start();

        newShooter.stop();

        setupPrompter();

        Scheduler.execute();
    }

    @Override
    public void init_loop() {

        prompter.run();

    }

    // ==============================
    // START
    // ==============================

    @Override
    public void start() {

        config.alliance = selectedAlliance.name();

        if (!promptsComplete) {
            telemetry.addLine("Prompts incomplete - using defaults");
            telemetry.update();
        }

        schedule(autoRoutine());
    }

    // ==============================
    // LOOP
    // ==============================

    @Override
    public void loop() {

        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("Alliance", selectedAlliance);
        telemetry.addData("Start Delay", delaySeconds);
        telemetry.addData("Parking", selectedPark);

        telemetry.update();
    }

    // ==============================
    // STOP
    // ==============================

    @Override
    public void stop() {

        OpModeStorage.autonomousEndPose = follower.pose();

    }
}
