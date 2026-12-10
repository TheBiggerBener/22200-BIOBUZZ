package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "bluePreGardenFlowerPark", group = "auto")
public class bluePreGardenFlowerPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3, Path4, Path5, Path6, Path7;


    public enum PathState {
        SHOOT_PRELOAD,
        TURN,
        PICK_GARDEN,
        TRAVEL,
        SHOOT_GARDEN,
        TURN2,
        PICK_FLOWER,
        TURN3,
        SHOOT_FLOWER,
        PARK,
        COMPLETED,
    }// state machine to keep track of diff paths

    private PathState pathState;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;


    private final Pose start = poseFactory.of(85, 133, -90);
    private final Pose point1 = poseFactory.of(114, 133, 0);
    private final Pose point2Start = poseFactory.of(114, 133, 0);
    private final Pose point2 = poseFactory.of(135, 133, 0);
    private final Pose point3Start = poseFactory.of(135, 133, 0);
    private final Pose point3 = poseFactory.of(103.2448, 17.2824, 118);
    private final Pose point4Start = poseFactory.of(103.2448, 17.2824, 115);
    private final Pose point4 = poseFactory.of(94.6955, 18.1539, -90);
    private final Pose point5Start = poseFactory.of(94.6955, 18.1539, -90);
    private final Pose point5 = poseFactory.of(94.7, 9.5784, -90);
    private final Pose point6Start = poseFactory.of(94.7, 9.5784, -90);
    private final Pose point6 = poseFactory.of(103.24, 17.28, 118);
    private final Pose point7Start = poseFactory.of(103.24, 17.28, 118);
    private final Pose point7 = poseFactory.of(133.4322, 48.6557, 180);

    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point2Start, point2).linear(point2Start, point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
        Path4 = Paths.line(point4Start, point4).linear(point4Start, point4);
        Path5 = Paths.line(point5Start, point5).linear(point5Start, point5);
        Path6 = Paths.line(point6Start, point6).linear(point6Start, point6);
        Path7 = Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public void statePathUpdate() {
        switch (pathState) {
            case SHOOT_PRELOAD:
                revving = true;
                firing = false;

                take.revLauncher(900.0);
                if (pathTimer.seconds() > 1.5) {
                    take.intakeBalls();
                }
                take.blocker.setPosition(0.27);

                if (pathTimer.seconds() > 3.0) {
                    take.blocker.setPosition(0.0);
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.TURN);
                }
                break;
            case TURN:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.revLauncher(0.0);
                    follower.follow(Path1);
                    setPathState(PathState.PICK_GARDEN);
                }
            case PICK_GARDEN:
                // Wait for path to complete, then shoot
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    take.intakeBalls();
                    follower.follow(Path2);
                    setPathState(PathState.TRAVEL);
                }
                break;
            case TRAVEL:
                // Start path to grab first 3 samples
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    // take.stopBalls();
                    follower.follow(Path3);
                    setPathState(PathState.SHOOT_GARDEN);
                }
                break;
            case SHOOT_GARDEN:
                revving = true;
                firing = false;

                take.revLauncher(900.0);
                if (pathTimer.seconds() > 1.0) {
                    take.intakeBalls();
                }
                take.blocker.setPosition(0.27);
                if (pathTimer.seconds() > 3.0) {
                    take.blocker.setPosition(0.0);
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.TURN2);
                }
                break;
            case TURN2:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.setGardenOpen(true);
                    follower.follow(Path4);
                    setPathState(PathState.PICK_FLOWER);
                }
            case PICK_FLOWER:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.intakeBalls();
                    if (pathTimer.seconds() > 2.5) {
                        follower.follow(Path5);
                        setPathState(PathState.TURN3);
                    }
                }
                break;
            case TURN3:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path6);
                    take.setGardenOpen(false);
                    setPathState(PathState.SHOOT_FLOWER);
                }
                break;
            case SHOOT_FLOWER:
                revving = true;
                firing = false;

                take.revLauncher(900.0);
                if (pathTimer.seconds() > 1.0) {
                    take.intakeBalls();
                }
                take.blocker.setPosition(0.27);
                if (pathTimer.seconds() > 3.0) {
                    take.blocker.setPosition(0.0);
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.PARK);
                }
                break;
            case PARK:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path7);
                    setPathState(PathState.COMPLETED);
                }
                break;
            case COMPLETED:
                // stop all machinery - completed in shoot_3
                break;
            default:
                telemetry.addLine("No State Commanded");
                break;
        }
    }

    public void setPathState(PathState newState) { // nice helper function
        pathState = newState;
        pathTimer.reset();
    }

    public void init() {
        pathState = PathState.SHOOT_PRELOAD;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        take = new intakeOuttake(hardwareMap);
        follower = Constants.create(hardwareMap); // TODO IN Constants.java
        // TODO add any init (limelight, flywheel, mechanisms)

        buildPaths();
        follower.setPose(start);
    }

    public void start() {
        opModeTimer.reset();
        take.resetAim();
        take.resetShot();
        take.setGardenOpen(false);
        setPathState(pathState);
    }

    public void loop() {
        follower.update();

        take.updateAim(true, firing, Math.toDegrees(follower.pose().heading()));

        statePathUpdate();
        take.updateShot(revving, firing, PRELOAD_SPEED, requireAim);
        take.addTelemetry(telemetry);
        telemetry.addData("shooting", "rev %s  fire %s  aim required %s",
                revving, firing, requireAim);

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("path time in seconds", pathTimer.seconds());
    }
}