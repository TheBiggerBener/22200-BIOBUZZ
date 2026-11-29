package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name = "bluePreGardenFlowerPark", group = "auto")
public class bluePreGardenFlowerPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3, Path4;


    public enum PathState {
        SHOOT_PRELOAD,
        PICK_GARDEN,
        TRAVEL,
        SHOOT_GARDEN,
        PICK_FLOWER,
        SHOOT_FLOWER,
        PARK,
        COMPLETED,
    }// state machine to keep track of diff paths

    private PathState pathState;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85, 133, 0);
    private final Pose point1 = poseFactory.of(134, 133, 0);
    private final Pose point2Start = poseFactory.of(134, 133, -90);
    private final Pose point2 = poseFactory.of(99.0702, 21.0769, -90);
    private final Pose point3Start = poseFactory.of(99.0702, 21.0769, -90);
    private final Pose point3 = poseFactory.of(95.1286, 9.62, -90);
    private final Pose point4Start = poseFactory.of(95.1286, 9.62, -90);
    private final Pose point4 = poseFactory.of(131.9129, 39.1538, -180);

    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point2Start, point2).linear(point2Start, point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
        Path4 = Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public void statePathUpdate() {
        switch (pathState) {
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1580.0);
                    take.intakeBalls();
                    // take.turnToTag(true, true);
                    if (pathTimer.seconds() > 3.0) {
                        setPathState(PathState.PICK_GARDEN);
                    }
                }
                break;
            case PICK_GARDEN:
                // Wait for path to complete, then shoot
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    take.launcher.setVelocity(0.0);
                    take.intakeBalls();
                    follower.follow(Path1);
                    setPathState(PathState.TRAVEL);
                }
                break;
            case TRAVEL:
                // Start path to grab first 3 samples
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.stopBalls();
                    follower.follow(Path2);
                    setPathState(PathState.SHOOT_GARDEN);
                }
                break;
            case SHOOT_GARDEN:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1580.0);
                    // take.turnToTag(true, true);
                    take.intakeBalls();
                    if (pathTimer.seconds() > 4.0) {
                        take.launcher.setVelocity(0.0);

                        setPathState(PathState.PICK_FLOWER);
                    }
                }
                break;
            case PICK_FLOWER:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.intakeBalls();

                    if (pathTimer.seconds() > 0.25) {
                        follower.follow(Path3);
                        setPathState(PathState.SHOOT_FLOWER);
                    }
                }
                break;
            case SHOOT_FLOWER:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1580.0);
                    // take.turnToTag(true, true);
                    take.intakeBalls();
                    if (pathTimer.seconds() > 4.0) {
                        take.launcher.setVelocity(0.0);

                        setPathState(PathState.PARK);
                    }
                }
                break;
            case PARK:
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    follower.follow(Path4);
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
        follower = Constants.createFollower(hardwareMap); // TODO IN Constants.java
        // TODO add any init (limelight, flywheel, mechanisms)

        take = new intakeOuttake(hardwareMap);

        buildPaths();
        follower.setPose(start);
    }

    public void start() {
        opModeTimer.reset();
        setPathState(pathState);

    }

    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("path time in seconds", pathTimer.seconds());
    }
}
