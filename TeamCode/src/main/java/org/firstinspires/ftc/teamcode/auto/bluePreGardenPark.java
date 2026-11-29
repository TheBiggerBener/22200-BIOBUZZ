package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name = "bluePreGardenPark", group = "auto")
public class bluePreGardenPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;

    public enum PathState {
        SHOOT_PRELOAD,
        PICK_GARDEN,
        TRAVEL,
        SHOOT_GARDEN,
        PARK,
        COMPLETED,
    }// state machine to keep track of diff paths

    private final Pose start = poseFactory.of(85, 133, 0);
    private final Pose point1 = poseFactory.of(134, 133, 0);
    private final Pose point2Start = poseFactory.of(134, 133, -90);
    private final Pose point2 = poseFactory.of(99.0702, 21.0769, -90);
    private final Pose point3Start = poseFactory.of(99.0702, 21.0769, -90);
    private final Pose point3 = poseFactory.of(131.9129, 39.1538, -180);

    private void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point2Start, point2).linear(point2Start, point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1500.0);
                    take.launcher2.setVelocity(1500.0);
                    take.intakeBalls();

                    if (pathTimer.seconds() > 4.0) {
                        take.launcher.setVelocity(0.0);
                        take.launcher2.setVelocity(0.0);
                        setPathState(PathState.PICK_GARDEN);
                    }
                }
                break;

            case PICK_GARDEN:
                if (!follower.isBusy()) {
                    follower.follow(Path1);
                    setPathState(PathState.TRAVEL);
                }
                break;

            case TRAVEL:
                if (!follower.isBusy()) {
                    take.stopBalls();
                    follower.follow(Path2);
                    setPathState(PathState.SHOOT_GARDEN);
                }
                break;

            case SHOOT_GARDEN:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1500.0);
                    take.launcher2.setVelocity(1500.0);
                    take.intakeBalls();

                    if (pathTimer.seconds() > 4.0) {
                        take.launcher.setVelocity(0.0);
                        take.launcher2.setVelocity(0.0);
                        take.stopBalls();
                        setPathState(PathState.PARK);
                    }
                }

            case PARK:
                if (!follower.isBusy()) {
                    follower.follow(Path3);
                    setPathState(PathState.COMPLETED);
                }

            case COMPLETED:
                break;

            default:
                telemetry.addLine("No State Commanded");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
    }

    public void init() {
        pathState = PathState.SHOOT_PRELOAD;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        follower = Constants.createFollower(hardwareMap);

        // take = new intakeOuttake(hardwareMap);

        buildPaths();
        follower.setPose(start);
    }

    public void runOpMode() {
        opModeTimer.reset();
        setPathState(pathState);
    }

    public void loop() {
        follower.update();
        statePathUpdate();

        // telemetry
        telemetry.addData("Path State: ", pathState.toString());
        telemetry.addData("path time in seconds", pathTimer.seconds());

    }
}
