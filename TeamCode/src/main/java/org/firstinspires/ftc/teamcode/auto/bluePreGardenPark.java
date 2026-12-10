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

@Autonomous(name = "bluePreGardenPark", group = "auto")
public class bluePreGardenPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3, Path4;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;

    public enum PathState {
        SHOOT_PRELOAD,
        TURN,
        PICK_GARDEN,
        TRAVEL,
        SHOOT_GARDEN,
        PARK,
        COMPLETED,
    }// state machine to keep track of diff paths

    private final Pose start = poseFactory.of(85, 133, -90);
    private final Pose point1 = poseFactory.of(114, 133, 0);
    private final Pose point2Start = poseFactory.of(114, 133, 0);
    private final Pose point2 = poseFactory.of(134, 133, 0);
    private final Pose point3Start = poseFactory.of(134, 133, 0);
    private final Pose point3 = poseFactory.of(103.2448, 17.2824, 118);
    private final Pose point4Start = poseFactory.of(103.2448, 17.2824, 118);
    private final Pose point4 = poseFactory.of(132.2498, 48.924, 180);

    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;


    private void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point2Start, point2).linear(point2Start, point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
        Path4 = Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case SHOOT_PRELOAD:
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
                    setPathState(PathState.TURN);
                }
                break;
            case TURN:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path1);
                    setPathState(PathState.PICK_GARDEN);
                }
                break;

            case PICK_GARDEN:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.intakeBalls();
                    follower.follow(Path2);
                    setPathState(PathState.TRAVEL);
                }
                break;

            case TRAVEL:
                if (!follower.isBusy()) {
                    // take.stopBalls();
                    follower.follow(Path3);
                    setPathState(PathState.SHOOT_GARDEN);
                }
                break;

            case SHOOT_GARDEN:
                revving = true;
                firing = false;

                if (!follower.isBusy()) {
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
                        setPathState(PathState.TURN);
                    }
                }
                break;

            case PARK:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path4);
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
        take = new intakeOuttake(hardwareMap);
        follower = Constants.create(hardwareMap);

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