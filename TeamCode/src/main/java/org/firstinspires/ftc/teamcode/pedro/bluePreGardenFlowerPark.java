package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.auto.Constants;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;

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
    private static final double AIM_GIVE_UP_SEC = 2.0;
    // Wheel speed for the preload when the camera cannot measure the distance. With a hive
    // tag in view HiveShotTuning.SHOT_TABLE decides instead and this is unused.
    //
    // THIS IS NOT THE 1500 THIS FILE USED TO SEND. That 1500 was paired with launcher2
    // spinning the OTHER WAY (this file set both launchers to +1500; teleop sends +speed and
    // -speed). The shooter now does it teleop's way, so the old number no longer means the
    // same thing. Teleop's own hand speeds are 800-1090, so this starts from teleop's tuned
    // value - IT STILL HAS TO BE CHECKED ON THE ROBOT.
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;

    // Set by the state machine, acted on in loop(). The shooter has to be called EVERY loop,
    // including with rev false - that is what spins the wheels down again.
    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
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
                revving = true;
                firing = true;
                requireAim = pathTimer.seconds() < AIM_GIVE_UP_SEC;

                if (pathTimer.seconds() > 4.0) {
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.PARK);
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
                opModeTimer.reset();
                take.resetAim();          // turret to the middle, no remembered aim
                take.resetShot();         // wheels off, blocker holding the balls
                setPathState(pathState);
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