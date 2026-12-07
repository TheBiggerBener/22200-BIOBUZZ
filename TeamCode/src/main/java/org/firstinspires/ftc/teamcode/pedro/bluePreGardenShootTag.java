package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;

@Autonomous(name = "bluePreGardenShootTag", group = "auto")
public class bluePreGardenShootTag extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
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

    public enum PathState {
        SHOOT,
        GARDENBALLS,
        TRAVELSHOOT,
        TAGCHECK,
        SHOOT1,
        TRAVEL,
        PARK,
        COMPLETED,
    }// state machine to keep track of diff paths

    private PathState pathState;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(82.2, 136, -90);
    private final Pose point1 = poseFactory.of(132, 136, 0);
    private final Pose point2 = poseFactory.of(105.6887, 13.4927, 0);
    private final Pose point3Start = poseFactory.of(105.6887, 13.4927, 0);
    private final Pose point3 = poseFactory.of(131.8783, 45.83, 0);
    private Path Path1, Path2, Path3;


    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point1, point2).constant(point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public void statePathUpdate() {
        switch (pathState) {
            case SHOOT:
                revving = true;
                firing = true;
                requireAim = pathTimer.seconds() < AIM_GIVE_UP_SEC;

                if (pathTimer.seconds() > 4.0) {
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.GARDENBALLS);
                }
                break;
            case GARDENBALLS:
                // Wait for path to complete, then shoot
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    take.launcher.setVelocity(0);
                    take.launcher2.setVelocity(0);
                    take.intakeBalls();
                    follower.follow(Path1);
                    setPathState(PathState.TRAVELSHOOT);
                }
                break;
            case TRAVELSHOOT:
                // Start path to grab first 3 samples
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path2);
                    take.stopBalls();
                    setPathState(PathState.SHOOT1);
                }
                break;
            case TAGCHECK:
                if (!follower.isBusy() && pathTimer.seconds() > 2.5) {
                    if (take.checkForTags(38) || take.checkForTags(39) || take.checkForTags(40) || take.checkForTags(41)) {
                        setPathState(PathState.SHOOT1);
                    }
                }
            case SHOOT1:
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
            case PARK:
                if (!follower.isBusy()) {
                    follower.follow(Path3);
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
        pathState = PathState.SHOOT;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        follower = Constants.create(hardwareMap); // TODO IN Constants.java

        take = new intakeOuttake(hardwareMap);
        take.setAlliance(true);   // BLUE: aim at tags 38-45. Say it once, here.

        buildPaths();
        follower.setPose(start);

        telemetry.addData("missing hardware", take.missingDevices());
        telemetry.addData("turret", take.turretName());
    }

    public void start() {
        opModeTimer.reset();
        take.resetAim();          // turret to the middle, no remembered aim
        take.resetShot();         // wheels off, blocker holding the balls
        setPathState(pathState);
    }

    public void loop() {
        follower.update();

        // Aim FIRST, so the shooter below judges the turret on this loop's camera frame.
        // The first argument is "engaged", not the alliance - that was set in init().
        take.updateAim(true, Math.toDegrees(follower.pose().heading()));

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
