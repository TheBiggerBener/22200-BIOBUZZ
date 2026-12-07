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

@Autonomous(name = "bluePreGardenPark", group = "auto")
public class bluePreGardenPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;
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
                revving = true;
                firing = true;
                take.revLauncher(900.0);

                if (pathTimer.seconds() > 3.0) {
                    take.intakeBalls();
                    if (pathTimer.seconds() > 7.0) {
                        revving = false;
                        firing = false;
                        requireAim = true;
                        setPathState(PathState.PICK_GARDEN);
                    }
                }
                break;

            case PICK_GARDEN:
                if (!follower.isBusy()) {
                    take.intakeBalls();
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
        follower = Constants.createFollower(hardwareMap); // TODO IN Constants.java

        take = new intakeOuttake(hardwareMap);
        take.setAlliance(true);   // BLUE: aim at tags 38-45. Say it once, here.

        buildPaths();
        follower.setPose(start);

        telemetry.addData("missing hardware", take.missingDevices());
        telemetry.addData("turret", take.turretName());
    }

    public void runOpMode() {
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