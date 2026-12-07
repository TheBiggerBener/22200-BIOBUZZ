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

@Autonomous(name="bluePrePark", group="auto")
public class bluePrePark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1, Path2, Path3;

    public enum PathState {
        MOVE1,
        SHOOT_PRELOAD,
        MOVE,
        PARK,
        COMPLETED
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;

    // How long to stand still shooting the preload before driving off to park.
    private static final double SHOOT_SECONDS = 4.0;
    // If the turret has not locked onto the hive by now, shoot anyway rather than score
    // nothing. Before the turret existed this auto always shot blind, so this is the floor
    // it cannot do worse than.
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

    private final Pose start = poseFactory.of(89, 133, -90);
    private final Pose point1 = poseFactory.of(89, 128, -90);
    private final Pose point2Start = poseFactory.of(89, 128, -90);
    private final Pose point2 = poseFactory.of(100, 133, -90);
    private final Pose point3Start = poseFactory.of(100, 133, -90);

    private final Pose point3 = poseFactory.of(133.62, 45.4, -90);


    public void buildPaths() {

        Path1 = Paths.line(start, point1).linear(start, point1);
        Path2 = Paths.line(point2Start, point2).linear(point2Start, point2);
        Path3 = Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case MOVE1:
                if (!follower.isBusy()) {
                    take.setGardenOpen(true);
                    follower.follow(Path1);
                    setPathState(PathState.SHOOT_PRELOAD);
                }
                break;
            case SHOOT_PRELOAD:
                // Ask for wheels AND feed from the start. Nothing actually goes up until
                // HiveShot says the wheels are at speed and steady - and, while requireAim
                // is true, the turret is on the hive. The intake is NOT touched here: the
                // shooter owns it while it is feeding, so running it by hand as well would
                // push balls into a closed blocker.
                revving = true;
                firing = false;

                take.revLauncher(900.0);
                if (pathTimer.seconds() > 1.0) {
                    take.intakeBalls();
                }
                take.blocker.setPosition(0.27);
                if (pathTimer.seconds() > 4.0) {
                    take.blocker.setPosition(0.0);
                    revving = false;
                    firing = false;
                    requireAim = true;
                    setPathState(PathState.MOVE);
                }
                break;
            case MOVE:
                if (!follower.isBusy()) {
                    take.revLauncher(0.0);
                    take.stopBalls();
                    follower.follow(Path1);
                    setPathState(PathState.PARK);
                }
            case PARK:
                if (!follower.isBusy()) {
                    follower.follow(Path2);
                    setPathState(PathState.COMPLETED);
                }
                break;
            case COMPLETED:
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
        // Was PathState.PARK, which meant SHOOT_PRELOAD never ran and this auto only parked.
        pathState = PathState.MOVE1;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        take = new intakeOuttake(hardwareMap);
        follower = Constants.create(hardwareMap); // TODO IN Constants.java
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