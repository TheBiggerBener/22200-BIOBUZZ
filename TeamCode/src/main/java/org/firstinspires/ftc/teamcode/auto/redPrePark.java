package org.firstinspires.ftc.teamcode.auto;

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

@Autonomous(name="redPrePark", group="auto")
public class redPrePark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1;

    public enum PathState {
        SHOOT_PRELOAD,
        PARK,
        COMPLETED
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;
    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;

    private final Pose start = poseFactory.of(52.2406, 9.8797, 90);
    private final Pose point1 = poseFactory.of(7.9631, 96.5683, 90);

    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case SHOOT_PRELOAD:
                revving = true;
                firing = true;

                take.revLauncher(900.0);
                if (pathTimer.seconds() > 1.5) {
                    take.intakeBalls();
                }
                take.blocker.setPosition(0.27);

                if (pathTimer.seconds() > 3.0) {
                    take.blocker.setPosition(0.0);
                    revving = false;
                    firing = false;
                    requireAim = false;
                    setPathState(PathState.PARK);
                }
                break;
            case PARK:
                if (!follower.isBusy()) {
                    take.revLauncher(0.0);
                    take.stopBalls();
                    follower.follow(Path1);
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
        pathState = PathState.SHOOT_PRELOAD;
        pathTimer = new ElapsedTime();
        opModeTimer = new ElapsedTime();
        follower = Constants.create(hardwareMap); // TODO IN Constants.java

        take = new intakeOuttake(hardwareMap);
        take.setAlliance(false);   // BLUE: aim at tags 38-45. Say it once, here.

        buildPaths();
        follower.setPose(start);

        telemetry.addData("missing hardware", take.missingDevices());
        telemetry.addData("turret", take.turretName());
    }

    public void start() {
        opModeTimer.reset();
        take.resetAim();          // turret to the middle, no remembered aim
        take.resetShot();         // wheels off, blocker holding the balls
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