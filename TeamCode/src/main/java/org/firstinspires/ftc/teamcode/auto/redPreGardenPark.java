package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;
import com.pedropathing.api.PoseFactory;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name="redPreGardenPark", group="auto")
public class redPreGardenPark extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private ElapsedTime pathTimer, opModeTimer;
    private intakeOuttake take;
    private Path Path1, Path2, Path3;

    public enum PathState {
        SHOOT_PRELOAD,
        PICK_GARDEN,
        TRAVEL,
        SHOOT_GARDEN,
        PARK,
        COMPLETED,
    }
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;
    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
    private PathState pathState;

    private final Pose start = poseFactory.of(57.462, 8, 180);
    private final Pose point1 = poseFactory.of(9.1771, 8, 180);
    private final Pose point2Start = poseFactory.of(9.1771, 8, -105);
    private final Pose point2 = poseFactory.of(38.7688, 120.6077, -105);
    private final Pose point3Start = poseFactory.of(38.7688, 120.6077, 0);
    private final Pose point3 = poseFactory.of(10.7381, 120.61, 0);

    public void buildPaths() {
        Path1 = line(start, point1).linear(start, point1);
        Path2 = line(point2Start, point2).linear(point2Start, point2);
        Path3 = line(point3Start, point3).linear(point3Start, point3);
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
                    setPathState(PathState.PICK_GARDEN);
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