/* MAY NOT USE */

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

@Autonomous(name = "bluePreGardenShootTag", group = "auto")
public class bluePreGardenShootTag extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;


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

    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;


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
                if (!follower.isBusy()) {
                   take.launcher.setVelocity(1060);
                   take.launcher2.setVelocity(1060);
                   take.intake.setPower(1.0);
                   take.intake2.setPower(1.0);
                    if (pathTimer.seconds() > 2.0) {
                        setPathState(PathState.GARDENBALLS);
                    }
                }
                break;
            case GARDENBALLS:
                // Wait for path to complete, then shoot
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    take.launcher.setVelocity(0);
                    take.launcher2.setVelocity(0);
                    take.intake.setPower(0);
                    take.intake2.setPower(0);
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
                if (!follower.isBusy()) {
                   take.launcher.setVelocity(1060);
                   take.launcher2.setVelocity(1060);
                    if (pathTimer.seconds() > 1.0) {
                        take.intake.setPower(1.0);
                        take.intake2.setPower(1.0);
                        if (pathTimer.seconds() > 5.0) {
                            setPathState(PathState.PARK);
                        }
                    }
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
