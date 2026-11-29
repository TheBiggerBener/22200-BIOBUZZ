package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name = "bluePreGardenShoot", group = "auto")
public class bluePreGardenShoot extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;


    public enum PathState {
        SHOOT,
        GARDENBALLS,
        TRAVELDOWN,
        SHOOT1,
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
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1060);
                    take.launcher2.setVelocity(1060);
                    if (pathTimer.seconds() > 1.0) {
                        take.intake.setPower(1.0);
                        take.intake2.setPower(1.0);
                        if (pathTimer.seconds() > 5.0) {
                            setPathState(PathState.GARDENBALLS);
                        }
                    }
                }
                break;
            case GARDENBALLS:
                // Wait for path to complete, then shoot
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    take.intakeBalls();
                    follower.follow(Path1);
                    setPathState(PathState.TRAVELDOWN);
                }
                break;
            case TRAVELDOWN:
                // Start path to grab first 3 samples
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    follower.follow(Path2);
                    take.stopBalls();
                    setPathState(PathState.SHOOT1);
                }
                break;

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
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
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
