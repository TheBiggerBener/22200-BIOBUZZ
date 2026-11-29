package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name="bluePrePark", group="auto")
public class bluePrePark extends OpMode {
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

    private final Pose start = poseFactory.of(89, 133, 0);
    private final Pose point1 = poseFactory.of(136.8273, 50.6199, 90);

    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1500.0);
                    take.launcher2.setVelocity(1500.0);
                    take.intakeBalls();

                    if (pathTimer.seconds() > 4.0) {
                        take.stopBalls();
                        take.launcher.setVelocity(0.0);
                        take.launcher2.setVelocity(0.0);
                        setPathState(PathState.PARK);
                    }
                }
            case PARK:
                if (!follower.isBusy()) {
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
        pathState = PathState.PARK;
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
