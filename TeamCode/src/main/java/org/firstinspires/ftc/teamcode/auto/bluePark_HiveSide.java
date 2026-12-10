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

@Autonomous(name="bluePark_HiveSide", group="auto")
public class bluePark_HiveSide extends OpMode {
    private ElapsedTime pathTimer, opModeTimer;
    private Follower follower;
    private intakeOuttake take;
    private Path Path1;

    public enum PathState {
        PARK,
        COMPLETED
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private PathState pathState;

    private final Pose start = poseFactory.of(95.2327, 133.1685, -90);
    private final Pose point1 = poseFactory.of(131.7794, 47.7653, 180);

    public void buildPaths() {
        Path1 = Paths.line(start, point1).linear(start, point1);
    }

    public void statePathUpdate() {
        switch(pathState) {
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
        statePathUpdate();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("path time in seconds", pathTimer.seconds());
    }
}