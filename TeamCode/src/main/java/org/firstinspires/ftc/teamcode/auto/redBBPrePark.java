package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;
import com.pedropathing.api.PoseFactory;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.ArrayList;
import java.util.List;

public class redBBPrePark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer; // 2. Change timer type to ElapsedTime
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private intakeOuttake take;
    private Path Path1, Path2, Path3, Path4;

    public enum PathState {
        SHOOT_PRELOAD,
        PICK_GARDEN,
        MOVE_BACK,
        PARK,
        COMPLETED,
    }

    private PathState pathState;

    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose point1 = poseFactory.of(6.2922, 8, 180);
    private final Pose point2Start = poseFactory.of(6.2922, 8.0133, 180);
    private final Pose point2 = poseFactory.of(27.8456, 13.059, 180);
    private final Pose point3Start = poseFactory.of(27.8456, 13.059, 100);
    private final Pose point3 = poseFactory.of(12.5939, 99.2721, 100);

    public void buildPaths() {
        Path1 = line(start, point1).linear(start, point1);
        Path2 = line(point2Start, point2).linear(point2Start,point2);
        Path3 = line(point3Start, point3).linear(point3Start, point3);
    }

    public void statePathUpdate() {
        switch(pathState) {
            case SHOOT_PRELOAD:
                if (!follower.isBusy()) {
                    take.launcher.setVelocity(1500.0);

                    if (pathTimer.seconds() > 0.0) {
                        take.intake.setPower(1.0);
                    }
                    if (pathTimer.seconds() > 4.0) {
                        take.launcher.setVelocity(0.0);
                        setPathState(PathState.PICK_GARDEN);

                    }
                }
                break;

            case PICK_GARDEN:
                if (!follower.isBusy()) {
                    follower.follow(Path1);
                    setPathState(PathState.MOVE_BACK);
                }
                break;

            case MOVE_BACK:
                if (!follower.isBusy()) {
                    follower.follow(Path2);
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
        follower = Constants.createFollower(hardwareMap);

        // take = new intakeOuttake(hardwareMap);

        buildPaths();
        follower.setPose(start);
    }

    public void runOpMode() {
        opModeTimer.reset();
        setPathState(pathState);
    }

    public void loop() {
        follower.update();
        statePathUpdate();

        // telemetry
        telemetry.addData("Path State: ", pathState.toString());
        telemetry.addData("path time in seconds", pathTimer.seconds());

    }
}
