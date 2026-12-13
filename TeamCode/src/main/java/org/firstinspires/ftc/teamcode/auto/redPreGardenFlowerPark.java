/*
THIS FILE IS FOR SHOOTING PRELOAD, GRABBING GARDEN,
SHOOTING GARDEN ON OPPOSITE SIDE, AND THEN PICKING AND SHOOTING
FLOWER. THEN PARKING.
 */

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

@Autonomous(name="redPreGardenFlowerPark", group="auto")
public class redPreGardenFlowerPark extends OpMode {
    private ElapsedTime pathTimer, opModeTimer; // 2. Change timer type to ElapsedTime
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private intakeOuttake take;
    private Path Path1, Path2, Path3, Path4;

    public enum PathState {
        SHOOT_PRELOAD,
        PICK_GARDEN,
        TRAVEL_ACROSS,
        SHOOT_GARDEN,
        PICK_FLOWER,
        SHOOT_FLOWER,
        PARK,
        COMPLETED,
    }
    private static final double PRELOAD_SPEED = HiveShotTuning.MANUAL_SPEED;
    private boolean revving = false;
    private boolean firing = false;
    private boolean requireAim = true;
    private PathState pathState;

    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose point1 = poseFactory.of(9, 8, 180);
    private final Pose point2Start = poseFactory.of(9, 8, 90);
    private final Pose point2 = poseFactory.of(41.5113, 123.3625, 90);
    private final Pose point3Start = poseFactory.of(41.5113, 123.3625, 90);
    private final Pose point3 = poseFactory.of(46.6524, 130.2456, 90);
    private final Pose point4Start = poseFactory.of(46.6524, 130.2456, 90);
    private final Pose point4 = poseFactory.of(10.7919, 113.6986, 0);
    public void buildPaths() {
        Path1 = line(start, point1).linear(start, point1);
        Path2 = line(point2Start, point2).linear(point2Start, point2);
        Path3 = line(point3Start, point3).linear(point3Start, point3);
        Path4 = line(point4Start, point4).linear(point4Start, point4);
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
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.intake.setPower(1.0);
                    follower.follow(Path1);
                    setPathState(PathState.TRAVEL_ACROSS);
                }
                break;

            case TRAVEL_ACROSS:
                if (!follower.isBusy() && pathTimer.seconds() > 4.5) {
                    follower.follow(Path2);
                    setPathState(PathState.SHOOT_GARDEN);
                }
                break;

            case SHOOT_GARDEN:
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
                    setPathState(PathState.PICK_FLOWER);
                }
                break;

            case PICK_FLOWER:
                if (!follower.isBusy() && pathTimer.seconds() > 0.75) {
                    take.intake.setPower(1.0);
                    follower.follow(Path3);
                    setPathState(PathState.SHOOT_FLOWER);
                }
                break;

            case SHOOT_FLOWER:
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
                if (!follower.isBusy() && pathTimer.seconds() > 0.5) {
                    follower.follow(Path4);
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