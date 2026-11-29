package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.AnalogInput;


// For limelight
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.teamcode.auto.TagDistance;

import java.util.Map;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


import java.util.Locale;


@TeleOp
public class LlDrivemode extends LinearOpMode {
    // General variable set up
    double launcher_velocity = 1500;
    double poss = 0.28;
    private final ElapsedTime runtimew = new ElapsedTime();
    GoBildaPinpointDriver odo;
    //public Pose2D autoPos;
    Pose2D pos = null; // filled in from odo.getPosition() when the Pinpoint is present
    double oldTime = 0;
    boolean alliance = true;
    public double highVelocity = 1500.0;
    public double lowVelocity = 900.0;
    double curTargetVelocity = highVelocity;
    double F = 0.0;
    double P = 0.0;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;
    private DcMotorEx intake;
    private DcMotorEx intake2;
    private Servo garden1;
    private Servo garden2;
    private Servo trap;
    private DcMotorEx launcher;
    private DcMotorEx launcher2;
    Servo rgbLight; // For color
    private double distance;


    // HERE //
    // Enabled for cellDist(). tryGet below means a missing camera leaves this null rather
    // than killing the OpMode, so teleop still drives if the Limelight is unplugged.
    private Limelight3A limelight;
    private IMU imu;

    /**
     * Distance in INCHES to the closest AprilTag in view, or Double.NaN if it cannot answer.
     * Same math intakeOuttake.cellDist() uses - see TagDistance for what has to be
     * configured before it returns a real number. NEVER returns 0.0 for "no idea", so
     * always check Double.isNaN() before using it.
     */
    public double cellDist() {
        return TagDistance.closest(limelight == null ? null : limelight.getLatestResult());
    }

    /** Inches to one specific tag id, or NaN if that tag is not in view. */
    public double cellDist(int tagId) {
        return TagDistance.forTag(limelight == null ? null : limelight.getLatestResult(), tagId);
    }

    /** Inches to every tag in view, keyed by tag id. */
    public Map<Integer, Double> allCellDists() {
        return TagDistance.all(limelight == null ? null : limelight.getLatestResult());
    }

    @Override
    public void runOpMode() {

        // Motor/servo/limelight config
        DcMotorEx frontLeft = hardwareMap.tryGet(DcMotorEx.class, "frontLeft");
        DcMotorEx backLeft = hardwareMap.tryGet(DcMotorEx.class, "backLeft");
        DcMotorEx frontRight = hardwareMap.tryGet(DcMotorEx.class, "frontRight");
        DcMotorEx backRight = hardwareMap.tryGet(DcMotorEx.class, "backRight");
        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, "intake");
        DcMotorEx intake2 = hardwareMap.tryGet(DcMotorEx.class, "intake2");
        Servo garden1 = hardwareMap.tryGet(Servo.class, "garden");
        Servo garden2 = hardwareMap.tryGet(Servo.class, "garden2");
        Servo trap = hardwareMap.tryGet(Servo.class, "trap");
        // NO LAUNCHER ON THE ROBOT RIGHT NOW (Oct 2026). tryGet leaves this null instead
        // of throwing at init, and every use below is guarded. Bolt the launcher back on,
        // add it to the robot config, and it works again with nothing to uncomment.
        launcher = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor");
        launcher2 = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2");



        // Motor directions
        if (frontLeft != null && frontRight != null && backLeft != null && backRight != null) {
            frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
            backLeft.setDirection(DcMotorEx.Direction.FORWARD);
            frontRight.setDirection(DcMotorEx.Direction.REVERSE);
            backRight.setDirection(DcMotorEx.Direction.REVERSE);
            frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (intake != null && intake2 != null) {
            intake.setDirection(DcMotorEx.Direction.FORWARD);
            intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            intake2.setDirection(DcMotorEx.Direction.REVERSE);
            intake2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            intake2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }
        if (launcher != null && launcher2 != null) {
            launcher.setDirection(DcMotorEx.Direction.FORWARD);
            launcher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            launcher2.setDirection(DcMotorEx.Direction.REVERSE);
            launcher2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        }


        // Limelight initalization HERE!
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(TagDistance.APRILTAG_PIPELINE);
        }


        // IMU HERE!
        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(orientationOnRobot));


        // Odometry setup.
        // NO ODOMETRY ON THE ROBOT RIGHT NOW (Oct 2026). tryGet leaves odo null instead of
        // throwing, and every use below is guarded, so this runs fine without the Pinpoint.
        // Plug the Pinpoint in, configure it as "odo", and all of this wakes up on its own -
        // nothing to uncomment, nothing to remember.
        odo = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");

        if (odo != null) {
            // Type of odometry arm that the robot is using.
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

            // Direction
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                    GoBildaPinpointDriver.EncoderDirection.REVERSED);

            // Recalibrate the IMU while the robot is stationary. It calibrates itself at
            // power-on, but doing it again here makes sure the calibration is good - a bad one
            // gives a wrong starting x, y and heading, which hurts most in autonomous.
            // resetPosAndIMU also zeroes the position.
            odo.recalibrateIMU();
            odo.resetPosAndIMU();

            // TODO measure these in millimetres at the meeting - not accurate yet.
            // Tuned for 3110-0002-0001 Product Insight #1.
            odo.setOffsets(-40.213, -109.378, DistanceUnit.MM);

            odo.update();
            pos = odo.getPosition();

            // TODO this is LAST SEASON'S starting pose on the DECODE field. It is almost
            // certainly wrong for BIOBUZZ. Set the real start pose before trusting odometry
            // for anything field-relative.
            odo.setPosition(new Pose2D(DistanceUnit.MM,
                    609.6,
                    -1828.8,
                    AngleUnit.RADIANS,
                    0
            ));
        }

        //telemetry.addData("Autoposition: ", autoPos);
        //telemetry.addData("Status", "Initialized");
        //telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        //telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        //telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        //telemetry.addData("Heading Scalar", odo.getYawScalar());
        //telemetry.update();

        final int CYCLE_MS = 5;


        waitForStart();
        if (isStopRequested()) return;


        // HERE //
        if (limelight != null) {
            limelight.start();
        }


        while (opModeIsActive()) {
            // HERE //
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            //limelight.updateRobotOrientation(orientation.getYaw(AngleUnit.DEGREES));

            //odo.update();

            if (gamepad1.x) {
                alliance = false;
            } else if (gamepad1.b) {
                alliance = true;
            }

            double newTime = getRuntime();
            double loopTime = newTime - oldTime;
            double frequency = 1 / loopTime;
            oldTime = newTime;

           /*
           gets the current Position (x & y in mm, and heading in degrees) of the robot, and prints it.
            */
            //pos = odo.getPosition();
            //String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
            //telemetry.addData("Position", data);

           /*
           gets the current Velocity (x & y in mm/sec and heading in degrees/sec) and prints it.
            */
            //String velocity = String.format(Locale.US, "{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            //telemetry.addData("Velocity", velocity);


            if (gamepad2.dpad_left) { // medium
                launcher_velocity = 2100.0;
            } else if (gamepad2.dpad_right) { // low-mid (new)
                launcher_velocity = 1800.0;
            } else if (gamepad2.dpad_down) { // low
                launcher_velocity = 1500.0;
            }

            if (launcher != null && launcher2 != null) {
                if (gamepad2.right_bumper) {
                    launcher.setVelocity(launcher_velocity);
                    launcher2.setVelocity(-launcher_velocity);
                    launcher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                    launcher2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                } else if (gamepad2.left_bumper) {
                    launcher.setPower(-1.0);
                    launcher2.setPower(1.0);
                    launcher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                    launcher2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                } else {
                    launcher.setPower(0.0);
                    launcher2.setPower(0.0);
                    launcher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                    launcher2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                }
            }


            double speedMultiplier = 1.0;
            if (frontLeft != null && frontRight != null && backLeft != null && backRight != null) {
                if (gamepad1.left_trigger > 0.5 || gamepad1.left_bumper) {
                    if (gamepad1.left_trigger > 0.5) { speedMultiplier *= 0.4; } // Original - prev was 0.5
                    frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                    frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                    backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                    backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
                } else {
                    frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                    frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                    backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                    backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
                }
            }


            // Drive calculations
            double y = -gamepad1.left_stick_y * speedMultiplier;
            double x = -gamepad1.left_stick_x * 1.1 * speedMultiplier;
            double rx = gamepad1.right_stick_x * speedMultiplier;

            // To decrease 'noise' via small movements
            if (Math.abs(x) < 0.05) x = 0;
            if (Math.abs(y) < 0.05) y = 0;
            if (Math.abs(rx) < 0.05) rx = 0;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

            double fL_Motor = (y + x + rx) / denominator;
            double bL_Motor = (y - x + rx) / denominator;
            double fR_Motor = (y - x - rx) / denominator;
            double bR_Motor = (y + x - rx) / denominator;




            // Limelight alignment HERE //
            //LLResult llResult = limelight.getLatestResult();
            //boolean isValid = llResult != null && llResult.isValid();

            if (gamepad1.y) {
                if (curTargetVelocity == highVelocity) {
                    curTargetVelocity = lowVelocity;
                } else {
                    curTargetVelocity = highVelocity;
                }
            }



            // PID STUFF

            if (gamepad1.b) {

                stepIndex = (stepIndex + 1) % stepSizes.length;
            }

            if (gamepad1.dpad_right) {
                F += stepSizes[stepIndex];
            }
            if (gamepad1.dpad_left) {
                F -= stepSizes[stepIndex];
            }

            if (gamepad1.dpad_up) {
                P += stepSizes[stepIndex];
            }

            if (gamepad1.dpad_down) {
                P -= stepSizes[stepIndex];
            }

            /*if (launcher != null) {
                PIDFCoefficients pidfCoefficients = new PIDFCoefficients(175.0, 0, 0, 12.663387);
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }
            */


            // NaN rather than 0.0 while there is no launcher, so the readout says so plainly
            // instead of looking like a launcher that is spun down.
            double curVelocity = launcher != null ? launcher2.getVelocity() : Double.NaN;
            double error = curTargetVelocity - curVelocity;

            telemetry.addData("Target Velocity PIDF", curTargetVelocity);
            telemetry.addData("Current Velocity PIDF", curVelocity);
            telemetry.addData("Error PIDF", error);
            telemetry.addLine("-------------");
            telemetry.addData("Tuning P PIDF", P);
            telemetry.addData("Tuning F PIDF", F);
            telemetry.addData("Step Size PIDF", stepSizes[stepIndex]);
            telemetry.addLine("--------------");

            // AprilTag distance. NaN until the Limelight has 3D enabled with the right tag
            // size, or CAMERA_HEIGHT_IN / CAMERA_PITCH_DEG are measured in TagDistance.
            double dist = cellDist();
            telemetry.addData("cellDist (in)", Double.isNaN(dist) ? "no reading" : String.format("%.1f", dist));
            telemetry.addData("all tag dists", allCellDists());
            telemetry.addLine("--------------");


            /*if (isValid) {
                Pose3D botpose = llResult.getBotpose_MT2();
                //distance = getDistanceFromTag(llResult.getTy());
                telemetry.addData("Distance", distance);
                telemetry.addData("LL Timestamp", llResult.getTimestamp());
                telemetry.addLine("AprilTag Detected");
            } else {
                telemetry.addLine("No AprilTag Detected");
            }
            */

            /* Press a to turn on auto-aim (limelight)
            if (gamepad1.right_trigger > 0.0 && isValid) {
                double tx = llResult.getTx();
                // 'amt' of turn
                double kP = 0.02;
                double turnPower = kP * (tx+3);
                turnPower = Math.max(-0.3, Math.min(0.3, turnPower));
                if (Math.abs(tx) < 1.0) turnPower = 0;


                // Rotate robot via above
                fL_Motor += -turnPower;
                bL_Motor += -turnPower;
                fR_Motor += turnPower;
                bR_Motor += turnPower;




                // Telemetry for data
                telemetry.addData("Left/Right offset: ", tx);
                telemetry.addData("Turn Power: ", turnPower);
            }
            */
            // Regular Motor Controls
            if (frontLeft != null && frontRight != null && backLeft != null && backRight != null) {
                frontLeft.setPower(fL_Motor);
                backLeft.setPower(bL_Motor);
                frontRight.setPower(fR_Motor);
                backRight.setPower(bR_Motor);
            }

            // Intake motor's control
            if (intake != null && intake2 != null) {
                if (gamepad2.right_trigger > 0.0) { intake.setVelocity(gamepad2.right_trigger*2800); intake2.setVelocity(gamepad2.right_trigger*2800); } else if (gamepad2.left_trigger > 0.0){ intake.setVelocity(-gamepad2.left_trigger*2800); intake2.setVelocity(-gamepad2.left_trigger*2800);} else { intake.setPower(0.0); intake2.setPower(0.0); }
            }



            //Incremental velocity power for the launcher
            if (gamepad2.left_stick_y > 0.0) {
                launcher_velocity += 20;
            } else if (gamepad2.left_stick_y < 0.0) {
                launcher_velocity -= 20;
            }

            if (runtimew.seconds() > 0.05) {
                poss = 0.48 + 0.20 * Math.sin(getRuntime()*2*Math.PI*0.25);
                poss = Math.max(0.28, Math.min(0.68, poss));
                rgbLight.setPosition(poss);
                runtimew.reset();
            }


            if (trap != null) {
                if (gamepad2.b && trap.getPosition() > 0.5) {
                    trap.setPosition(0.15);
                } else if (gamepad2.b) {
                    trap.setPosition(0.8);
                }
            }
            if (garden1 != null && garden2 != null) {
                if (gamepad2.xWasPressed() && garden1.getPosition() == 1.0) {
                    garden1.setPosition(0.4);
                    garden2.setPosition(0.4);
                } else if (gamepad2.xWasPressed() && garden1.getPosition() == 0.4) {
                    garden1.setPosition(1.0);
                    garden2.setPosition(1.0);
                }
            }

            double ticksPerRev = intake != null ? intake.getMotorType().getTicksPerRev() : 0.0;
            double actualRpm = (intake != null && ticksPerRev > 0.0)
                    ? intake.getVelocity() / ticksPerRev * 60.0
                    : Double.NaN;
            // General info output for the robot in the console
            //telemetry.addData("Status", odo.getDeviceStatus());
            telemetry.addData("Alliance selected: ", alliance);
            telemetry.addData("intake velocity", intake.getVelocity());
            telemetry.addData("intake SHOULD be at this rpm", actualRpm);
            // telemetry.addData("Position on the field measured by inches: ", odo.getPosition());
            // telemetry.addData("Pinpoint Frequency", odo.getFrequency()); //prints/gets the current refresh rate of the Pinpoint
            telemetry.addData("REV Hub Frequency: ", frequency); //prints the control system refresh rate
            telemetry.addData("Launcher target velocity : ", launcher_velocity);
            telemetry.addData("Acc target velocity: ", launcher != null ? launcher.getVelocity() : Double.NaN);
            telemetry.addData("Acc launcher2 velocity: ", launcher2 != null ? launcher2.getVelocity() : Double.NaN);
            telemetry.addData("hardware", "launcher %s | limelight %s | odo %s",
                    launcher == null ? "ABSENT" : "ok",
                    limelight == null ? "ABSENT" : "ok",
                    odo == null ? "ABSENT" : "ok");
            telemetry.update();
            sleep(CYCLE_MS);
            idle();
        }
    }
}