package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

// For limelight
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.RobotLog;
import java.util.List;

import org.firstinspires.ftc.teamcode.auto.TagDistance;

import java.util.Map;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.hiveaim.GyroGuard;
import org.firstinspires.ftc.teamcode.hiveaim.HiveAim;
import org.firstinspires.ftc.teamcode.hiveaim.HiveAimTuning;
import org.firstinspires.ftc.teamcode.hiveaim.HiveFace;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShot;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;
import org.firstinspires.ftc.teamcode.hiveaim.WheelLoop;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;


import java.util.Locale;


// Not in the driver station list by itself any more: pick "TELEOP RED" or "TELEOP BLUE"
// (LlDrivemodeRed / LlDrivemodeBlue). They are this same code, aiming at that alliance's hive.
public class LlDrivemode extends LinearOpMode {
    // ======================== HIVE AIM ========================================
    // The turret aiming is HiveAim, the same class the "Hive Aim" OpMode uses, with its
    // numbers in HiveAimTuning (live-editable in Panels / FTC Dashboard). It is shared
    // rather than copied so tuning done there reaches this teleop, and so there is one
    // set of measured constants instead of two that drift apart.
    //
    // It only writes the turret servo, so aiming happens in the same loop pass as the
    // launcher and the drivetrain - nothing takes turns, and you can shoot while it aims.
    private static final int MAX_TAGS = 16;

    /** "30,31,32,33" -> {30,31,32,33}. Bad entries are skipped rather than thrown. */
    private static int[] parseHiveTags(String text) {
        String[] parts = text.split(",");
        int[] out = new int[parts.length];
        int n = 0;
        for (String part : parts) {
            try {
                out[n] = Integer.parseInt(part.trim());
                n++;
            } catch (NumberFormatException ignored) {
                // a stray comma or a typo in the dashboard field - skip it
            }
        }
        int[] trimmed = new int[n];
        System.arraycopy(out, 0, trimmed, 0, n);
        return trimmed;
    }

    // General variable set up
    double launcher_velocity = 1500;
    double poss = 0.28;
    private final ElapsedTime runtimew = new ElapsedTime();
    GoBildaPinpointDriver odo;
    //public Pose2D autoPos;
    Pose2D pos = null; // filled in from odo.getPosition() when the Pinpoint is present
    double oldTime = 0;
    double trapPos = 0.4;
    protected boolean alliance = true;   // true = red. Set by TELEOP RED / TELEOP BLUE.
    public double highVelocity = 1200.0;
    public double lowVelocity = 800.0;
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

        if (garden1 != null) { garden1.setPosition(0.8); }
        if (garden2 != null) { garden2.setPosition(0.2); }
        if (trap != null) { trap.setPosition(0.27); }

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
            launcher2.setDirection(DcMotorEx.Direction.REVERSE);
            // Our own wheel loop sends power itself (the encoders still report the speed).
            DcMotor.RunMode wheelMode = HiveShotTuning.OWN_WHEEL_LOOP
                    ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
            launcher.setMode(wheelMode);
            launcher2.setMode(wheelMode);
            launcher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            launcher2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            if (HiveShotTuning.FAST_RECOVERY) {
                // Our own speed-control numbers: back to speed after a ball without overshooting.
                PIDFCoefficients c = new PIDFCoefficients(HiveShotTuning.LAUNCHER_P,
                        HiveShotTuning.LAUNCHER_I, 0, HiveShotTuning.LAUNCHER_F);
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
                launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            }
        }


        // Limelight initalization HERE!
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(TagDistance.APRILTAG_PIPELINE);
        }


        // IMU HERE!
        imu = hardwareMap.get(IMU.class, "imu");
        // The hub orientation now comes from HiveAimTuning instead of being hard-coded.
        //
        // WHY THIS CHANGED: this OpMode had Logo UP / USB FORWARD, while HiveAimTuning
        // has Logo FORWARD / USB UP with a note that a coach physically checked on 12-03
        // that the hub stands on end with its USB ports up. Those two cannot both be
        // right, and HiveAim needs a correct heading or the turret aims wrong whenever
        // the robot turns.
        //
        // Nothing in this OpMode consumed the heading before - it was read into
        // 'orientation' each loop and the only use of it is commented out, and the drive
        // is robot-centric - so correcting this cannot change how the robot drives.
        // It is still an IMU change, which is review-flagged: see the PR notes.
        RevHubOrientationOnRobot.LogoFacingDirection logoFacing =
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
        RevHubOrientationOnRobot.UsbFacingDirection usbFacing =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;
        String hubOrientation;
        try {
            logoFacing = RevHubOrientationOnRobot.LogoFacingDirection.valueOf(
                    HiveAimTuning.LOGO_FACING.trim().toUpperCase());
            usbFacing = RevHubOrientationOnRobot.UsbFacingDirection.valueOf(
                    HiveAimTuning.USB_FACING.trim().toUpperCase());
            hubOrientation = "logo " + logoFacing + ", usb " + usbFacing;
        } catch (IllegalArgumentException bad) {
            // A typo in the dashboard must not stop the robot driving.
            hubOrientation = "BAD VALUE in HiveAimTuning - using logo FORWARD, usb UP";
        }
        // Kept in a variable because GyroGuard needs it to re-initialise the gyro when
        // it restarts a dead one.
        IMU.Parameters imuParameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(logoFacing, usbFacing));
        imu.initialize(imuParameters);


        // Odometry setup.
        // NO ODOMETRY ON THE ROBOT RIGHT NOW (Oct 2026). tryGet leaves odo null instead of
        // throwing, and every use below is guarded, so this runs fine without the Pinpoint.
        // Plug the Pinpoint in, configure it as "odo", and all of this wakes up on its own -
        // nothing to uncomment, nothing to remember.
        odo = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");

        if (odo != null) {
            // Type of odometry arm that the robot is using.
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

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

        // ROBOT CHECK (12-13): every name this teleop needs, against the robot's configuration.
        // On 12-12 the shooter motors were renamed in the configuration and R1 silently did nothing.
        String[] needed = {"frontLeft", "frontRight", "backLeft", "backRight", "intake", "intake2",
                "launcherMotor", "launcherMotor2", "trap", "turret", "garden", "garden2", "rgb",
                "limelight", "odo", "imu"};
        StringBuilder missing = new StringBuilder();
        for (String name : needed) {
            if (hardwareMap.tryGet(HardwareDevice.class, name) == null) missing.append(name).append("  ");
        }
        if (missing.length() > 0) {
            telemetry.addLine("!!! NOT IN THE ROBOT CONFIGURATION: " + missing);
            telemetry.addLine("!!! Fix the names in Configure Robot before the match.");
            RobotLog.ww("LlDrivemode", "MISSING devices: %s", missing);
        } else {
            telemetry.addLine("Robot check: all devices found");
        }
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;


        // HERE //
        // Heading for aiming: the Pinpoint first, the Control Hub gyro as backup.
        // GyroGuard holds the last good heading through a dropout rather than handing
        // back the gyro's false zero, and can restart a dead gyro in place.
        GyroGuard gyro = new GyroGuard(imu, imuParameters, odo);

        if (limelight != null) {
            limelight.setPollRateHz(100);   // HiveAim wants the freshest frame available
            limelight.start();
        }

        // ---------------- hive aim: turret servo and state ----------------
        // "yaw" first then "turret", the same order the rest of the robot code uses.
        Servo turretServo = hardwareMap.tryGet(Servo.class, "yaw");
        String turretName = "yaw";
        if (turretServo == null) {
            turretServo = hardwareMap.tryGet(Servo.class, "turret");
            turretName = "turret";
        }
        if (turretServo instanceof ServoImplEx) {
            ((ServoImplEx) turretServo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        HiveAim aim = new HiveAim();
        int[] hiveIds = new int[MAX_TAGS];
        double[] hiveTxs = new double[MAX_TAGS];
        double[] hiveTys = new double[MAX_TAGS];
        HiveShot shot = new HiveShot();
        HiveShotTuning.TABLE_TRIM = 0;   // a trim left over from the test mode must not follow us here
        launcher_velocity = 920.0;
        boolean handBlocker = false;
        boolean intakeEased = false;
        double intakeStallSince = Double.NaN;
        ElapsedTime batteryTimer = new ElapsedTime();
        double batteryVolts = 0, batteryLow = 99;
        double sentLight = -1;
        if (rgbLight == null) rgbLight = hardwareMap.tryGet(Servo.class, "rgb");
        double lastHiveTx = Double.NaN;
        double wheelA = 0, wheelB = 0;
        double sentWheel = -1, sentIntake = 0, sentBlocker = -1;
        double sentPowA = 0, sentPowB = 0;   // last power our own wheel loop sent
        ElapsedTime wheelResend = new ElapsedTime();
        ElapsedTime shotLogTimer = new ElapsedTime();
        HiveShot.State loggedShotState = HiveShot.State.IDLE;
        String hiveTagText = "";
        int[] hiveTags = new int[0];
        int[][] hiveFaces = new int[0][];   // the tags on each face of the hive
        int hiveFace = 0;                   // which face the camera is looking at
        HiveFace facePicker = new HiveFace();
        ElapsedTime tagLogTimer = new ElapsedTime();
        boolean autoAim = true;
        double sentTurretPosition = -1;
        ElapsedTime aimClock = new ElapsedTime();
        double lastAimNow = 0;


        aim.reset();
        if (turretServo != null) turretServo.setPosition(0.5);
        aimClock.reset();

        while (opModeIsActive()) {
            // HERE //
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            //limelight.updateRobotOrientation(orientation.getYaw(AngleUnit.DEGREES));

            //odo.update();

            // (the alliance comes from the mode that was picked - TELEOP RED or TELEOP BLUE -
            //  and cannot change during a match, so the turret can never swing to the other hive)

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


            // Hand speeds, used only when the camera cannot see the hive (no distance).
            // They sit on the measured shot table: about 2 ft, 3.5 ft and 5 ft from the hive.
            if (gamepad2.dpad_left) {
                launcher_velocity = 1090.0;
            } else if (gamepad2.dpad_right) {
                launcher_velocity = 920.0;
            } else if (gamepad2.dpad_down) {
                launcher_velocity = 800.0;
            }

            // (the launcher itself is driven by the SHOOTER LOOP further down)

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
            double x = gamepad1.left_stick_x * 1.1 * speedMultiplier;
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



            /* PID STUFF

            if (gamepad1.b) {

                stepIndex = (stepIndex + 1) % stepSizes.length;
            }

            if (gamepad1.dpad_right) {
                HiveShotTuning.LAUNCHER_F += stepSizes[stepIndex];
            }
            if (gamepad1.dpad_left) {
                HiveShotTuning.LAUNCHER_F -= stepSizes[stepIndex];
            }

            if (gamepad1.dpad_up) {
                HiveShotTuning.LAUNCHER_P += stepSizes[stepIndex];
            }

            if (gamepad1.dpad_down) {
                HiveShotTuning.LAUNCHER_P -= stepSizes[stepIndex];
            }


             */
            // Only for the hub's own speed control; skipped with our own wheel loop (and each
            // send costs loop time, so this would be better done once at INIT).
            if (launcher != null && !HiveShotTuning.OWN_WHEEL_LOOP) {
                PIDFCoefficients pidfCoefficients = new PIDFCoefficients(HiveShotTuning.LAUNCHER_P,
                        HiveShotTuning.LAUNCHER_I, 0, HiveShotTuning.LAUNCHER_F);
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
                launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            }



            // NaN rather than 0.0 while there is no launcher, so the readout says so plainly
            // instead of looking like a launcher that is spun down.
            double curVelocity = launcher != null ? launcher2.getVelocity() : Double.NaN;
            double error = Math.abs(curTargetVelocity - curVelocity);

            // x and y pos for distance based rpm via lookup (potentially)
            telemetry.addData("X-Pos", odo.getPosX(DistanceUnit.INCH));
            telemetry.addData("X-Pos", odo.getPosY(DistanceUnit.INCH));

            telemetry.addData("Target Velocity PIDF", curTargetVelocity);
            telemetry.addData("Current Velocity PIDF", Math.abs(curVelocity));
            telemetry.addData("Error PIDF", error);
            telemetry.addLine("-------------");
            telemetry.addData("Tuning P PIDF", HiveShotTuning.LAUNCHER_P);
            telemetry.addData("Tuning F PIDF", HiveShotTuning.LAUNCHER_F);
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

            // (the intake is driven by the SHOOTER LOOP further down; the left stick no longer
            //  changes the launcher speed - it fought with the aim nudge on the same stick)

            if (runtimew.seconds() > 0.05 && rgbLight != null) {
                // The light tells the drivers what the shooter is doing, from across the field:
                //   RED = blocker open (B held)        BLUE = intake feeding the shooter
                //   GREEN = ready, pull the trigger    YELLOW = wheels spinning up     off = idle
                poss = shot.feed() ? 0.611
                        : handBlocker ? 0.279
                        : shot.ready() ? 0.500
                        : shot.wheelSpeed() > 0 ? 0.388 : 0.0;
                if (poss != sentLight) {
                    rgbLight.setPosition(poss);
                    sentLight = poss;
                }
                runtimew.reset();
            }


            // (the blocker is driven by the SHOOTER LOOP further down)
            if (garden1 != null && garden2 != null) {
                if (gamepad1.xWasPressed()) {
                    if (garden1.getPosition() < 0.5) {
                        garden2.setPosition(0.2);
                        garden1.setPosition(0.8);
                    } else {
                        garden2.setPosition(0.85);
                        garden1.setPosition(0.15);
                    }
                }
            }

            double ticksPerRev = intake != null ? intake.getMotorType().getTicksPerRev() : 0.0;
            double actualRpm = (intake != null && ticksPerRev > 0.0)
                    ? intake.getVelocity() / ticksPerRev * 60.0
                    : Double.NaN;
            // General info output for the robot in the console
            //telemetry.addData("Status", odo.getDeviceStatus());
            telemetry.addData("ALLIANCE", alliance ? "RED - aiming at the red hive" : "BLUE - aiming at the blue hive");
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

            // ========================= HIVE AIM =================================
            // GP2 A toggles aiming, GP2 DPAD UP re-centres it (only while aiming is
            // off, because on 12-03 a mid-run reset threw the turret to the middle and
            // back 20 times), GP2 LEFT STICK X nudges the aim by hand.
            //
            // A toggle rather than a hold: gamepad 2's right bumper already drives the
            // launcher here, and the whole point is to keep aiming while shooting.
            double aimNow = aimClock.seconds();
            double aimDt = aimNow - lastAimNow;
            lastAimNow = aimNow;

            // Drivers asked (12-05): ONE button. Holding gamepad 2 RIGHT BUMPER aims the turret
            // AND spins the wheels; letting go stops both and the turret holds where it is.
            if (gamepad2.b != autoAim) {
                autoAim = gamepad2.b;
                RobotLog.ii("LlDrivemode", "HIVE_AIM %s", autoAim ? "ON" : "OFF");
            }
            if (gamepad2.dpadUpWasPressed() && !autoAim) {
                aim.reset();
                RobotLog.ii("LlDrivemode", "HIVE_AIM reset by driver");
            }

            // Re-read the tag list only when the dashboard text actually changes.
            String wantedTags = alliance ? HiveAimTuning.HIVE_TAGS_RED : HiveAimTuning.HIVE_TAGS_BLUE;
            if (!wantedTags.equals(hiveTagText)) {
                hiveTagText = wantedTags;
                hiveFaces = HiveAim.parseFaces(hiveTagText);
                hiveTags = hiveFaces.length > 0 ? hiveFaces[0] : new int[0];
                hiveFace = 0;
                facePicker.reset();
                RobotLog.ii("LlDrivemode", "HIVE_TAGS %s (%d tags)",
                        hiveTagText, hiveTags.length);
            }

            // Heading. GyroGuard picks the source (Pinpoint, else the hub gyro), holds
            // the last good value through a dropout, and never returns a false zero -
            // which is what the hand-rolled counter here used to be guarding against.
            double aimHeading = 0;
            double gyroRate = Double.NaN;
            double guardedHeading = gyro.heading(aimNow);
            if (HiveAimTuning.USE_HEADING && !gyro.isOut()) {
                aimHeading = HiveAimTuning.HEADING_SIGN * guardedHeading;
                if (HiveAimTuning.USE_GYRO_RATE) {
                    gyroRate = HiveAimTuning.HEADING_SIGN
                            * imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
                }
            }
            // BACK restarts a gyro that has gone out, the same button as in HiveAimOpMode.
            if (gamepad2.backWasPressed()) {
                gyro.restart(aimNow);
                RobotLog.ii("LlDrivemode", "GYRO restart by driver");
            }

            // Camera. Staleness is included in the age: HiveAim needs to know how old
            // the picture is to work out where the turret was when it was taken.
            int hiveCount = 0;
            double hiveAgeSec = 0;
            if (limelight != null) {
                LLResult aimResult = limelight.getLatestResult();
                if (aimResult != null && aimResult.isValid()) {
                    hiveAgeSec = (aimResult.getCaptureLatency()
                            + aimResult.getTargetingLatency()
                            + aimResult.getStaleness()) / 1000.0;
                    List<LLResultTypes.FiducialResult> aimFids = aimResult.getFiducialResults();
                    if (aimFids != null) {
                        for (LLResultTypes.FiducialResult f : aimFids) {
                            if (hiveCount >= MAX_TAGS) break;
                            hiveIds[hiveCount] = f.getFiducialId();
                            hiveTxs[hiveCount] = f.getTargetXDegrees();
                            hiveTys[hiveCount] = f.getTargetYDegrees();
                            hiveCount++;
                        }
                    }
                }
            }
            if (hiveAgeSec > 0.5) hiveCount = 0;   // too old to act on

            // The hive has tags on more than one side; aim with the side the camera can see.
            if (hiveFaces.length > 0) {
                int face = facePicker.pick(hiveFaces, hiveIds, hiveTys, hiveCount, aimNow);
                if (face != hiveFace) RobotLog.ii("hiveAim", "HIVE_FACE %d -> %d", hiveFace, face);
                hiveFace = face;
                hiveTags = hiveFaces[hiveFace];
            }
            if (hiveCount > 0 && tagLogTimer.seconds() >= 1.0) {
                tagLogTimer.reset();
                StringBuilder seenIds = new StringBuilder();
                for (int i = 0; i < hiveCount; i++) seenIds.append(hiveIds[i]).append(' ');
                RobotLog.ii("hiveAim", "TAGS_SEEN %s face=%d alliance=%s", seenIds, hiveFace, alliance ? "red" : "blue");
            }

            double aimStick = gamepad2.left_stick_x;
            if (Math.abs(aimStick) < 0.05) aimStick = 0;
            if (autoAim && aimStick != 0 && aimDt > 0 && aimDt < 0.1) {
                aim.nudge(-aimStick * HiveAimTuning.NUDGE_DEG_PER_SEC * aimDt);
            }

            aim.setMeasuredYawRate(gyroRate);
            aim.update(aimNow, aimHeading, hiveTags, hiveIds, hiveTxs, hiveCount,
                    hiveAgeSec, autoAim && turretServo != null);
            if (turretServo != null) {
                double aimPosition = aim.servoPosition();
                // Only send a changed command: each one costs milliseconds on the bus,
                // and a slow loop is a late turret.
                if (Math.abs(aimPosition - sentTurretPosition) > 0.0002) {
                    turretServo.setPosition(aimPosition);
                    sentTurretPosition = aimPosition;
                }
            }

            // ========================= SHOOTER LOOP (PSLL) =========================
            // The same loop the "Hive Aim" test mode uses (HiveShot, numbers in HiveShotTuning):
            // wheel speed from the distance to the hive, and the intake only feeds a ball when
            // the wheels are at speed - and, with aiming on, the turret is on the hive.
            //   GP2 RIGHT BUMPER (hold) = wheels      GP2 RIGHT TRIGGER = intake: collect with the
            //   wheels off, FIRE with them on         GP2 LEFT TRIGGER = intake backwards
            //   GP2 B = blocker by hand               GP2 LEFT BUMPER = wheels backwards (clear a jam)
            double tySum = 0;
            int tyCount = 0;
            for (int i = 0; i < hiveCount; i++) {
                for (int tag : hiveTags) {
                    if (hiveIds[i] == tag) { tySum += hiveTys[i]; tyCount++; break; }
                }
            }
            double rangeNow = Double.NaN;
            if (tyCount > 0 && HiveShotTuning.CAMERA_HEIGHT_IN > 0) {
                double up = HiveShotTuning.CAMERA_PITCH_DEG + tySum / tyCount;
                if (up > 0.5) {
                    rangeNow = (HiveShotTuning.TAG_HEIGHT_IN - HiveShotTuning.CAMERA_HEIGHT_IN)
                            / Math.tan(Math.toRadians(up));
                }
            }
            boolean haveLauncher = launcher != null && launcher2 != null;
            boolean rev = gamepad2.right_bumper && haveLauncher;
            boolean fire = rev && gamepad2.right_trigger > 0.5;
            boolean unjam = !rev && gamepad2.left_bumper && haveLauncher;
            // Drivers asked (12-05): the blocker is open ONLY while B is held, so they always
            // know where it is. Let go and it blocks again.
            handBlocker = gamepad2.b;
            if (rev) {
                wheelA = launcher.getVelocity();
                wheelB = launcher2.getVelocity();
            }
            // Judge the aim by the last picture that showed the hive: the camera does not have a
            // new one every loop. Aiming switched off = the drivers are aiming by hand.
            if (!Double.isNaN(aim.centerTx())) lastHiveTx = aim.centerTx();
            // If the camera has not seen the hive for a second, the drivers are aiming by eye
            // (hand speed): do not hold the shot back for a turret that has nothing to lock onto.
            boolean aimOk = !autoAim || !aim.seenWithin(aimNow, 1.0)
                    || (aim.seenWithin(aimNow, HiveShotTuning.AIM_SEEN_SEC)
                        && Math.abs(lastHiveTx) <= HiveShotTuning.aimTolDeg(shot.rangeIn())
                            * (shot.blockerOpen() ? HiveShotTuning.AIM_KEEP_MULT : 1.0));
            shot.update(aimNow, rangeNow, aimOk, wheelA, wheelB, rev, fire, launcher_velocity);

            double wheel = shot.wheelSpeed();
            if (haveLauncher) {
                if (unjam) {
                    launcher.setPower(-1.0);
                    launcher2.setPower(1.0);
                    sentWheel = -1;
                    sentPowA = sentPowB = 99;
                } else if (wheel > 0 && HiveShotTuning.OWN_WHEEL_LOOP) {
                    // Our own wheel loop: worked out every loop, sent when it changes.
                    double pa = WheelLoop.power(wheel, wheelA, batteryVolts);
                    double pb = WheelLoop.power(wheel, wheelB, batteryVolts);
                    if (Math.abs(pa - sentPowA) > 0.01) { launcher.setPower(pa); sentPowA = pa; }
                    if (Math.abs(pb - sentPowB) > 0.01) { launcher2.setPower(-pb); sentPowB = pb; }
                    sentWheel = wheel;
                } else if (wheel > 0) {
                    // Sent on a change, and again a few times a second while spinning.
                    if (Math.abs(wheel - sentWheel) > 2.0 || wheelResend.seconds() > 0.3) {
                        wheelResend.reset();
                        launcher.setVelocity(wheel);
                        launcher2.setVelocity(-wheel);
                        sentWheel = wheel;
                    }
                } else if (sentWheel != 0) {
                    launcher.setPower(0.0);
                    launcher2.setPower(0.0);
                    sentWheel = 0;
                    sentPowA = sentPowB = 0;
                }
            }

            boolean blockerOpen = handBlocker || (shot.blockerOpen() && !HiveShotTuning.BLOCKER_B_ONLY);
            double blockerPos = blockerOpen ? HiveShotTuning.BLOCKER_OPEN_POS : HiveShotTuning.BLOCKER_BLOCK_POS;
            if (trap != null && Math.abs(blockerPos - sentBlocker) > 0.001) {
                trap.setPosition(blockerPos);
                sentBlocker = blockerPos;
            }
            double intakeSpeed = shot.feed() ? HiveShotTuning.FEED_SPEED
                    : shot.blockerOpen() ? 0                       // paused mid-burst: hold the balls
                    : (!rev && gamepad2.right_trigger > 0.05) ? gamepad2.right_trigger * HiveShotTuning.COLLECT_SPEED
                    : gamepad2.left_trigger > 0.05 ? -gamepad2.left_trigger * HiveShotTuning.COLLECT_SPEED : 0;
            // Jam guard: collecting against the closed blocker with the intake nearly stopped.
            boolean collecting = intake != null && intake2 != null && intakeSpeed > 0 && !shot.feed() && !blockerOpen
                    && HiveShotTuning.INTAKE_STALL_GUARD;
            if (!collecting) {
                intakeEased = false;
                intakeStallSince = Double.NaN;
            } else if (!intakeEased) {
                if (Math.abs(intake.getVelocity()) < HiveShotTuning.INTAKE_STALL_FRAC * intakeSpeed) {
                    if (Double.isNaN(intakeStallSince)) intakeStallSince = aimNow;
                    else if (aimNow - intakeStallSince > HiveShotTuning.INTAKE_STALL_SEC) {
                        intakeEased = true;
                        RobotLog.ii("hiveAim", "INTAKE eased off: stopped against the blocker");
                    }
                } else {
                    intakeStallSince = Double.NaN;
                }
            }
            if (batteryTimer.seconds() > 0.5) {
                batteryTimer.reset();
                batteryVolts = hardwareMap.voltageSensor.iterator().next().getVoltage();
                if (batteryVolts < batteryLow) {
                    batteryLow = batteryVolts;
                    RobotLog.ii("hiveAim", "BATTERY new low %.1f V (intake %.0f, wheels %.0f)", batteryVolts, intakeSpeed, wheel);
                }
            }
            telemetry.addData("battery", "%.1f V now, lowest %.1f V%s", batteryVolts, batteryLow,
                    intakeEased ? "   INTAKE EASED OFF (full, against the blocker)" : "");
            if (intakeEased) {
                if (sentIntake != -9999) {
                    intake.setPower(HiveShotTuning.INTAKE_HOLD_POWER);
                    intake2.setPower(HiveShotTuning.INTAKE_HOLD_POWER);
                    sentIntake = -9999;
                }
            } else if (intake != null && intake2 != null && Math.abs(intakeSpeed - sentIntake) > 20.0) {
                if (intakeSpeed != 0) {
                    intake.setVelocity(intakeSpeed);
                    intake2.setVelocity(intakeSpeed);
                } else {
                    intake.setPower(0.0);
                    intake2.setPower(0.0);
                }
                sentIntake = intakeSpeed;
            }
            if (shot.state() != loggedShotState || (rev && shotLogTimer.seconds() >= 0.1)) {
                shotLogTimer.reset();
                loggedShotState = shot.state();
                RobotLog.ii("hiveAim", "SHOT state=%s range=%.1f want=%.0f wheels=%.0f/%.0f table=%b aim=%b aimOk=%b tx=%.2f feed=%b pauses=%d forced=%d volts=%.1f pow=%.2f/%.2f own=%b teleop",
                        shot.state(), shot.rangeIn(), wheel, Math.abs(wheelA), Math.abs(wheelB),
                        shot.speedFromTable(), autoAim, aimOk, aim.centerTx(), shot.feed(), shot.pauses(), shot.forced(),
                        batteryVolts, sentPowA, sentPowB, HiveShotTuning.OWN_WHEEL_LOOP);
            }
            telemetry.addLine();
            telemetry.addData("SHOOTER", shot.reason());
            telemetry.addData("distance in", Double.isNaN(shot.rangeIn()) ? "no hive tag - using the hand speed"
                    : String.format("%.1f", shot.rangeIn()));
            telemetry.addData("wheel speed wanted", "%.0f (%s)", rev ? wheel : launcher_velocity,
                    shot.speedFromTable() ? "shot table" : "hand speed, dpad left/right/down");
            telemetry.addData("wheel speed now", "%.0f / %.0f", Math.abs(wheelA), Math.abs(wheelB));
            telemetry.addData("blocker", blockerOpen ? "OPEN" : "closed - hold B to open");
            telemetry.addLine();
            telemetry.addData("HIVE AIM (hold gp2 right bumper)", turretServo == null
                    ? "NO 'yaw'/'turret' SERVO IN CONFIG"
                    : (autoAim ? ">>> AIMING <<<" : "off"));
            if (turretServo != null && autoAim) {
                telemetry.addData("aim", aim.hasAim()
                        ? String.format("bearing %+.1f  turret %+.1f  tags %d",
                                aim.bearingDeg(), aim.commandDeg(), aim.tagsSeen())
                        : "no hive tag seen yet");
                telemetry.addData("turret pos", "%.4f%s", aim.servoPosition(),
                        aim.atLimit() ? "   AT TRAVEL LIMIT" : "");
            }
            telemetry.addData("heading from", "%s%s", gyro.source(),
                    gyro.isOut() ? "   OUT - gp2 BACK to restart" : "");
            telemetry.addData("gyro dropouts / restarts",
                    gyro.dropouts() + " / " + gyro.restarts());

            telemetry.update();
            sleep(CYCLE_MS);
            idle();
        }
    }
}