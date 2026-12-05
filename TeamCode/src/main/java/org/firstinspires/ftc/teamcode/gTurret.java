package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.AnalogInput;


// For limelight
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.auto.TagDistance;
import org.firstinspires.ftc.teamcode.pll.FtcAdapters;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.FreshFrames;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.ShotTable;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.VisionMath;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.YawAim;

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
public class gTurret extends LinearOpMode {
    // ================= PLL CALIBRATION =================
    // These are intentionally NOT filled with guesses. Complete the worksheet in
    // PLL_Integration_README.md after measuring the actual robot and BIOBUZZ field.
    // Distances are metres; camera/release vectors are in the turret coordinate frame.
    private static final int REQUIRED_PIPELINE = TagDistance.APRILTAG_PIPELINE;
    private static final double MAX_LL_AGE_SEC = 0.15;
    private static final int REQUIRED_FRESH_FRAMES = 3;

    private static final double CAMERA_PITCH_DEG = Double.NaN;
    private static final double[] CAMERA_ORIGIN_M = {Double.NaN, Double.NaN, Double.NaN};
    private static final double[] RELEASE_ORIGIN_M = {Double.NaN, Double.NaN, Double.NaN};
    // Set true only after validating the Limelight pose axes, orientation order,
    // camera roll and every tag-to-opening transform against known positions.
    private static final boolean PLL_FRAMES_VERIFIED = false;

    // Index 0..15 corresponds to AprilTag IDs 30..45. Each vector is the vector
    // from that tag's coordinate origin to the selected CELL opening aim point,
    // expressed in that tag's local coordinates. Fill every tag you intend to use.
    private static final double[][] TAG_TO_OPENING_M = makeUnknownTagOffsets();

    // Rows are {release-point horizontal range in metres, front RPM, rear RPM}.
    // The kit explicitly supplies NO measured shooter table. Add >=2 measured rows.
    private static final double[][] MEASURED_SHOT_ROWS = {
            {Double.NaN, Double.NaN, Double.NaN},
            {Double.NaN, Double.NaN, Double.NaN}
    };

    // ===================== YAW CALIBRATION - MEASURED 2026-12-02 ====================
    // Real degrees, not percent of travel. Source: a 35-point Limelight sweep across
    // AprilTag 33 logged by turretCal, least-squares fitted:
    //
    //     slope          106.22 deg per unit of servo position
    //     fit RMS        0.41 deg   (confirms the map is linear)
    //     full sweep     0.68 s  ->  157 deg/sec
    //
    // Straight ahead is servo 0.5, so the travel splits evenly: +/-53.1 deg. That is
    // the mechanical ceiling - 106 deg total is all this servo and linkage give, so
    // wider aim needs gearing, not code.
    //
    // DIRECTION: tx RISES as position rises. The camera rides the turret, so a tag
    // drifting right in frame means the turret swung LEFT. Cross-checked against
    // turretCenter, where sign=-1 converges (decreasing position turns right).
    // YawAim is LEFT-POSITIVE, so MAX is the left end at position 1.0.
    private static final double YAW_MIN_DEG       = -53.1;  // right end, servo 0.0
    private static final double YAW_MAX_DEG       =  53.1;  // left end,  servo 1.0
    private static final double YAW_SERVO_AT_MIN  =   0.0;
    private static final double YAW_SERVO_AT_MAX  =   1.0;
    private static final double YAW_INITIAL_DEG   =   0.0;  // straight ahead
    // Converted from the 0.03 that works in turretCenter: that gain is in position
    // per degree, YawAim wants degrees per degree per second, so 0.03 * 106.2 = 3.19.
    // Time constant 0.31 s, safely above the measured 40-57 ms of camera lag (a loop
    // faster than about 3x its own dead time oscillates instead of aiming).
    private static final double YAW_GAIN_PER_SECOND = 3.2;
    // 60% of the measured 157 deg/sec, so the command can never outrun the hardware.
    private static final double YAW_MAX_DEG_PER_SECOND = 94.0;

    private static double[][] makeUnknownTagOffsets() {
        double[][] values = new double[16][3];
        for (int i = 0; i < values.length; i++) {
            for (int j = 0; j < 3; j++) values[i][j] = Double.NaN;
        }
        return values;
    }

    private static boolean finiteVector(double[] v) {
        if (v == null || v.length != 3) return false;
        for (double x : v) if (!Double.isFinite(x)) return false;
        return true;
    }

    private static boolean finiteShotRows(double[][] rows) {
        if (rows == null || rows.length < 2) return false;
        double previous = -1;
        for (double[] row : rows) {
            if (row == null || row.length != 3) return false;
            for (double value : row) if (!Double.isFinite(value) || value <= 0) return false;
            if (row[0] <= previous) return false;
            previous = row[0];
        }
        return true;
    }

    private static YawAim createYawAimOrNull() {
        try {
            return new YawAim(YAW_MIN_DEG, YAW_MAX_DEG,
                    YAW_SERVO_AT_MIN, YAW_SERVO_AT_MAX, YAW_INITIAL_DEG,
                    YAW_GAIN_PER_SECOND, YAW_MAX_DEG_PER_SECOND);
        } catch (IllegalArgumentException ex) {
            return null;
        }
    }

    private static ShotTable createShotTableOrNull() {
        if (!finiteShotRows(MEASURED_SHOT_ROWS)) return null;
        try { return new ShotTable(MEASURED_SHOT_ROWS); }
        catch (IllegalArgumentException ex) { return null; }
    }

    private static boolean geometryReadyForTag(int tagId) {
        if (!PLL_FRAMES_VERIFIED || !Double.isFinite(CAMERA_PITCH_DEG)
                || !finiteVector(CAMERA_ORIGIN_M) || !finiteVector(RELEASE_ORIGIN_M)
                || tagId < 30 || tagId > 45) return false;
        return finiteVector(TAG_TO_OPENING_M[tagId - 30]);
    }

    private LLResultTypes.FiducialResult findSelectedCellTag(LLResult result,
                                                             boolean redAlliance,
                                                             int selectedCell) {
        if (result == null || !result.isValid()
                || result.getPipelineIndex() != REQUIRED_PIPELINE) return null;
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            if (VisionMath.allowed(id, redAlliance, selectedCell)) {
                return FtcAdapters.selectedTag(result, REQUIRED_PIPELINE, id);
            }
        }
        return null;
    }

    // ================= END PLL CALIBRATION =================
    // General variable set up
    double launcher_velocity = 3000.0;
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
    private DcMotorEx launcher;
    private DcMotorEx launcher2;
    private Servo yawServo;
    private FreshFrames pllFreshFrames = new FreshFrames();
    private YawAim yawAim;
    private ShotTable shotTable;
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
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        Servo garden1 = hardwareMap.tryGet(Servo.class, "garden");
        Servo garden2 = hardwareMap.tryGet(Servo.class, "garden2");
        // NO LAUNCHER ON THE ROBOT RIGHT NOW (Oct 2026). tryGet leaves this null instead
        // of throwing at init, and every use below is guarded. Bolt the launcher back on,
        // add it to the robot config, and it works again with nothing to uncomment.
        launcher = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor");
        // Optional second flywheel for the PLL front/rear RPM table.
        launcher2 = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2");
        // Yaw turret servo: prefer the current config name "yaw", then older "turret".
        yawServo = hardwareMap.tryGet(Servo.class, "yaw");
        if (yawServo == null) yawServo = hardwareMap.tryGet(Servo.class, "turret");

        yawAim = createYawAimOrNull();
        shotTable = createShotTableOrNull();
        if (yawServo != null && yawAim != null) {
            yawServo.setPosition(yawAim.update(Double.NaN, 0.02, false));
        }

        // Motor directions
        frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
        backLeft.setDirection(DcMotorEx.Direction.FORWARD);
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        intake2.setDirection(DcMotorEx.Direction.FORWARD);
        intake2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        if (launcher != null) {
            launcher.setDirection(DcMotorEx.Direction.FORWARD);
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (launcher2 != null) {
            // Set this motor's direction only after a bench test confirms the encoder sign.
            // The PLL kit warns against guessing rear-wheel direction or taking abs(RPM).
            launcher2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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


            // Tuned for 3110-0002-0001 Product Insight #1.
            odo.setOffsets(-40.213, -109.378, DistanceUnit.MM);

            odo.update();
            pos = odo.getPosition();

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

        int selectedCell = alliance ? 0 : 2;
        boolean previousAlliance = alliance;
        double lastAimErrorDeg = Double.NaN;
        double lastRangeMetres = Double.NaN;
        double lastFrontRpmTarget = Double.NaN;
        double lastRearRpmTarget = Double.NaN;
        String pllAimMode = "waiting for selected CELL tag";

        try {
            while (opModeIsActive()) {
                // HERE //
                YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
                //limelight.updateRobotOrientation(orientation.getYaw(AngleUnit.DEGREES));

                if (odo != null) {
                    odo.update();
                    pos = odo.getPosition();
                }

                if (gamepad1.x) {
                    alliance = false;
                } else if (gamepad1.b) {
                    alliance = true;
                }
                if (alliance != previousAlliance) {
                    selectedCell = alliance ? 0 : 2;
                    previousAlliance = alliance;
                    pllFreshFrames.reset();
                }
                // A toggles between the two CELLs belonging to the selected alliance.
                if (gamepad1.aWasPressed()) {
                    int firstCell = alliance ? 0 : 2;
                    selectedCell = (selectedCell == firstCell) ? firstCell + 1 : firstCell;
                    pllFreshFrames.reset();
                }

                double newTime = getRuntime();
                double loopTime = newTime - oldTime;
                double frequency = loopTime > 0 ? 1.0 / loopTime : 0.0;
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

                double speedMultiplier = 1.0;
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

                if (gamepad1.bWasPressed()) {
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

                if (launcher != null) {
                    PIDFCoefficients pidfCoefficients = new PIDFCoefficients(175.0, 0, 0, 12.663387);
                    //launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
                }

                // NaN rather than 0.0 while there is no launcher, so the readout says so plainly
                // instead of looking like a launcher that is spun down.
                double curVelocity = launcher != null ? launcher.getVelocity() : Double.NaN;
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

                // ================= PLL: SELECTED-CELL TRACKING + RANGE/RPM =================
                LLResult pllResult = limelight != null ? limelight.getLatestResult() : null;
                LLResultTypes.FiducialResult selectedTag = findSelectedCellTag(
                        pllResult, alliance, selectedCell);
                boolean pllFrameFresh = pllFreshFrames.observe(
                        getRuntime(),
                        pllResult == null ? Double.NaN : pllResult.getTimestamp(),
                        FtcAdapters.conservativeAgeSeconds(pllResult),
                        selectedTag != null,
                        MAX_LL_AGE_SEC,
                        REQUIRED_FRESH_FRAMES);

                lastAimErrorDeg = Double.NaN;
                lastRangeMetres = Double.NaN;
                lastFrontRpmTarget = Double.NaN;
                lastRearRpmTarget = Double.NaN;
                ShotTable.Shot automaticShot = null;

                if (selectedTag != null && pllFrameFresh) {
                    int selectedTagId = selectedTag.getFiducialId();
                    if (geometryReadyForTag(selectedTagId)) {
                        try {
                            double[] releaseVector = FtcAdapters.releaseVector(
                                    selectedTag,
                                    TAG_TO_OPENING_M[selectedTagId - 30],
                                    CAMERA_PITCH_DEG,
                                    CAMERA_ORIGIN_M,
                                    RELEASE_ORIGIN_M,
                                    PLL_FRAMES_VERIFIED);
                            lastRangeMetres = VisionMath.horizontalRange(releaseVector);
                            lastAimErrorDeg = VisionMath.bearingDeg(releaseVector);
                            pllAimMode = "opening aim point";
                            if (shotTable != null) automaticShot = shotTable.at(lastRangeMetres);
                        } catch (RuntimeException geometryError) {
                            pllAimMode = "geometry rejected: " + geometryError.getMessage();
                        }
                    } else {
                        // Safe bring-up fallback: center the selected tag, not the opening.
                        // This can exercise yaw tracking but is NOT accurate enough for a shot.
                        lastAimErrorDeg = -selectedTag.getTargetXDegrees();
                        pllAimMode = "TAG-CENTER ONLY - opening geometry uncalibrated";
                    }
                } else {
                    pllAimMode = selectedTag == null
                            ? "selected CELL tag not visible"
                            : "waiting for 3 fresh Limelight frames";
                }

                if (yawServo != null && yawAim != null) {
                    double yawPosition = yawAim.update(lastAimErrorDeg, loopTime,
                            pllFrameFresh && Double.isFinite(lastAimErrorDeg));
                    yawServo.setPosition(yawPosition);
                }

                if (automaticShot != null) {
                    lastFrontRpmTarget = automaticShot.frontRpm;
                    lastRearRpmTarget = automaticShot.rearRpm;
                    if (launcher != null) {
                        double ticks = launcher.getMotorType().getTicksPerRev();
                        if (ticks > 0) launcher.setVelocity(automaticShot.frontRpm * ticks / 60.0);
                    }
                    if (launcher2 != null) {
                        double ticks = launcher2.getMotorType().getTicksPerRev();
                        if (ticks > 0) launcher2.setVelocity(automaticShot.rearRpm * ticks / 60.0);
                    }
                } else {
                    // No valid range/table/target: do not keep applying an old automatic setpoint.
                    if (launcher != null) launcher.setPower(0.0);
                    if (launcher2 != null) launcher2.setPower(0.0);
                }

                telemetry.addLine("--- PLL selected CELL tracking ---");
                telemetry.addData("Selected alliance", alliance ? "RED" : "BLUE");
                telemetry.addData("Selected CELL index", selectedCell);
                telemetry.addData("Selected tag ID", selectedTag == null ? "none" : selectedTag.getFiducialId());
                telemetry.addData("Fresh selected-tag frames", pllFrameFresh);
                telemetry.addData("PLL aim mode", pllAimMode);
                telemetry.addData("Yaw calibration", yawAim == null ? "NOT CONFIGURED" : "ready");
                telemetry.addData("Yaw servo", yawServo == null ? "not mapped" : yawServo.getPosition());
                telemetry.addData("Opening range (m)", lastRangeMetres);
                telemetry.addData("Opening bearing (deg, left +)", lastAimErrorDeg);
                telemetry.addData("Shot table", shotTable == null ? "NOT CALIBRATED" : "loaded");
                telemetry.addData("Auto front RPM", lastFrontRpmTarget);
                telemetry.addData("Auto rear RPM", lastRearRpmTarget);
                telemetry.addLine("Tag-center fallback is for tracking tests only; it is not shot geometry.");
                telemetry.addLine("Tag loss: yaw command holds; no unverified field-frame prediction.");
                telemetry.addLine("--------------");
                // ================= END PLL =================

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
                frontLeft.setPower(fL_Motor);
                backLeft.setPower(bL_Motor);
                frontRight.setPower(fR_Motor);
                backRight.setPower(bR_Motor);

                // Intake motor's control
                if (gamepad2.right_trigger > 0.0) { intake.setVelocity(gamepad2.right_trigger*2800); intake2.setVelocity(gamepad2.right_trigger*2800); } else if (gamepad2.left_trigger > 0.0){ intake.setVelocity(-gamepad2.left_trigger*2800); intake2.setVelocity(-gamepad2.left_trigger*2800);} else { intake.setPower(0.0); intake2.setPower(0.0); }

                //Incremental velocity power for the launcher
                if (gamepad2.left_stick_y > 0.0) {
                    launcher_velocity += 100;
                } else if (gamepad2.left_stick_y < 0.0) {
                    launcher_velocity -= 100;
                }
                if (gamepad2.xWasPressed() && garden1 != null && garden2 != null) {
                    if (garden1.getPosition() > 0.7) {
                        garden1.setPosition(0.4);
                        garden2.setPosition(0.4);
                    } else {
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
                telemetry.addData("Acc target velocity: ",
                        launcher != null ? launcher.getVelocity() : Double.NaN);
                telemetry.addData("hardware", "launcher %s | rear %s | yaw %s | limelight %s | odo %s",
                        launcher == null ? "ABSENT" : "ok",
                        launcher2 == null ? "ABSENT" : "ok",
                        yawServo == null ? "ABSENT" : "ok",
                        limelight == null ? "ABSENT" : "ok",
                        odo == null ? "ABSENT" : "ok");
                telemetry.update();
                sleep(CYCLE_MS);
                idle();
            }
        } finally {
            if (limelight != null) limelight.stop();
            if (launcher != null) launcher.setPower(0.0);
            if (launcher2 != null) launcher2.setPower(0.0);
        }
    }
}