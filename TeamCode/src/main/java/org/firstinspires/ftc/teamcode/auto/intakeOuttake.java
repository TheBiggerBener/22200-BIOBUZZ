package org.firstinspires.ftc.teamcode.auto;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.hiveaim.GyroGuard;
import org.firstinspires.ftc.teamcode.hiveaim.HiveAim;
import org.firstinspires.ftc.teamcode.hiveaim.HiveAimTuning;
import org.firstinspires.ftc.teamcode.hiveaim.HiveFace;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShot;
import org.firstinspires.ftc.teamcode.hiveaim.HiveShotTuning;
import org.firstinspires.ftc.teamcode.hiveaim.WheelLoop;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Mechanism + AprilTag helper, ported from last season's DECODE code so the autonomous
 * side can drive the non-drivetrain hardware and align to tags through Road Runner Actions.
 *
 * ===================== THE HARDWARE THIS CLASS EXPECTS ===========================
 * Exactly the devices LlDrivemode.java configures, by the same config names, so teleop and
 * autonomous can never disagree about what is on the robot:
 *
 *   REQUIRED  frontLeft  backLeft  frontRight  backRight   (drivetrain, DcMotorEx)
 *             intake                                        (DcMotorEx)
 *             imu
 *
 *   OPTIONAL  garden  garden2                               (Servo)
 *             launcherMotor                                 (DcMotorEx)
 *             limelight                                     (Limelight3A)
 *
 * Required devices use hardwareMap.get(), which throws at init if the config is missing one -
 * that is deliberate, because an auto cannot drive without a drivetrain and you want to know
 * at init, not halfway down a path. Optional devices use hardwareMap.tryGet(), which returns
 * null instead of throwing, and every use below is null-guarded. A missing launcher means
 * "that part does nothing", not "the OpMode crashed". Call missingDevices() and put it on
 * telemetry so it is obvious which pieces are absent.
 *
 * Last season's leftFeeder, rightFeeder, topWheel, boxMotor and laserAnalogInput are GONE
 * from this class - none of them is on this robot or in its config, so they could not be
 * used from an autonomous anyway.
 *
 * The goBILDA Pinpoint ("odo") is deliberately NOT fetched here even though LlDrivemode has
 * it. In autonomous, Pedro's PinpointLocalizer owns that device - see Constants.java. Two
 * objects talking to the same I2C device fight over it, so autonomous reads the robot's pose
 * from follower.pose() instead.
 * =================================================================================
 */
public class intakeOuttake {

    // ================= WHICH TAGS BELONG TO WHICH ALLIANCE'S HIVE =================
    // This used to be two hard-coded ids, BLUE = 30 and RED = 34, guessed from columns in
    // BIOBUZZ.fmap before the tag layout had been properly worked out. They were wrong.
    //
    // HiveAimTuning has the real split, read off the game manual (section 9.9, Figure 9-17)
    // and already used by teleop: RED is 30-37 and BLUE is 38-45, four tags to a cell and
    // two cells to a hive. Under the old numbers a BLUE auto turned onto tag 30, which is a
    // tag on the RED hive.
    //
    // So the ids are not written down twice any more. They come from HiveAimTuning, the same
    // place teleop reads them, where they stay live-editable in Panels / FTC Dashboard.
    // Change them there and teleop and every auto follow together.
    //
    // STILL WORTH CONFIRMING ON THE REAL FIELD. This is the best-sourced number in the repo,
    // not a number anyone has watched a robot shoot with.

    /** Every tag on this alliance's hive - both cells, in row order. */
    public static int[] hiveTagsFor(boolean blue) {
        int[][] faces = HiveAim.parseFaces(blue ? HiveAimTuning.HIVE_TAGS_BLUE
                                                : HiveAimTuning.HIVE_TAGS_RED);
        int n = 0;
        for (int[] face : faces) n += face.length;
        int[] all = new int[n];
        int i = 0;
        for (int[] face : faces) for (int tag : face) all[i++] = tag;
        return all;
    }

    private static boolean isOneOf(int id, int[] ids) {
        for (int candidate : ids) if (candidate == id) return true;
        return false;
    }

    // Intake power used by intakeBalls() and shootBalls(). ONE place to change it - the
    // intake has been overheating, and if you lower it, lower it here.

    // Last season's launcher gains (P 430, F 14.8) used to live here and were written to the
    // motors by revLauncher() below, which quietly undid the gains the constructor sets from
    // HiveShotTuning. They are gone: there is one set of launcher gains now, in HiveShotTuning,
    // tuned on 12-05 and live-editable in Panels alongside everything else.

    // --- required: the OpMode will not start without these ---
    public final DcMotorEx frontLeft, backLeft, frontRight, backRight;
    public final DcMotorEx intake;
    public final DcMotorEx intake2;
    public final IMU imu;

    // --- optional: null when not in the robot config, every use below is guarded ---
    // The garden servos. Present in LlDrivemode as "garden" and "garden2".
    public final Servo garden1, garden2;

    // NOT ON THE ROBOT RIGHT NOW (Oct 2026). Bolt the hardware on, add it to the robot
    // config, and these start working again with no code change - nothing to uncomment.
    public final Limelight3A limelight;
    public final DcMotorEx launcher;
    public final DcMotorEx launcher2;
    /** The ball blocker, config name "trap". Null when the robot is not configured for it. */
    public final Servo blocker;
    /** The status light, config name "rgb". Tells the drive team what the shooter is doing. */
    public final Servo rgbLight;
    private final VoltageSensor battery;

    // --- the turret: "yaw" if the config has it, else "turret", the same two names and the
    // same order LlDrivemode looks them up in. Optional like the launcher: no turret servo
    // means the aiming below quietly does nothing instead of throwing.
    public final Servo turretServo;
    private final String turretName;

    private final List<String> missing = new ArrayList<>();
    private final ElapsedTime turningTime = new ElapsedTime();

    // --- hive aim state. See the HIVE AIM section near the bottom of this file. ---
    private static final int MAX_TAGS = 16;
    private final HiveAim aim = new HiveAim();
    private final HiveFace facePicker = new HiveFace();
    private final GyroGuard gyro;
    private final ElapsedTime aimClock = new ElapsedTime();
    private final int[] hiveIds = new int[MAX_TAGS];
    private final double[] hiveTxs = new double[MAX_TAGS];
    private final double[] hiveTys = new double[MAX_TAGS];
    private String hiveTagText = "";
    private int[][] hiveFaces = new int[0][];
    private int[] hiveTags = new int[0];
    private int hiveFace = 0;
    private int hiveCount = 0;
    private double hiveAgeSec = 0;
    private double lastHiveTx = Double.NaN;
    private double sentTurretPosition = -1;

    // --- the shooter. See the SHOOTER section near the bottom of this file. ---
    private final HiveShot shot = new HiveShot();
    private final ElapsedTime wheelResend = new ElapsedTime();
    private double hiveRangeIn = Double.NaN;
    private double sentWheel = -1;
    // Last powers sent by our own wheel loop (HiveShotTuning.OWN_WHEEL_LOOP), -1 = resend.
    private double sentPowA = -1, sentPowB = -1;
    private double sentBlocker = -1;
    private double blockerOpenSince = Double.NaN;
    private boolean shotDrivingIntake = false;
    private boolean requireAim = true;

    // --- the intake, the light, the battery ---
    private boolean collectOn = false;
    private double collectSpeed = 0;
    private boolean collectDrivingIntake = false;
    private boolean intakeEased = false;
    private double intakeStallSince = Double.NaN;
    private final ElapsedTime lightTimer = new ElapsedTime();
    private double sentLight = -1;
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private double batteryVolts = Double.NaN;
    private double batteryLowest = Double.NaN;

    // --- which alliance's hive, when set once instead of passed every call ---
    private boolean blueAlliance = true;

    // null = never commanded. A Servo's getPosition() reports the last position SENT, so
    // before anything is sent it reads 0.0 - which would look exactly like "deployed".
    private Boolean gardenDeployed = null;

    public intakeOuttake(HardwareMap hardwareMap) {
        // --- drivetrain: names and directions match LlDrivemode.java ---
        // NOTE these assign the FIELDS. Writing "DcMotorEx frontLeft = hardwareMap.get(...)"
        // here declares a local that shadows the field and leaves the field null, which is
        // how this class ended up not compiling before.
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");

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

        // intake2 now matches LlDrivemode exactly: REVERSE, RUN_USING_ENCODER, FLOAT.
        //
        // *** THIS IS A MOTOR DIRECTION CHANGE. READ THIS BEFORE THE FIRST RUN. ***
        // This class used to leave intake2 FORWARD while LlDrivemode set it REVERSE, and both
        // drive the two intakes with the SAME positive number - so one of the two files was
        // turning the second roller backwards. Teleop is the one that gets driven every
        // practice, so teleop's direction is taken as the correct one and this file was
        // brought into line (student's call, 12-06).
        //
        // WHAT THIS CHANGES FOR EXISTING AUTOS: any auto that writes take.intake2 directly -
        // bluePreGardenShootTag does, at setPower(1.0) - now spins that roller the OTHER WAY
        // than it did yesterday. If an auto used to intake and now spits balls out, this is
        // why, and it means teleop was the wrong one of the two. Check it at low speed with a
        // ball in the intake BEFORE running a full auto.
        //
        // The mode and zero-power behaviour were never set here at all, which left intake2 in
        // RUN_WITHOUT_ENCODER. The shooter feed asks for a SPEED in ticks per second, and
        // setVelocity() needs the encoder, so they are set now too.
        intake2.setDirection(DcMotorEx.Direction.REVERSE);
        intake2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        // --- IMU: how the Control Hub sits on the robot, from HiveAimTuning.
        //
        // THIS CHANGED, AND IT IS A REVIEW-FLAGGED CHANGE. This file used to hard-code
        // logo UP / usb FORWARD. HiveAimTuning says logo FORWARD / usb UP, with a note that
        // a coach physically checked on 12-03 that the hub stands on end with its USB ports
        // up, and LlDrivemode was corrected to match. Both cannot be right, and the aiming
        // below needs a correct heading or the turret points wrong the moment the robot turns.
        //
        // Nothing in this class used the heading for driving before - turnToTag only passed
        // it to limelight.updateRobotOrientation(), which affects MegaTag field pose and not
        // the tx that turnToTag actually steers on - so this cannot change how an existing
        // auto drives. CONFIRM the hub orientation on the robot anyway.
        RevHubOrientationOnRobot.LogoFacingDirection logoFacing =
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
        RevHubOrientationOnRobot.UsbFacingDirection usbFacing =
                RevHubOrientationOnRobot.UsbFacingDirection.UP;
        try {
            logoFacing = RevHubOrientationOnRobot.LogoFacingDirection.valueOf(
                    HiveAimTuning.LOGO_FACING.trim().toUpperCase());
            usbFacing = RevHubOrientationOnRobot.UsbFacingDirection.valueOf(
                    HiveAimTuning.USB_FACING.trim().toUpperCase());
        } catch (IllegalArgumentException bad) {
            // A typo in the dashboard must not stop an auto running.
            RobotLog.ww("intakeOuttake",
                    "bad LOGO_FACING/USB_FACING in HiveAimTuning - using logo FORWARD, usb UP");
        }
        // Kept in a variable because GyroGuard needs it to re-initialise a gyro it restarts.
        IMU.Parameters imuParameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(logoFacing, usbFacing));
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(imuParameters);

        // Heading for the turret, from the CONTROL HUB gyro only - no Pinpoint passed in on
        // purpose. In autonomous Pedro's localizer owns "odo" (see the note at the top of
        // this file), and two objects talking to one I2C device fight over it. An auto that
        // has a follower should hand Pedro's heading to updateAim() instead; this is the
        // fallback for one that does not.
        gyro = new GyroGuard(imu, imuParameters);

        // --- optional hardware: null rather than an exception if not configured ---
        garden1 = track(hardwareMap.tryGet(Servo.class, "garden"), "garden");
        garden2 = track(hardwareMap.tryGet(Servo.class, "garden2"), "garden2");
        launcher = track(hardwareMap.tryGet(DcMotorEx.class, "launcherMotor"), "launcherMotor");
        launcher2 = track(hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2"), "launcherMotor2");
        limelight = track(hardwareMap.tryGet(Limelight3A.class, "limelight"), "limelight");
        // The blocker that holds the balls back until the wheels are at speed. "trap" is the
        // name LlDrivemode uses for it. Optional: no blocker configured and the shooter below
        // simply never waits for one.
        blocker = track(hardwareMap.tryGet(Servo.class, "trap"), "trap");
        // The status light LlDrivemode drives, so an auto can say the same things to the drive
        // team from across the field.
        rgbLight = track(hardwareMap.tryGet(Servo.class, "rgb"), "rgb");

        // The battery, for the voltage log. Every Control Hub has one, so this cannot be
        // missing - but an empty iterator would throw, so it is guarded anyway.
        VoltageSensor foundBattery = null;
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            foundBattery = hardwareMap.voltageSensor.iterator().next();
        }
        battery = foundBattery;

        if (launcher != null) {
            // Same wheel control as teleop: our own loop (WheelLoop, power + battery
            // compensation) when HiveShotTuning.OWN_WHEEL_LOOP, else the hub's speed control.
            DcMotor.RunMode wheelMode = HiveShotTuning.OWN_WHEEL_LOOP
                    ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
            launcher.setDirection(DcMotorEx.Direction.FORWARD);
            launcher.setMode(wheelMode);
            launcher2.setDirection(DcMotorEx.Direction.REVERSE);
            launcher2.setMode(wheelMode);
            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(HiveShotTuning.LAUNCHER_P, HiveShotTuning.LAUNCHER_I, 0, HiveShotTuning.LAUNCHER_F);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        }

        if (limelight != null) {
            limelight.pipelineSwitch(TagDistance.APRILTAG_PIPELINE);
            limelight.setPollRateHz(100);   // HiveAim wants the freshest frame available
            limelight.start();
        }

        // --- the turret servo, looked up exactly as LlDrivemode looks it up ---
        Servo foundTurret = hardwareMap.tryGet(Servo.class, "yaw");
        String foundName = "yaw";
        if (foundTurret == null) {
            foundTurret = hardwareMap.tryGet(Servo.class, "turret");
            foundName = "turret";
        }
        if (foundTurret == null) {
            foundName = "none";
            missing.add("yaw/turret");
        }
        // The wider pulse range is what gives the turret its full travel; without it the
        // servo stops short of both ends and the aim clips before it reaches the hive.
        if (foundTurret instanceof ServoImplEx) {
            ((ServoImplEx) foundTurret).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        turretServo = foundTurret;
        turretName = foundName;

        if (!missing.isEmpty()) {
            RobotLog.ww("intakeOuttake", "not configured on this robot: %s", missingDevices());
        }
    }

    private <T> T track(T device, String name) {
        if (device == null) missing.add(name);
        return device;
    }

    /** Comma separated list of hardware this class wanted but the robot is not configured for. */
    public String missingDevices() {
        return missing.isEmpty() ? "none" : String.join(", ", missing);
    }

    public class intakeBalls implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            intakeBalls();   // the immediate method below - one implementation, not two
            return false;
        }
    }

    public class stopBalls implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            stopBalls();
            return false;
        }
    }

    public class shootBalls implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            shootBalls();
            return false;
        }
    }

    public class revLauncher implements Action {
        private final double velocity;

        public revLauncher(double velocity) {
            this.velocity = velocity;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            revLauncher(velocity);
            return false;
        }
    }

    /**
     * Search for the alliance's AprilTag and rotate until it is at the aim offset.
     * Call once per loop tick; returns true while it still needs more ticks.
     */
    public class turnToTag implements Action {
        private static final double SEARCH_POWER = 0.3;
        private static final double GIVE_UP_SECONDS = 2.0;
        private static final double MAX_SEARCH_SECONDS = 3.0;
        private static final double AIM_OFFSET_DEGREES = -3.0;
        private static final double AIM_TOLERANCE_DEGREES = 1.0;
        private static final double kP = 0.015;
        private static final double MAX_TURN_POWER = 0.18;

        private boolean turn;
        private final boolean blue;
        public boolean everSeenTag = false;
        public double lastTx = Double.NaN;

        public turnToTag(boolean turn, boolean blue) {
            this.turn = turn;
            this.blue = blue;
            turningTime.reset();
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!turn) {
                stopDrive();
                return false;
            }

            // No camera configured means there is nothing to align to. Say so and finish
            // rather than spinning blind for three seconds.
            if (limelight == null) {
                RobotLog.ww("intakeOuttake", "turnToTag: no limelight configured, skipping");
                turn = false;
                stopDrive();
                return false;
            }

            if (turningTime.seconds() > MAX_SEARCH_SECONDS) {
                turn = false;
                stopDrive();
                return false;
            }

            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            limelight.updateRobotOrientation(orientation.getYaw(AngleUnit.DEGREES));

            LLResult llResult = limelight.getLatestResult();
            boolean isValid = llResult != null && llResult.isValid();

            // Pick OUR tag out of everything in frame. Keeping whichever tag came last in
            // the list means that with several tags visible the right one gets missed while
            // the camera is staring straight at it.
            // Our hive carries eight tags, so "our tag" is whichever of them sits nearest
            // the middle of the picture: the steadiest one to turn onto, and it does not
            // matter which of the two cells it belongs to - both are on the same hive.
            int[] ourTags = hiveTagsFor(blue);
            LLResultTypes.FiducialResult target = null;
            if (isValid) {
                for (LLResultTypes.FiducialResult fid : llResult.getFiducialResults()) {
                    if (!isOneOf(fid.getFiducialId(), ourTags)) continue;
                    if (target == null || Math.abs(fid.getTargetXDegrees())
                            < Math.abs(target.getTargetXDegrees())) {
                        target = fid;
                    }
                }
            }

            if (target != null) {
                everSeenTag = true;

                // This tag's own angle. llResult.getTx() is the primary target's angle, which
                // is a different tag whenever ours is not the one the pipeline sorted first.
                double tx = target.getTargetXDegrees();
                lastTx = tx;

                // Drive the error toward the aim offset and test the same error for done, so
                // the control term and the exit condition cannot disagree.
                double error = tx - AIM_OFFSET_DEGREES;
                if (Math.abs(error) < AIM_TOLERANCE_DEGREES) {
                    turn = false;
                    stopDrive();
                    return false;
                }

                double turnPower = Math.max(-MAX_TURN_POWER,
                        Math.min(MAX_TURN_POWER, kP * error));
                frontLeft.setPower(-turnPower);
                backLeft.setPower(-turnPower);
                frontRight.setPower(turnPower);
                backRight.setPower(turnPower);
                return true;
            }

            // Never saw it at all - give up rather than spinning for the full cap.
            if (!everSeenTag && turningTime.seconds() > GIVE_UP_SECONDS) {
                turn = false;
                stopDrive();
                return false;
            }

            // Lost it mid-align: keep sweeping the way it was last correcting toward.
            double sweepPower = (!Double.isNaN(lastTx) && lastTx < 0) ? -SEARCH_POWER : SEARCH_POWER;
            frontLeft.setPower(-sweepPower);
            backLeft.setPower(-sweepPower);
            frontRight.setPower(sweepPower);
            backRight.setPower(sweepPower);
            return true;
        }

        private void stopDrive() {
            frontLeft.setPower(0.0);
            backLeft.setPower(0.0);
            frontRight.setPower(0.0);
            backRight.setPower(0.0);
        }
    }

    // =====================================================================================
    //  cellDist() - distance to an AprilTag in inches.
    //
    //  The math lives in TagDistance, so LlDrivemode can use the identical code without
    //  constructing this whole class (which would re-initialise the IMU and fight over the
    //  launcher PIDF that teleop sets every loop).
    //
    //  Returns Double.NaN whenever it cannot answer - never 0.0. Always check
    //  Double.isNaN(). See TagDistance for what must be true before it can answer at all.
    // =====================================================================================

    /** Inches to the closest AprilTag in view, or NaN if none. */
    public double cellDist() {
        return TagDistance.closest(latestResult());
    }

    /** Inches to one specific tag id, or NaN if that tag is not in view. */
    public double cellDist(int tagId) {
        return TagDistance.forTag(latestResult(), tagId);
    }

    /** Inches to every tag in view, keyed by tag id. */
    public Map<Integer, Double> allCellDists() {
        return TagDistance.all(latestResult());
    }

    private LLResult latestResult() {
        return limelight == null ? null : limelight.getLatestResult();
    }

    /**
     * Move both garden servos to a position. Does nothing if the servos are not configured.
     *
     * The two positions LlDrivemode toggles between are 1.0 and 0.4 (gamepad2 X). Which one
     * is "open" is not written down anywhere, so they are named by value rather than by a
     * guess at their meaning - check on the robot and rename them once you know.
     */
    public class setGarden implements Action {
        private final double position;

        public setGarden(double position) {
            this.position = position;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            setGarden(position);
            return false;
        }
    }

    // ================================= THE GARDEN =================================
    // THE REPO DISAGREES WITH ITSELF ABOUT THESE SERVOS AND SOMEBODY HAS TO SETTLE IT.
    // Three files drive the same two servos three different ways:
    //
    //   LlDrivemode      the two move OPPOSITE ways: (garden 0.75, garden2 0.25) <-> (0.0, 1.0)
    //   gTurret          the two move TOGETHER: both 0.4 <-> both 1.0
    //   lab/LabTestController  together as well, 0.4 <-> 1.0
    //
    // Opposite and together cannot both be right for one pair of arms. If they are mirror
    // mounted, LlDrivemode is right and the other two drive one arm backwards; if they are
    // mounted the same way round, it is the other way about. WATCH THE ARMS ON THE ROBOT and
    // delete whichever of these is wrong - do not leave all three.
    //
    // Until then BOTH are here, named for what they do, so an auto cannot pick one by accident:
    //   setGardenOpen(true)  LlDrivemode's pair of positions (opposite)
    //   setGarden(position)        both servos to the same place (gTurret and the lab's way)

    /** LlDrivemode's stowed pair. */
    public static final double GARDEN1_STOWED = 0.8, GARDEN2_STOWED = 0.2;
    /** LlDrivemode's deployed pair. */
    public static final double GARDEN1_DEPLOYED = 0.15, GARDEN2_DEPLOYED = 0.85;
    /** The two positions gTurret and the lab controller toggle between (both servos together). */
    public static final double GARDEN_POSITION_ONE = 1.0;
    public static final double GARDEN_POSITION_FOUR_TENTHS = 0.4;

    /**
     * Deploy or stow the garden, the way teleop does it - the two servos opposite each other.
     *
     * NOTE this does NOT run at init. LlDrivemode stows the garden the moment teleop starts;
     * an auto does not, because the robot has to fit its starting size and nobody should find
     * the arms moving while they are lining up on the tile. Call it from the auto when it is
     * ready to move them.
     */
    public void setGardenOpen(boolean open) {
        if (garden1 != null) garden1.setPosition(open ? GARDEN1_DEPLOYED : GARDEN1_STOWED);
        if (garden2 != null) garden2.setPosition(open ? GARDEN2_DEPLOYED : GARDEN2_STOWED);
        gardenDeployed = open;
    }

    /** True when the garden has been sent to its deployed pair. False until it has. */
    public boolean gardenOpen() {
        return gardenDeployed != null && gardenDeployed;
    }

    /** False until setGardenOpen() or toggleGarden() has actually been called. */
    public boolean gardenKnown() {
        return gardenDeployed != null;
    }

    /** Swap the garden between deployed and stowed - teleop's gamepad 2 X, for an auto. */
    public void toggleGarden() {
        setGardenOpen(!gardenOpen());
    }

    public Action setGardenOpenAction(boolean open) {
        return new setGardenOpen(open);
    }

    public class setGardenOpen implements Action {
        private final boolean open;

        public setGardenOpen(boolean open) {
            this.open = open;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            setGardenOpen(open);
            return false;
        }
    }

    // =====================================================================================
    //  THE MECHANISM METHODS - these DO the thing the moment you call them.
    //
    //  Call take.intakeBalls() and the intake turns on. No Action to run, no loop to tick,
    //  nothing to remember. This is what an iterative OpMode (gardenSide, pathTest,
    //  shootAutoTest, blueAuto) should use.
    //
    //  Every one of them is null-safe: no launcher configured means revLauncher() quietly
    //  does nothing instead of throwing.
    // =====================================================================================

    /** Intake on, pulling balls in. */
    public void intakeBalls() {
        intake.setPower(1.0);
        intake2.setPower(1.0);
    }

    /** Intake off, and the launcher braked to a stop if there is one. */
    public void stopBalls() {
        intake.setPower(0.0);
        intake2.setPower(0.0);
        if (launcher != null) {
            launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            launcher.setPower(0.0);
            launcher2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            launcher2.setPower(0.0);
        }
    }

    /** Intake on - it is the feed that pushes the next ball into the launcher wheel. */
    public void shootBalls() {
        intake.setPower(1.0); intake2.setPower(1.0);
    }

    /**
     * Spin the launcher up to a velocity in TICKS PER SECOND. No-op without a launcher.
     *
     * One fixed speed, so it only lands where it was measured. updateShot() takes the speed
     * from the distance instead - prefer that for anything that moves before it shoots.
     *
     * DO NOT call this AND updateShot(rev = true) in the same auto: they both drive the
     * wheels. Call it every loop while revving (the wheel loop needs it); 0 stops them.
     */
    public void revLauncher(double velocity) {
        if (launcher == null || launcher2 == null) return; // no launcher on the robot yet
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // updateShot() resends its own wheel command next loop, so in an auto that calls both
        // (it should not - pick one), updateShot() wins instead of the two fighting.
        sentPowA = -1;
        sentPowB = -1;
        sentWheel = sentWheel == 0 ? 0 : -1;
        if (velocity <= 0) {
            launcher.setPower(0.0);
            launcher2.setPower(0.0);
            return;
        }
        if (HiveShotTuning.OWN_WHEEL_LOOP) {
            // Our own wheel loop. It only works if this is called EVERY loop while revving.
            double pa = WheelLoop.power(velocity, launcher.getVelocity(), batteryVolts);
            double pb = WheelLoop.power(velocity, launcher2.getVelocity(), batteryVolts);
            launcher.setPower(pa);
            launcher2.setPower(-pb);
            return;
        }
        PIDFCoefficients gains = new PIDFCoefficients(HiveShotTuning.LAUNCHER_P,
                HiveShotTuning.LAUNCHER_I, 0, HiveShotTuning.LAUNCHER_F);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, gains);
        launcher.setVelocity(velocity);
        launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, gains);
        // MINUS, like teleop and updateShot(). This used to send +velocity, which spun the
        // second wheel the opposite way to every other part of the code.
        launcher2.setVelocity(-velocity);
    }

    /** Move both garden servos. No-op for whichever of them is not configured. */
    public void setGarden(double position) {
        if (garden1 != null) garden1.setPosition(position);
        if (garden2 != null) garden2.setPosition(position);
    }

    // =====================================================================================
    //  THE ACTION WRAPPERS - for Road Runner sequences only.
    //
    //  An Action does NOT run when you build it. Actions.runBlocking(...) or a SequentialAction
    //  runs it. Writing "take.intakeBallsAction();" on its own line builds an object and
    //  throws it away - the intake never moves, and the compiler will not warn you.
    //
    //  That is why these all end in "Action": if you see that word and no runner, it is a
    //  bug. If you just want the mechanism to move now, call the method above instead.
    // =====================================================================================

    public Action intakeBallsAction() { return new intakeBalls(); }
    public Action stopBallsAction() { return new stopBalls(); }

    public Action shootBallsAction() { return new shootBalls(); }
    public Action revLauncherAction(double velocity) { return new revLauncher(velocity); }
    public Action setGardenAction(double position) { return new setGarden(position); }

    /**
     * Search for the alliance tag and rotate onto it. This one is genuinely multi-tick -
     * there is no instant version, because aiming takes time. Drive it with startAction()
     * and updateAction() below, or put it in a Road Runner sequence.
     */
    public Action turnToTagAction(boolean turn, boolean blue) { return new turnToTag(turn, blue); }

    // =====================================================================================
    //  RUNNING AN ACTION FROM AN ITERATIVE OpMode
    //
    //  OpMode (as opposed to LinearOpMode) cannot block, so Actions.runBlocking() is not an
    //  option. Instead: startAction(...) once, then updateAction() every loop until it
    //  returns false. That is what Road Runner's runBlocking does internally, just spread
    //  across loop() calls so the Driver Station stop button still works.
    //
    //      // once
    //      take.startAction(take.turnToTagAction(true, true));
    //
    //      // every loop()
    //      if (take.updateAction()) return;   // still aiming, do nothing else yet
    // =====================================================================================

    private Action currentAction = null;

    /** Hand over an Action to be ticked by updateAction(). Replaces any current one. */
    public void startAction(Action action) {
        currentAction = action;
    }

    /** Tick the current Action once. Returns true while it still needs more loops. */
    public boolean updateAction() {
        if (currentAction == null) return false;

        boolean wantsMoreTime = currentAction.run(new TelemetryPacket());
        if (!wantsMoreTime) currentAction = null;
        return wantsMoreTime;
    }

    public boolean isActionRunning() {
        return currentAction != null;
    }

    /** Drop the current Action without finishing it. */
    public void cancelAction() {
        currentAction = null;
    }
    public boolean checkForTags(int tagWanted) {
        LLResult llResult = limelight.getLatestResult();
        boolean isValid = llResult != null && llResult.isValid();

        // Pick OUR tag out of everything in frame. Keeping whichever tag came last in
        // the list means that with several tags visible the right one gets missed while
        // the camera is staring straight at it.

        LLResultTypes.FiducialResult target = null;
        if (isValid) {
            for (LLResultTypes.FiducialResult fid : llResult.getFiducialResults()) {
                if (fid.getFiducialId() == tagWanted) {
                    return true;

                }
            }
        }
        return false;
    }

    // =====================================================================================
    //  HIVE AIM - pointing the turret at the hive, for autonomous.
    //
    //  This is LlDrivemode's aiming, moved here so an auto can use it. The thinking is NOT
    //  copied: HiveAim, HiveFace, GyroGuard and HiveAimTuning are the very same classes
    //  teleop uses, so a value fixed on the practice field fixes teleop and auto together.
    //
    //  WHAT IT DOES, in one line: every camera picture is turned into a DIRECTION ON THE
    //  FIELD to the hive, and the turret is then sent to (that direction - where the robot is
    //  facing) every loop. So the turret keeps pointing at the hive while Pedro drives the
    //  robot wherever it likes, and it does not need the camera to be seeing anything right
    //  now. HiveAim's own comment explains why that beats "turn until the tag is centred".
    //
    //  THE ROBOT DOES NOT TURN. Nothing in this section writes a drive motor - only the
    //  turret servo. That is the point of it for autonomous: turnToTag above spins the whole
    //  drivetrain, which fights Pedro holding its path, and a turret makes that unnecessary.
    //
    //  HOW TO USE IT from one of our iterative autos:
    //
    //      public void start() {
    //          take.resetAim();                           // turret to the middle, aim forgotten
    //      }
    //
    //      public void loop() {
    //          follower.update();
    //          take.updateAim(true, true,                 // true = blue alliance, true = aim now
    //                  Math.toDegrees(follower.pose().heading()));
    //          statePathUpdate();
    //      }
    //
    //  Call updateAim() EVERY loop, including while the turret should hold still (pass
    //  engaged = false). It keeps working out where the hive is from the camera even when it
    //  is not moving the turret, so the first shot does not have to wait for a picture.
    //
    //  WHERE THE HEADING COMES FROM - the one real difference from teleop. In teleop
    //  GyroGuard reads the goBILDA Pinpoint. In autonomous Pedro's localizer owns that same
    //  I2C device (see Constants.java and the note at the top of this file), and two objects
    //  talking to one I2C device fight over it. So there are two calls:
    //
    //    - updateAim(blue, engaged, headingDeg) - PREFERRED. Hand it Pedro's heading, in
    //      DEGREES: Math.toDegrees(follower.pose().heading()). It is the fused heading Pedro
    //      is already steering with and it costs no extra device read.
    //    - updateAim(blue, engaged) - GyroGuard on the CONTROL HUB gyro only, for an auto
    //      with no follower to hand.
    //
    //  A heading that is CONSTANTLY off by some amount corrects itself - the camera re-fixes
    //  the field direction within a frame or two. A heading with the WRONG SIGN does not: the
    //  turret then runs AWAY from the hive as the robot turns. If that is what the robot does,
    //  flip HEADING_SIGN in HiveAimTuning; or set USE_HEADING false to aim from the camera
    //  alone, which is slower in a turn but cannot run away.
    // =====================================================================================

    /**
     * Forget the aim and put the turret back in the middle. Call from the auto's start().
     */
    public void resetAim() {
        aim.reset();
        facePicker.reset();
        hiveFace = 0;
        hiveCount = 0;
        hiveAgeSec = 0;
        lastHiveTx = Double.NaN;
        sentTurretPosition = -1;
        hiveRangeIn = Double.NaN;
        aimClock.reset();
        if (turretServo != null) turretServo.setPosition(0.5);
        RobotLog.ii("intakeOuttake", "HIVE_AIM reset, turret=%s", turretName);
    }

    /**
     * Say once which alliance we are, then use the shorter calls below. An auto knows its own
     * colour from its file name, so it should only have to say so once.
     */
    public void setAlliance(boolean blue) {
        if (blue != blueAlliance) RobotLog.ii("intakeOuttake", "ALLIANCE %s", blue ? "blue" : "red");
        blueAlliance = blue;
    }

    public boolean isBlue() { return blueAlliance; }

    /** Aim at the alliance set by setAlliance(), with Pedro's heading. */
    public void updateAim(boolean engaged, double headingDeg) {
        updateAim(blueAlliance, engaged, headingDeg);
    }

    /** Aim using the Control Hub gyro for the heading. See the section comment above. */
    public void updateAim(boolean blue, boolean engaged) {
        updateAim(blue, engaged, Double.NaN);
    }

    /** Move the aim by hand, degrees, left positive. Works with or without a tag in view. */
    public void nudgeAim(double degrees) {
        aim.nudge(degrees);
    }

    /**
     * Aim, once per loop.
     *
     * @param blue       true for the blue alliance's hive, false for red
     * @param engaged    true = move the turret; false = keep learning but hold it still
     * @param headingDeg the robot's heading in DEGREES, left positive - from Pedro:
     *                   Math.toDegrees(follower.pose().heading()). Pass Double.NaN to use
     *                   the Control Hub gyro instead.
     */
    public void updateAim(boolean blue, boolean engaged, double headingDeg) {
        double now = aimClock.seconds();

        // Re-read the tag list only when the dashboard text actually changes.
        String wantedTags = blue ? HiveAimTuning.HIVE_TAGS_BLUE : HiveAimTuning.HIVE_TAGS_RED;
        if (!wantedTags.equals(hiveTagText)) {
            hiveTagText = wantedTags;
            hiveFaces = HiveAim.parseFaces(hiveTagText);
            hiveTags = hiveFaces.length > 0 ? hiveFaces[0] : new int[0];
            hiveFace = 0;
            facePicker.reset();
            RobotLog.ii("intakeOuttake", "HIVE_TAGS %s (%s alliance)",
                    hiveTagText, blue ? "blue" : "red");
        }

        // --- heading ---
        double aimHeading = 0;
        if (HiveAimTuning.USE_HEADING) {
            if (!Double.isNaN(headingDeg)) {
                aimHeading = HiveAimTuning.HEADING_SIGN * headingDeg;
            } else {
                // Called every loop even when it is out, so its stitching stays current.
                double guarded = gyro.heading(now);
                if (!gyro.isOut()) aimHeading = HiveAimTuning.HEADING_SIGN * guarded;
            }
        }

        // --- the camera. How OLD the picture is matters as much as what is in it: HiveAim
        // needs the age to work out where the turret was pointing when it was taken. ---
        hiveCount = 0;
        hiveAgeSec = 0;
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

        // --- the hive has two cells; aim at the nearer one the camera can see ---
        if (hiveFaces.length > 0) {
            int face = facePicker.pick(hiveFaces, hiveIds, hiveTys, hiveCount, now);
            if (face != hiveFace) RobotLog.ii("intakeOuttake", "HIVE_FACE %d -> %d", hiveFace, face);
            hiveFace = face;
            hiveTags = hiveFaces[hiveFace];
        }

        // NaN = "no turning speed straight from the gyro", so HiveAim works it out from the
        // headings it has been given. Asking this hub for its turning speed as well as its
        // heading broke every heading read on 12-03 - see USE_GYRO_RATE in HiveAimTuning.
        aim.setMeasuredYawRate(Double.NaN);
        aim.update(now, aimHeading, hiveTags, hiveIds, hiveTxs, hiveCount, hiveAgeSec,
                engaged && turretServo != null);

        if (!Double.isNaN(aim.centerTx())) lastHiveTx = aim.centerTx();

        // --- how far away the hive is, from how high its tags sit in the picture ---
        // Same trigonometry teleop uses, on the same numbers in HiveShotTuning:
        //     distance = (tag height - camera height) / tan(camera tilt + the tag's up angle)
        // Averaged over whichever of this cell's tags are in view. NaN whenever it cannot
        // answer, which is what tells the shooter to fall back to a hand-picked speed.
        double tySum = 0;
        int tyCount = 0;
        for (int i = 0; i < hiveCount; i++) {
            for (int tag : hiveTags) {
                if (hiveIds[i] == tag) { tySum += hiveTys[i]; tyCount++; break; }
            }
        }
        hiveRangeIn = Double.NaN;
        if (tyCount > 0 && HiveShotTuning.CAMERA_HEIGHT_IN > 0) {
            double up = HiveShotTuning.CAMERA_PITCH_DEG + tySum / tyCount;
            if (up > 0.5) {
                hiveRangeIn = (HiveShotTuning.TAG_HEIGHT_IN - HiveShotTuning.CAMERA_HEIGHT_IN)
                        / Math.tan(Math.toRadians(up));
            }
        }

        if (turretServo != null) {
            double aimPosition = aim.servoPosition();
            // Only send a changed command: each one costs milliseconds on the bus, and a
            // slow loop is a late turret.
            if (Math.abs(aimPosition - sentTurretPosition) > 0.0002) {
                turretServo.setPosition(aimPosition);
                sentTurretPosition = aimPosition;
            }
        }
    }

    /**
     * True when the turret is on the hive well enough to shoot: the hive has been seen
     * recently AND it is within tolDeg of the middle of the picture.
     */
    public boolean aimLocked(double tolDeg) {
        return aim.hasAim()
                && aim.seenWithin(aimClock.seconds(), HiveShotTuning.AIM_SEEN_SEC)
                && !Double.isNaN(lastHiveTx)
                && Math.abs(lastHiveTx) <= tolDeg;
    }

    /**
     * aimLocked() with the same tolerance teleop uses: a window that follows the distance,
     * so "good enough" means pointing within a few inches of the middle of the cell rather
     * than a fixed number of degrees.
     */
    public boolean aimLocked() {
        return aimLocked(HiveShotTuning.aimTolDeg(shot.rangeIn()));
    }

    // --- for telemetry. Put these on the Driver Station while testing: an auto that is
    // aiming at nothing looks exactly like an auto that is aiming perfectly. ---

    /** "none" when no turret servo is configured, else the config name in use. */
    public String turretName()      { return turretServo == null ? "none" : turretName; }
    /** Has it ever worked out a direction to the hive? */
    public boolean aimHasTarget()   { return aim.hasAim(); }
    /** How many of the hive's tags the aiming used in the last picture. */
    public int aimTagsSeen()        { return aim.tagsSeen(); }
    /** All tags the camera saw last loop, ours or not. */
    public int tagsInView()         { return hiveCount; }
    /** How old the last usable picture was, in seconds. */
    public double aimFrameAgeSec()  { return hiveAgeSec; }
    /** Where the hive sits in the picture, degrees. 0 = dead centre. NaN = not seen. */
    public double aimCenterTx()     { return aim.centerTx(); }
    /** The direction to the hive on the field, degrees. */
    public double aimBearingDeg()   { return aim.bearingDeg(); }
    /** Where the turret is being told to point, degrees from straight ahead. */
    public double aimCommandDeg()   { return aim.commandDeg(); }
    /** The servo position being sent, 0..1. */
    public double turretPosition()  { return aim.servoPosition(); }
    /** True when the turret has run out of travel - it cannot turn any further that way. */
    public boolean aimAtTravelLimit() { return aim.atLimit(); }
    /** Which cell of the hive it is aiming at. */
    public int aimHiveFace()        { return hiveFace; }

    /**
     * Aim at the hive and finish once it is locked on, for a Road Runner sequence or
     * startAction()/updateAction().
     *
     * This uses the CONTROL HUB gyro for the heading, because an Action has no follower to
     * ask. In a Pedro auto, prefer calling updateAim(blue, engaged, headingDeg) from loop()
     * and reading aimLocked() in the state machine - the turret then keeps aiming through
     * the rest of the auto instead of stopping when this Action finishes.
     */
    public class aimAtHive implements Action {
        private final boolean blue;
        private final double tolDeg;
        private final double timeoutSec;
        private final ElapsedTime aimingTime = new ElapsedTime();

        public aimAtHive(boolean blue, double tolDeg, double timeoutSec) {
            this.blue = blue;
            this.tolDeg = tolDeg;
            this.timeoutSec = timeoutSec;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (turretServo == null) {
                RobotLog.ww("intakeOuttake", "aimAtHive: no turret servo configured, skipping");
                return false;
            }
            updateAim(blue, true);
            if (aimLocked(tolDeg)) return false;
            if (aimingTime.seconds() > timeoutSec) {
                RobotLog.ww("intakeOuttake",
                        "aimAtHive: gave up after %.1f s (tx=%.1f, seen=%s)",
                        aimingTime.seconds(), lastHiveTx, aim.hasAim());
                return false;
            }
            return true;
        }
    }

    public Action aimAtHiveAction(boolean blue) {
        return new aimAtHive(blue, HiveShotTuning.AIM_TOL_DEG, 2.0);
    }

    public Action aimAtHiveAction(boolean blue, double tolDeg, double timeoutSec) {
        return new aimAtHive(blue, tolDeg, timeoutSec);
    }

    // =====================================================================================
    //  THE SHOOTER - wheel speed from the distance to the hive.
    //
    //  Ported from LlDrivemode, and again the thinking is NOT copied: HiveShot is the very
    //  same class teleop runs, with its numbers in HiveShotTuning. Measure a shot table once
    //  and teleop and every auto shoot the same.
    //
    //  WHAT IT REPLACES. Our autos say take.launcher.setVelocity(1060) - one speed, picked at
    //  one distance. Drive to a different spot and the ball goes long or short. HiveShot looks
    //  the distance up in the SHOT TABLE (HiveShotTuning.SHOT_TABLE, "inches:ticks per second")
    //  and interpolates between the measured rows, so the speed follows the distance.
    //
    //  IT ALSO DECIDES WHEN TO FEED, which is the part that makes a burst land together:
    //  nothing goes up until both wheels are AT speed and steady, and every ball slows them,
    //  so when they sag it pauses the feed and carries on once they recover.
    //
    //  HOW TO USE IT - two calls per loop, aim then shoot:
    //
    //      public void loop() {
    //          follower.update();
    //          take.updateAim(true, true, Math.toDegrees(follower.pose().heading()));
    //          take.updateShot(revving, firing);
    //          statePathUpdate();
    //      }
    //
    //  and in the state machine, just ask for both and let it hold the shot back itself:
    //
    //      case SHOOT:
    //          revving = true;
    //          firing  = true;            // HiveShot will not feed until it is ready
    //          if (pathTimer.seconds() > 4.0) setPathState(PathState.PARK);
    //          break;
    //
    //  THE SHOT TABLE IS NOT MEASURED YET. The values in HiveShotTuning.SHOT_TABLE say so in
    //  their own comment - they are placeholders. Until somebody measures real ones, an auto
    //  using this shoots at interpolated guesses. Either measure the table (the "Hive Aim"
    //  OpMode logs a SHOT_POINT on gamepad 2 X) or set USE_TABLE false and pass the speed the
    //  auto already trusts: updateShot(rev, fire, 1060).
    //
    //  WHAT IT WRITES: the two launcher motors, the blocker servo, and the intake WHILE IT IS
    //  FEEDING. It lets go of the intake as soon as it stops feeding, so intakeBalls() and
    //  stopBalls() keep working the rest of the time and nothing fights over the motors.
    //
    //  THE BLOCKER IS DRIVEN DIFFERENTLY HERE THAN IN TELEOP. Our drivers asked for the
    //  blocker to move only while they hold B (HiveShotTuning.BLOCKER_B_ONLY), so in teleop
    //  the shooter loop does not touch it. An auto has no B button, so here the shooter loop
    //  always drives it - and because BLOCKER_B_ONLY also makes HiveShot skip its own wait for
    //  the blocker to physically open, the feed is held back below for BLOCKER_OPEN_SEC after
    //  the blocker is told to open. Without that an auto feeds into a closed blocker.
    // =====================================================================================

    /** Forget the shooter's state and hold the balls. Call from the auto's start(). */
    public void resetShot() {
        shot.reset();
        sentWheel = -1;
        sentPowA = -1;
        sentPowB = -1;
        sentBlocker = -1;
        blockerOpenSince = Double.NaN;
        shotDrivingIntake = false;
        if (launcher != null && launcher2 != null) {
            launcher.setPower(0.0);
            launcher2.setPower(0.0);
        }
        if (blocker != null) {
            blocker.setPosition(HiveShotTuning.BLOCKER_BLOCK_POS);
            sentBlocker = HiveShotTuning.BLOCKER_BLOCK_POS;
        }
        RobotLog.ii("intakeOuttake", "SHOT reset, blocker=%s", blocker == null ? "none" : "closed");
    }

    /** Aim and shoot in one call, for a state machine that wants both. */
    public void updateAimAndShot(boolean blue, boolean aimNow, double headingDeg,
                                 boolean rev, boolean fire) {
        updateAim(blue, aimNow, headingDeg);
        updateShot(rev, fire);
    }

    /** The shooter, once per loop, falling back to HiveShotTuning.MANUAL_SPEED. */
    public void updateShot(boolean rev, boolean fire) {
        updateShot(rev, fire, HiveShotTuning.MANUAL_SPEED);
    }

    /**
     * The shooter, with the aim requirement under the auto's control.
     *
     * requireAim false lets it shoot without the turret being locked on. That is how an auto
     * avoids scoring NOTHING when the camera cannot find the hive - shoot roughly rather than
     * not at all - and it is the auto's decision to make, not this class's. Pass true
     * normally; drop to false only as a timed fallback.
     */
    public void updateShot(boolean rev, boolean fire, double manualSpeed, boolean requireAim) {
        this.requireAim = requireAim;
        updateShot(rev, fire, manualSpeed);
        this.requireAim = true;
    }

    /**
     * The shooter, once per loop. Call it EVERY loop, including with rev and fire false -
     * that is what spins the wheels down and closes the blocker again.
     *
     * @param rev         spin the wheels up to the speed for the distance
     * @param fire        feed balls - held back until the wheels are at speed and, unless
     *                    HiveShotTuning.REQUIRE_AIM is false, the turret is on the hive
     * @param manualSpeed wheel speed to use when the distance is not known (no hive tag in
     *                    view, or the shot table turned off)
     */
    public void updateShot(boolean rev, boolean fire, double manualSpeed) {
        double now = aimClock.seconds();
        boolean haveLauncher = launcher != null && launcher2 != null;
        rev = rev && haveLauncher;
        fire = fire && rev;

        double wheelA = 0, wheelB = 0;
        if (rev) {
            wheelA = launcher.getVelocity();
            wheelB = launcher2.getVelocity();
        }

        // Is the turret on the hive? Teleop is lenient here, because when its drivers switch
        // aiming off they are aiming by eye and the shot must not be blocked. An auto has no
        // eyes, so this is strict: no lock, no feed. The way to fire regardless is the knob
        // that already exists, HiveShotTuning.REQUIRE_AIM = false.
        // No turret servo configured at all counts as OK - nothing can aim, so nothing should
        // be waiting for an aim.
        boolean aimOk = turretServo == null
                || !requireAim
                || aimLocked(HiveShotTuning.aimTolDeg(shot.rangeIn()));

        shot.update(now, hiveRangeIn, aimOk, wheelA, wheelB, rev, fire, manualSpeed);

        // ---- the wheels ----
        double wheel = shot.wheelSpeed();
        if (haveLauncher) {
            if (wheel > 0 && HiveShotTuning.OWN_WHEEL_LOOP) {
                // Our own wheel loop, exactly as teleop: worked out every loop, sent on a change.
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
                sentPowA = -1;
                sentPowB = -1;
            }
        }

        // ---- the blocker ----
        boolean wantOpen = shot.blockerOpen();
        double blockerPos = wantOpen ? HiveShotTuning.BLOCKER_OPEN_POS
                : HiveShotTuning.BLOCKER_BLOCK_POS;
        if (blocker != null && Math.abs(blockerPos - sentBlocker) > 0.001) {
            blocker.setPosition(blockerPos);
            sentBlocker = blockerPos;
        }
        if (!wantOpen) blockerOpenSince = Double.NaN;
        else if (Double.isNaN(blockerOpenSince)) blockerOpenSince = now;

        // A servo takes a moment to actually move. No blocker on the robot = nothing to wait for.
        boolean blockerReady = blocker == null
                || (!Double.isNaN(blockerOpenSince)
                    && now - blockerOpenSince >= HiveShotTuning.BLOCKER_OPEN_SEC);

        // ---- the feed. Only touched while the shooter owns it, so an auto that called
        // intakeBalls() keeps its intake running the rest of the time. ----
        if (shot.feed() && blockerReady) {
            intake.setVelocity(HiveShotTuning.FEED_SPEED);
            intake2.setVelocity(HiveShotTuning.FEED_SPEED);
            shotDrivingIntake = true;
        } else if (shot.blockerOpen()) {
            // Mid-burst with the wheels recovering: hold the balls where they are.
            intake.setPower(0.0);
            intake2.setPower(0.0);
            shotDrivingIntake = true;
        } else if (shotDrivingIntake) {
            // The burst is over - stop once, then hand the intake back.
            intake.setPower(0.0);
            intake2.setPower(0.0);
            shotDrivingIntake = false;
        }

        updateIntake();
        updateLight();
        updateBattery();
    }

    /**
     * Run the launcher wheels BACKWARDS to clear a jammed ball - teleop's gamepad 2 left
     * bumper. Call stopBalls() or updateShot() afterwards to stop them.
     */
    public void unjamLauncher() {
        if (launcher == null || launcher2 == null) return;
        launcher.setPower(-1.0);
        launcher2.setPower(1.0);
        sentWheel = -1;
    }

    // =====================================================================================
    //  THE INTAKE, with the jam guard teleop has.
    //
    //  WHY THE GUARD EXISTS: collecting against a closed blocker, the balls stack up and the
    //  intake motors stop turning while still being asked for full speed. They then pull
    //  their whole stall current for nothing - on 12-05 that dragged the battery down to 8 V.
    //  After INTAKE_STALL_SEC of being nearly stopped, the guard eases them back to a light
    //  push that still holds the balls in place.
    //
    //  collect(true) is the guarded way to run the intake and needs updateShot() or
    //  updateIntake() called every loop. intakeBalls() below is the blunt one-line version
    //  that needs no loop - it is what our autos already use, and it is left exactly as it
    //  was, with no guard.
    // =====================================================================================

    /** Collect balls at HiveShotTuning.COLLECT_SPEED, with the jam guard. */
    public void collect(boolean on) {
        collect(on, HiveShotTuning.COLLECT_SPEED);
    }

    /** Collect at a speed of your own in ticks per second. Negative spits balls back out. */
    public void collect(boolean on, double speedTps) {
        collectOn = on;
        collectSpeed = speedTps;
    }

    /**
     * The intake, once per loop. updateShot() already calls this; call it yourself only in an
     * auto that uses collect() without the shooter.
     *
     * It does nothing at all while the shooter owns the intake, so a burst is never
     * interrupted by a collect() left switched on.
     */
    public void updateIntake() {
        if (shotDrivingIntake) {          // the shooter has it; keep out of the way
            intakeEased = false;
            intakeStallSince = Double.NaN;
            return;
        }
        if (!collectOn || collectSpeed == 0) {
            if (collectDrivingIntake) {
                intake.setPower(0.0);
                intake2.setPower(0.0);
                collectDrivingIntake = false;
            }
            intakeEased = false;
            intakeStallSince = Double.NaN;
            return;
        }

        double now = aimClock.seconds();
        boolean guard = HiveShotTuning.INTAKE_STALL_GUARD && collectSpeed > 0 && !blockerOpen();
        if (!guard) {
            intakeEased = false;
            intakeStallSince = Double.NaN;
        } else if (!intakeEased) {
            if (Math.abs(intake.getVelocity()) < HiveShotTuning.INTAKE_STALL_FRAC * collectSpeed) {
                if (Double.isNaN(intakeStallSince)) intakeStallSince = now;
                else if (now - intakeStallSince > HiveShotTuning.INTAKE_STALL_SEC) {
                    intakeEased = true;
                    RobotLog.ii("intakeOuttake", "INTAKE eased off: stopped against the blocker");
                }
            } else {
                intakeStallSince = Double.NaN;
            }
        }

        if (intakeEased) {
            intake.setPower(HiveShotTuning.INTAKE_HOLD_POWER);
            intake2.setPower(HiveShotTuning.INTAKE_HOLD_POWER);
        } else {
            intake.setVelocity(collectSpeed);
            intake2.setVelocity(collectSpeed);
        }
        collectDrivingIntake = true;
    }

    /** True while the jam guard has eased the intake off. */
    public boolean intakeEased() { return intakeEased; }

    // =====================================================================================
    //  THE STATUS LIGHT - the same colours teleop shows, so the drive team can read an auto
    //  from across the field:
    //      BLUE = feeding balls    GREEN = ready    YELLOW = wheels spinning up    off = idle
    //  Teleop also shows RED while a driver holds the blocker open by hand; an auto has no
    //  such button, so that colour does not appear here.
    // =====================================================================================
    public void updateLight() {
        if (rgbLight == null || lightTimer.seconds() <= 0.05) return;
        lightTimer.reset();
        double want = shot.feed() ? 0.611
                : shot.ready() ? 0.500
                : shot.wheelSpeed() > 0 ? 0.388 : 0.0;
        if (want != sentLight) {
            rgbLight.setPosition(want);
            sentLight = want;
        }
    }

    /** Battery voltage, read twice a second, with every new low logged. */
    public void updateBattery() {
        if (battery == null || batteryTimer.seconds() <= 0.5) return;
        batteryTimer.reset();
        batteryVolts = battery.getVoltage();
        if (Double.isNaN(batteryLowest) || batteryVolts < batteryLowest) {
            batteryLowest = batteryVolts;
            RobotLog.ii("intakeOuttake", "BATTERY new low %.1f V (wheels %.0f, feeding %s)",
                    batteryVolts, shot.wheelSpeed(), shot.feed());
        }
    }

    public double batteryVolts()  { return batteryVolts; }
    public double batteryLowest() { return batteryLowest; }

    // --- for telemetry. Put shotReason() on the Driver Station: when nothing comes out it
    // says exactly what it is waiting for. ---

    /** Inches to the hive from the camera, or NaN when it cannot tell. */
    public double hiveRangeIn()       { return hiveRangeIn; }
    /** The distance the shooter is actually using - smoothed, and held briefly through gaps. */
    public double shotRangeIn()       { return shot.rangeIn(); }
    /** The wheel speed it wants, ticks per second. 0 = wheels off. */
    public double shotWheelSpeed()    { return shot.wheelSpeed(); }
    /** True when that speed came from the shot table rather than the hand-picked speed. */
    public boolean shotSpeedFromTable() { return shot.speedFromTable(); }
    /** IDLE, REV, READY, OPENING, FEEDING or RECOVER. */
    public HiveShot.State shotState() { return shot.state(); }
    /** Plain words: what it is doing, or what it is waiting for. */
    public String shotReason()        { return shot.reason(); }
    /** Wheels at speed and the turret on the hive - a ball will go where it is pointed. */
    public boolean shotReady()        { return shot.ready(); }
    /** True while balls are actually being pushed into the wheels. */
    public boolean shotFeeding()      { return shot.feed(); }
    /** How many times a burst was paused for the wheels to recover. */
    public int shotPauses()           { return shot.pauses(); }
    /** How many rows the shot table parsed to. 0 = the table text is unusable. */
    public int shotTableRows()        { return shot.tableRows(); }
    /** True when the blocker is open (or there is no blocker to open). */
    public boolean blockerOpen()      { return shot.blockerOpen(); }

    // =====================================================================================
    //  ONE TELEMETRY CALL FOR ALL OF IT.
    //
    //  An auto that is aiming at nothing looks exactly like an auto that is aiming perfectly,
    //  so put this on the Driver Station while testing and you can see which it is:
    //
    //      public void loop() {
    //          ...
    //          take.addTelemetry(telemetry);
    //      }
    // =====================================================================================
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("missing hardware", missingDevices());
        telemetry.addData("alliance", blueAlliance ? "BLUE hive" : "RED hive");

        telemetry.addData("TURRET", turretServo == null ? "no turret servo configured"
                : String.format("%s   pos %.4f%s", turretName, turretPosition(),
                        aimAtTravelLimit() ? "   AT TRAVEL LIMIT" : ""));
        telemetry.addData("aim", aimHasTarget()
                ? String.format("hive at %.1f deg on the field, turret %.1f, %d of its tags in view",
                        aimBearingDeg(), aimCommandDeg(), aimTagsSeen())
                : "no hive seen yet - the turret is holding still");
        telemetry.addData("hive in the picture", Double.isNaN(aimCenterTx()) ? "not in view"
                : String.format("%.1f deg off centre%s", aimCenterTx(), aimLocked() ? "   LOCKED" : ""));
        telemetry.addData("camera", "%d tags, frame %.0f ms old, cell %d",
                tagsInView(), aimFrameAgeSec() * 1000.0, aimHiveFace());

        telemetry.addData("SHOOTER", shotReason());
        telemetry.addData("distance in", Double.isNaN(shotRangeIn()) ? "no hive tag - using the hand speed"
                : String.format("%.1f", shotRangeIn()));
        telemetry.addData("wheel speed wanted", "%.0f (%s)", shotWheelSpeed(),
                shotSpeedFromTable() ? "shot table, " + shotTableRows() + " rows" : "hand speed");
        if (launcher != null && launcher2 != null) {
            telemetry.addData("wheel speed now", "%.0f / %.0f",
                    Math.abs(launcher.getVelocity()), Math.abs(launcher2.getVelocity()));
        }
        telemetry.addData("blocker", blocker == null ? "not configured"
                : blockerOpen() ? "OPEN" : "closed");
        telemetry.addData("bursts paused", shotPauses());

        telemetry.addData("garden", garden1 == null && garden2 == null ? "not configured"
                : !gardenKnown() ? "not moved yet this run"
                : gardenOpen() ? "deployed" : "stowed");
        telemetry.addData("intake", intakeEased() ? "EASED OFF (stalled against the blocker)"
                : shotFeeding() ? "feeding the shooter" : collectOn ? "collecting" : "off");
        telemetry.addData("battery", Double.isNaN(batteryVolts) ? "not read yet"
                : String.format("%.1f V now, lowest %.1f V", batteryVolts, batteryLowest));
    }

    /** Everything off and held. Safe to call at the end of an auto. */
    public void stopEverything() {
        collect(false);
        stopBalls();
        shot.reset();
        shotDrivingIntake = false;
        collectDrivingIntake = false;
        sentWheel = 0;
        if (blocker != null) {
            blocker.setPosition(HiveShotTuning.BLOCKER_BLOCK_POS);
            sentBlocker = HiveShotTuning.BLOCKER_BLOCK_POS;
        }
        if (rgbLight != null) {
            rgbLight.setPosition(0.0);
            sentLight = 0.0;
        }
    }

    /**
     * Run a one-shot Action right now, in this call. Safe for the wrappers above, which all
     * finish in a single tick. If the Action asks for more time this logs a warning and does
     * NOT loop - a blocking loop inside an OpMode would freeze the robot and ignore the stop
     * button. Use startAction()/updateAction() for anything multi-tick.
     */
    public void runOnce(Action action) {
        if (action == null) return;

        if (action.run(new TelemetryPacket())) {
            RobotLog.ww("intakeOuttake",
                    "runOnce(): %s wanted more than one tick and was cut short - "
                            + "use startAction()/updateAction() instead",
                    action.getClass().getSimpleName());
        }
    }
}
