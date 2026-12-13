package org.firstinspires.ftc.teamcode.hiveaim;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.auto.TagDistance;

import java.util.List;

/**
 * HIVE AIM - keep the turret on the hive while the robot drives and turns.
 *
 * The aiming logic is in {@link HiveAim}; the numbers are in {@link HiveAimTuning} and can be
 * changed live from Panels or FTC Dashboard. The method is adapted from our sister team
 * Duck Tape's AutoAim.
 *
 * Gamepad 1: drive (same as LlDrivemode). Left bumper slow, right bumper fast.
 * Gamepad 2 - the SAME buttons as the main teleop (LlDrivemode), so practice carries over:
 *            (aiming is on whenever the right bumper is held)   left stick left/right = move the aim by hand
 *            Y (aiming off) = turret back to the middle and forget the aim
 *            BACK = restart the gyro (it also restarts itself if it drops out)
 *   SHOOTING (the shooter loop, {@link HiveShot}):
 *            HOLD RIGHT BUMPER = aim the turret AND spin the shooter wheels up (speed from the shot table, or by hand)
 *            RIGHT TRIGGER = the intake.
 *                 wheels OFF: collect balls. The blocker stays closed.
 *                 wheels ON:  FIRE. Nothing feeds until the wheels are at speed (and, with aiming
 *                             on, the turret is on the hive); then the blocker opens and the
 *                             intake feeds. If the wheels slow down it pauses until they recover.
 *            LEFT TRIGGER = intake backwards       HOLD B = blocker open by hand    
 *            dpad up / down = wheel speed +/- 20      dpad right / left = +/- 100
 *                 (with the shot table in charge, the dpad trims every table speed instead)
 *            START = fast recovery on / off (our own speed-control numbers for the shooter)
 *            X = write this spot (distance and wheel speed) into the log as a SHOT_POINT
 *
 * FIRST RUN, robot on blocks, a hive tag in front of the camera:
 *   1. Hold the right bumper. The turret should turn TOWARD the tag and stop on it.
 *      If it turns AWAY, set TX_SIGN to the opposite sign in HiveAimTuning.
 *   2. Keep holding and turn the robot by hand. The turret should turn the other way and stay
 *      on the tag. If it turns the SAME way as the robot, set HEADING_SIGN to -1.
 *   3. Log: adb logcat -d | grep hiveAim
 */
@TeleOp(name = "Hive Aim - track the hive", group = "turret")
public class HiveAimOpMode extends LinearOpMode {

    private static final String LOG_TAG = "hiveAim";
    private static final String[] DRIVE_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    private static final int MAX_TAGS = 16;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry());

        // ---- turret servo: "yaw" first, then "turret", the same as the rest of the robot code ----
        Servo servo = hardwareMap.tryGet(Servo.class, "yaw");
        String servoName = "yaw";
        if (servo == null) {
            servo = hardwareMap.tryGet(Servo.class, "turret");
            servoName = "turret";
        }
        if (servo == null) {
            telemetry.addLine("NO TURRET SERVO named 'yaw' or 'turret' in the configuration.");
            telemetry.update();
            waitForStart();
            return;
        }
        // Same full-range signal turretCenter uses; DEG_PER_POS was measured with it.
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }

        // ---- gyro: the Control Hub's own, set up the same way as LlDrivemode ----
        String orientation = "none";
        IMU.Parameters imuParameters = null;
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            RevHubOrientationOnRobot.LogoFacingDirection logo = RevHubOrientationOnRobot.LogoFacingDirection.UP;
            RevHubOrientationOnRobot.UsbFacingDirection usb = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
            try {
                logo = RevHubOrientationOnRobot.LogoFacingDirection.valueOf(HiveAimTuning.LOGO_FACING.trim().toUpperCase());
                usb = RevHubOrientationOnRobot.UsbFacingDirection.valueOf(HiveAimTuning.USB_FACING.trim().toUpperCase());
                imuParameters = new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb));
                imu.initialize(imuParameters);
                orientation = logo + " / " + usb;
            } catch (RuntimeException e) {
                // A misspelt word, or a pair that cannot both be true (logo and USB the same way).
                imuParameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
                imu.initialize(imuParameters);
                orientation = "BAD SETTING, using UP / FORWARD";
            }
            imu.resetYaw();
        }

        // ---- drive: copied from turretCenter so it feels the same ----
        DcMotorEx[] drive = new DcMotorEx[DRIVE_NAMES.length];
        for (int i = 0; i < DRIVE_NAMES.length; i++) {
            drive[i] = hardwareMap.tryGet(DcMotorEx.class, DRIVE_NAMES[i]);
            if (drive[i] == null) continue;
            boolean right = DRIVE_NAMES[i].contains("Right");
            drive[i].setDirection(right ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
            drive[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive[i].setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
            drive[i].setPower(0.0);
        }

        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(TagDistance.APRILTAG_PIPELINE);
            limelight.start();
        }

        // ---- shooter, intake and blocker: set up the same way as LlDrivemode ----
        DcMotorEx launcher = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor");
        DcMotorEx launcher2 = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2");
        DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, "intake");
        DcMotorEx intake2 = hardwareMap.tryGet(DcMotorEx.class, "intake2");
        Servo blocker = hardwareMap.tryGet(Servo.class, "trap");
        boolean haveLauncher = launcher != null && launcher2 != null;
        boolean haveIntake = intake != null && intake2 != null;
        if (haveLauncher) {
            launcher.setDirection(DcMotorEx.Direction.FORWARD);
            launcher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            launcher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            launcher2.setDirection(DcMotorEx.Direction.REVERSE);
            launcher2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            launcher2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }
        if (haveIntake) {
            intake.setDirection(DcMotorEx.Direction.FORWARD);
            intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            intake2.setDirection(DcMotorEx.Direction.REVERSE);
            intake2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            intake2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }
        HiveShot shot = new HiveShot();
        double manualSpeed = HiveShotTuning.MANUAL_SPEED;
        double sentWheel = -1, sentIntake = 0, sentBlocker = -1;
        double wheelA = 0, wheelB = 0;
        double sentPowA = 0, sentPowB = 0;          // last power our own wheel loop sent
        boolean ownApplied = false;                 // motors are set up for our own wheel loop
        double batteryVolts = 0;
        ElapsedTime batteryTimer = new ElapsedTime();
        ElapsedTime shotLogTimer = new ElapsedTime();
        HiveShot.State loggedState = HiveShot.State.IDLE;
        boolean autoAim = false;       // gamepad 2 A switches it
        ElapsedTime wheelResend = new ElapsedTime();
        boolean fastApplied = false;
        PIDFCoefficients stockPidf = null;   // the speed-control numbers the motors came with
        if (haveLauncher) {
            try {
                stockPidf = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                RobotLog.ii(LOG_TAG, "LAUNCHER stock pidf=%s / %s", stockPidf,
                        launcher2.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
            } catch (RuntimeException e) {
                RobotLog.ww(LOG_TAG, "LAUNCHER pidf not readable: %s", e);
            }
        }
        double lastHiveTx = Double.NaN; // where the hive was in the last picture that showed it
        boolean handBlocker = false;   // gamepad 2 B: blocker held open by hand
        ElapsedTime rangeLogTimer = new ElapsedTime();

        HiveAim aim = new HiveAim();
        double[] sentPower = {9, 9, 9, 9};   // nothing sent yet
        double sentPosition = -1;
        // The Pinpoint has its own gyro, which does not drop out the way the Control Hub one does.
        // "odo" is the one name this robot uses for the Pinpoint, everywhere.
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        GyroGuard gyro = new GyroGuard(imu, imuParameters, pinpoint);
        boolean gyroDead = false;
        int loops = 0;
        double loopHz = 0;
        ElapsedTime rateTimer = new ElapsedTime();
        int[] ids = new int[MAX_TAGS];
        double[] txs = new double[MAX_TAGS];
        double[] tys = new double[MAX_TAGS];
        String tagText = "";
        int[] hiveTags = new int[0];
        int[][] hiveFaces = new int[0][];   // the tags on each face of the hive
        int hiveFace = 0;                   // which face the camera is looking at
        HiveFace facePicker = new HiveFace();

        telemetry.addLine("=== Hive Aim ===");
        telemetry.addData("servo", servoName);
        telemetry.addData("gyro", imu == null ? "MISSING - aiming from the camera only" : "ok, hub set as " + orientation);
        telemetry.addData("pinpoint", pinpoint == null ? "not found (looked for odo) - using the hub gyro" : "found - heading comes from it");
        telemetry.addData("limelight", limelight == null ? "MISSING - cannot aim" : "ok");
        telemetry.addData("shooter", haveLauncher ? "ok" : "MISSING launcherMotor / launcherMotor2");
        telemetry.addData("intake", haveIntake ? "ok" : "MISSING intake / intake2");
        telemetry.addData("blocker", blocker != null ? "ok (servo 'trap')" : "MISSING servo 'trap'");
        telemetry.addLine("Gamepad 2: A = aim on/off. HOLD RIGHT BUMPER = wheels. RIGHT TRIGGER = intake / fire.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        aim.reset();
        servo.setPosition(0.5);
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime logTimer = new ElapsedTime();
        double lastNow = 0;
        RobotLog.ii(LOG_TAG, "START servo=%s gyro=%s limelight=%s", servoName,
                imu == null ? "missing" : orientation, limelight == null ? "missing" : "ok");

        while (opModeIsActive()) {
            double now = clock.seconds();
            double dt = now - lastNow;
            lastNow = now;

            // ---------------- drive, gamepad 1 ----------------
            double y = deadzone(-gamepad1.left_stick_y);
            double x = deadzone(gamepad1.left_stick_x) * 1.1;
            double rot = deadzone(gamepad1.right_stick_x);
            double speed = gamepad1.right_bumper ? 1.0 : gamepad1.left_bumper ? 0.25 : 0.50;
            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rot), 1.0);
            double[] power = {(y + x + rot) / denom, (y - x - rot) / denom,
                              (y - x + rot) / denom, (y + x - rot) / denom};
            // Only send a motor command when the power has changed. Each command takes a few
            // milliseconds, and a slow loop is a late turret.
            for (int i = 0; i < drive.length; i++) {
                double p = power[i] * speed;
                if (drive[i] != null && Math.abs(p - sentPower[i]) > 0.005) {
                    drive[i].setPower(p);
                    sentPower[i] = p;
                }
            }

            // ---------------- which tags (re-read only when the text changes) ----------------
            if (!HiveAimTuning.HIVE_TAGS.equals(tagText)) {
                tagText = HiveAimTuning.HIVE_TAGS;
                hiveFaces = HiveAim.parseFaces(tagText);
                hiveTags = hiveFaces.length > 0 ? hiveFaces[0] : new int[0];
                hiveFace = 0;
                facePicker.reset();
                RobotLog.ii(LOG_TAG, "HIVE_TAGS %s (%d tags)", tagText, hiveTags.length);
            }

            // ---------------- gyro ----------------
            // Always read, even when the gyro is not used for aiming, so the log can show whether
            // it agrees with the camera.
            double heading = 0, gyroYaw = 0, gyroPitch = 0, gyroRoll = 0;
            double gyroRate = Double.NaN;
            if (imu != null || pinpoint != null) {
                // GyroGuard never hands back the gyro's false zero: it holds the last good heading
                // through a dropout and restarts the gyro by itself.
                double guarded = gyro.heading(now);
                gyroYaw = gyro.rawYaw();
                gyroPitch = gyro.rawPitch();
                gyroRoll = gyro.rawRoll();
                gyroDead = gyro.isOut();
                if (HiveAimTuning.USE_HEADING) heading = HiveAimTuning.HEADING_SIGN * guarded;
                // Driver restart: gamepad 2 BACK. Also happens by itself every few seconds while out.
                if (gamepad2.backWasPressed()) gyro.restart(now);
                if (imu != null && HiveAimTuning.USE_HEADING && HiveAimTuning.USE_GYRO_RATE && !gyroDead) {
                    gyroRate = HiveAimTuning.HEADING_SIGN
                            * imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
                }
            }

            // ---------------- camera ----------------
            int count = 0;
            double ageSec = 0;
            if (limelight != null) {
                LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid()) {
                    ageSec = (result.getCaptureLatency() + result.getTargetingLatency()
                            + result.getStaleness()) / 1000.0;
                    List<LLResultTypes.FiducialResult> fids = result.getFiducialResults();
                    if (fids != null) {
                        for (LLResultTypes.FiducialResult f : fids) {
                            if (count >= MAX_TAGS) break;
                            ids[count] = f.getFiducialId();
                            txs[count] = f.getTargetXDegrees();
                            tys[count] = f.getTargetYDegrees();
                            count++;
                        }
                    }
                }
            }
            // A result older than half a second is not worth acting on.
            if (ageSec > 0.5) count = 0;

            // The hive has tags on more than one side; aim with the side the camera can see.
            if (hiveFaces.length > 0) {
                int face = facePicker.pick(hiveFaces, ids, tys, count, now);
                if (face != hiveFace) RobotLog.ii(LOG_TAG, "HIVE_FACE %d -> %d", hiveFace, face);
                hiveFace = face;
                hiveTags = hiveFaces[hiveFace];
            }

            // ---------------- aim, gamepad 2 ----------------
            // ONE button (drivers asked 12-05): the right bumper aims AND spins the wheels.
            if (gamepad2.right_bumper != autoAim) {
                autoAim = gamepad2.right_bumper;
                RobotLog.ii(LOG_TAG, "AIM switched %s", autoAim ? "ON" : "OFF");
            }
            boolean engaged = autoAim;
            // Y re-centres the turret, but ONLY while aiming is off. On 12-03 it was
            // pressed 20 times in one run while aiming, and every press threw the turret to the
            // middle and back.
            boolean yPressed = gamepad2.yWasPressed();
            if (yPressed && !engaged) {
                aim.reset();
                RobotLog.ii(LOG_TAG, "RESET by driver");
            }
            double stick = deadzone(-gamepad2.left_stick_x);   // stick left = aim left
            if (engaged && stick != 0 && dt > 0 && dt < 0.1) {
                aim.nudge(stick * HiveAimTuning.NUDGE_DEG_PER_SEC * dt);
            }

            aim.setMeasuredYawRate(gyroRate);
            aim.update(now, heading, hiveTags, ids, txs, count, ageSec, engaged);
            double position = aim.servoPosition();
            if (Math.abs(position - sentPosition) > 0.0002) {
                servo.setPosition(position);
                sentPosition = position;
            }
            // ---------------- the shooter loop, gamepad 2 ----------------
            // Distance to the hive from how high its tags sit in the picture.
            double tySum = 0;
            int tyCount = 0;
            for (int i = 0; i < count; i++) {
                for (int tag : hiveTags) {
                    if (ids[i] == tag) { tySum += tys[i]; tyCount++; break; }
                }
            }
            double hiveTy = tyCount > 0 ? tySum / tyCount : Double.NaN;
            double rangeNow = Double.NaN;
            double rise = HiveShotTuning.TAG_HEIGHT_IN - HiveShotTuning.CAMERA_HEIGHT_IN;
            if (tyCount > 0 && HiveShotTuning.CAMERA_HEIGHT_IN > 0) {
                double up = HiveShotTuning.CAMERA_PITCH_DEG + hiveTy;
                if (up > 0.5) rangeNow = rise / Math.tan(Math.toRadians(up));
            }

            // Same buttons as LlDrivemode: right bumper = wheels, right trigger = intake.
            // With the wheels spinning the trigger means FIRE; with them off it means collect.
            boolean rev = gamepad2.right_bumper;
            boolean fire = rev && gamepad2.right_trigger > 0.5;
            double collect = rev ? 0 : gamepad2.right_trigger;
            // Open ONLY while B is held (drivers asked 12-05), so they always know where it is.
            handBlocker = gamepad2.b;
            // The dpad changes the hand-picked speed, or - while the table is in charge - the
            // trim that is added to every table speed.
            double step = (gamepad2.dpadUpWasPressed() ? HiveShotTuning.MANUAL_STEP : 0)
                    - (gamepad2.dpadDownWasPressed() ? HiveShotTuning.MANUAL_STEP : 0)
                    + (gamepad2.dpadRightWasPressed() ? 100 : 0) - (gamepad2.dpadLeftWasPressed() ? 100 : 0);
            if (step != 0) {
                if (shot.speedFromTable()) HiveShotTuning.TABLE_TRIM += step;
                else manualSpeed = Math.max(0, manualSpeed + step);
                RobotLog.ii(LOG_TAG, "SPEED by hand: manual=%.0f tableTrim=%.0f", manualSpeed, HiveShotTuning.TABLE_TRIM);
            }
            // START: our own wheel loop on / off (to compare it with the hub's speed control).
            if (gamepad2.startWasPressed() && haveLauncher) {
                HiveShotTuning.OWN_WHEEL_LOOP = !HiveShotTuning.OWN_WHEEL_LOOP;
            }
            if (haveLauncher && HiveShotTuning.OWN_WHEEL_LOOP != ownApplied) {
                ownApplied = HiveShotTuning.OWN_WHEEL_LOOP;
                DcMotor.RunMode m = ownApplied ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
                launcher.setMode(m);
                launcher2.setMode(m);
                sentWheel = -1;
                RobotLog.ii(LOG_TAG, "OWN_WHEEL_LOOP %b", ownApplied);
            }
            if (batteryTimer.seconds() > 0.5) {
                batteryTimer.reset();
                batteryVolts = hardwareMap.voltageSensor.iterator().next().getVoltage();
            }
            if (haveLauncher && stockPidf != null && HiveShotTuning.FAST_RECOVERY != fastApplied) {
                fastApplied = HiveShotTuning.FAST_RECOVERY;
                PIDFCoefficients c = fastApplied
                        ? new PIDFCoefficients(HiveShotTuning.LAUNCHER_P, HiveShotTuning.LAUNCHER_I, 0, HiveShotTuning.LAUNCHER_F) : stockPidf;
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
                launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
                RobotLog.ii(LOG_TAG, "FAST_RECOVERY %b pidf=%s", fastApplied, c);
            }
            // Wheel speeds are only read while they matter: each read costs loop time.
            if (haveLauncher && (rev || fire)) {
                wheelA = launcher.getVelocity();
                wheelB = launcher2.getVelocity();
            }
            // Aiming switched off means the drivers are aiming by hand: do not hold the shot back.
            // The camera does not have a new picture on every loop, so judge the aim by the LAST
            // picture that showed the hive. (On 12-05 judging it every loop paused the feed 142 times.)
            if (!Double.isNaN(aim.centerTx())) lastHiveTx = aim.centerTx();
            boolean aimOk = !engaged || !aim.seenWithin(now, 1.0)
                    || (aim.seenWithin(now, HiveShotTuning.AIM_SEEN_SEC)
                        && Math.abs(lastHiveTx) <= HiveShotTuning.aimTolDeg(shot.rangeIn())
                            * (shot.blockerOpen() ? HiveShotTuning.AIM_KEEP_MULT : 1.0));
            shot.update(now, rangeNow, aimOk, wheelA, wheelB, rev && haveLauncher, fire && haveLauncher, manualSpeed);

            double wheel = shot.wheelSpeed();
            // Sent on every change, and again a few times a second while spinning: on 12-05 the
            // wheels once coasted to a stop mid-burst and nothing told them to start again.
            if (haveLauncher && ownApplied) {
                // Our own wheel loop: worked out every loop, sent when it changes.
                double pa = WheelLoop.power(wheel, wheelA, batteryVolts);
                double pb = WheelLoop.power(wheel, wheelB, batteryVolts);
                if (Math.abs(pa - sentPowA) > 0.01 || (pa == 0 && sentPowA != 0)) { launcher.setPower(pa); sentPowA = pa; }
                if (Math.abs(pb - sentPowB) > 0.01 || (pb == 0 && sentPowB != 0)) { launcher2.setPower(-pb); sentPowB = pb; }
                sentWheel = wheel;
            } else if (haveLauncher && (Math.abs(wheel - sentWheel) > 2.0 || (wheel > 0 && wheelResend.seconds() > 0.3))) {
                wheelResend.reset();
                if (wheel > 0) {
                    launcher.setVelocity(wheel);      // the same pair of commands LlDrivemode sends
                    launcher2.setVelocity(-wheel);
                } else {
                    launcher.setPower(0.0);
                    launcher2.setPower(0.0);
                }
                sentWheel = wheel;
            }
            double blockerPos = handBlocker || (shot.blockerOpen() && !HiveShotTuning.BLOCKER_B_ONLY) ? HiveShotTuning.BLOCKER_OPEN_POS : HiveShotTuning.BLOCKER_BLOCK_POS;
            if (blocker != null && Math.abs(blockerPos - sentBlocker) > 0.001) {
                blocker.setPosition(blockerPos);
                sentBlocker = blockerPos;
            }
            double intakeSpeed = shot.feed() ? HiveShotTuning.FEED_SPEED
                    : shot.blockerOpen() ? 0                              // paused mid-burst: hold the balls
                    : collect > 0.05 ? collect * HiveShotTuning.COLLECT_SPEED
                    : gamepad2.left_trigger > 0.05 ? -gamepad2.left_trigger * HiveShotTuning.COLLECT_SPEED : 0;
            if (haveIntake && Math.abs(intakeSpeed - sentIntake) > 20.0) {
                if (intakeSpeed != 0) {
                    intake.setVelocity(intakeSpeed);
                    intake2.setVelocity(intakeSpeed);
                } else {
                    intake.setPower(0.0);
                    intake2.setPower(0.0);
                }
                sentIntake = intakeSpeed;
            }
            if (gamepad2.xWasPressed()) {
                RobotLog.ii(LOG_TAG, "SHOT_POINT range=%.1f speed=%.0f ty=%.2f   (table row  %.0f:%.0f)",
                        shot.rangeIn(), wheel, hiveTy, shot.rangeIn(), wheel);
                telemetry.log().add(String.format("shot point  %.0f:%.0f", shot.rangeIn(), wheel));
            }
            if (shot.state() != loggedState
                    || ((rev || fire) && shotLogTimer.seconds() >= 1.0 / Math.max(1.0, HiveAimTuning.LOG_HZ))) {
                shotLogTimer.reset();
                loggedState = shot.state();
                RobotLog.ii(LOG_TAG, "SHOT state=%s range=%.1f want=%.0f wheels=%.0f/%.0f table=%b aim=%b aimOk=%b tx=%.2f ty=%.2f feed=%b pauses=%d",
                        shot.state(), shot.rangeIn(), wheel, Math.abs(wheelA), Math.abs(wheelB),
                        shot.speedFromTable(), engaged, aimOk, aim.centerTx(), hiveTy, shot.feed(), shot.pauses());
            }
            // Once a second while a hive tag is in view: what the camera sees, for setting up the distance.
            if (tyCount > 0 && rangeLogTimer.seconds() >= 1.0) {
                rangeLogTimer.reset();
                RobotLog.ii(LOG_TAG, "RANGE ty=%.2f tags=%d range=%.1f camH=%.1f tilt=%.1f",
                        hiveTy, tyCount, rangeNow, HiveShotTuning.CAMERA_HEIGHT_IN, HiveShotTuning.CAMERA_PITCH_DEG);
            }

            loops++;
            if (rateTimer.seconds() >= 1.0) {
                loopHz = loops / rateTimer.seconds();
                loops = 0;
                rateTimer.reset();
            }

            // ---------------- log, ten times a second while aiming ----------------
            boolean seen = aim.seenWithin(now, 0.25);
            if (engaged && logTimer.seconds() >= 1.0 / Math.max(1.0, HiveAimTuning.LOG_HZ)) {
                logTimer.reset();
                RobotLog.ii(LOG_TAG, "AIM tx=%.2f tags=%d seen=%b bearing=%.2f heading=%.2f "
                                + "yawRate=%.1f cmd=%.2f model=%.2f pos=%.4f age=%.3f step=%.2f goal=%.2f gyro=%.2f pitch=%.1f roll=%.1f hz=%.0f%s%s",
                        aim.centerTx(), aim.tagsSeen(), seen, aim.bearingDeg(), heading,
                        aim.yawRate(), aim.commandDeg(), aim.modelDeg(), position, ageSec,
                        aim.tagStepDeg(), aim.goalDeg(), gyroYaw, gyroPitch, gyroRoll, loopHz, gyroDead ? " GYRO_DEAD" : "", aim.atLimit() ? " LIMIT" : "");
            }

            // ---------------- telemetry ----------------
            telemetry.addLine(engaged ? ">>> AIMING - release the right bumper to stop <<<"
                                      : "AIM OFF - hold gamepad 2 RIGHT BUMPER to aim and spin up");
            telemetry.addData("hive", !aim.hasAim() ? "not found yet"
                    : seen ? "IN VIEW (" + aim.tagsSeen() + " tags)" : "not in view, holding last aim");
            telemetry.addData("hive tx", aim.centerTx());
            telemetry.addData("turret command deg", aim.commandDeg());
            telemetry.addData("servo position", position);
            telemetry.addData("robot heading", heading);
            if (gyroDead) telemetry.addLine("!! GYRO OUT - holding last heading, restarting it. Aim is from the camera. !!");
            telemetry.addData("heading from", gyro.source());
            telemetry.addData("gyro dropouts / restarts", gyro.dropouts() + " / " + gyro.restarts());
            telemetry.addLine("--- shooter ---");
            telemetry.addData("shot", shot.reason());
            telemetry.addData("distance in", HiveShotTuning.CAMERA_HEIGHT_IN <= 0 ? "unknown - set CAMERA_HEIGHT_IN and CAMERA_PITCH_DEG"
                    : Double.isNaN(shot.rangeIn()) ? "no hive tag in view yet" : String.format("%.1f", shot.rangeIn()));
            telemetry.addData("wheel speed wanted", "%.0f (%s)", rev || fire ? shot.wheelSpeed() : manualSpeed,
                    shot.speedFromTable() ? String.format("shot table %+.0f trim", HiveShotTuning.TABLE_TRIM) : "picked by hand, dpad");
            telemetry.addData("fast recovery (START)", fastApplied ? "ON" : "off");
            telemetry.addData("wheel speed now", "%.0f / %.0f", Math.abs(wheelA), Math.abs(wheelB));
            telemetry.addData("feed pauses this run", shot.pauses());
            telemetry.addData("blocker", handBlocker ? "OPEN" : "closed - hold B to open");
            telemetry.addData("camera up/down angle to hive (ty)", tyCount > 0 ? String.format("%.2f", hiveTy) : "no hive tag");
            if (HiveShotTuning.CAL_DISTANCE_IN > 0 && HiveShotTuning.CAMERA_HEIGHT_IN > 0 && tyCount > 0) {
                telemetry.addData("camera tilt would be", "%.1f deg (put this in CAMERA_PITCH_DEG)",
                        Math.toDegrees(Math.atan2(rise, HiveShotTuning.CAL_DISTANCE_IN)) - hiveTy);
            }
            telemetry.addData("camera age ms", ageSec * 1000.0);
            telemetry.addData("loops per second", loopHz);
            if (aim.atLimit()) telemetry.addLine("TURRET AT ITS LIMIT - turn the robot toward the hive");
            telemetry.update();
        }

        for (DcMotorEx m : drive) {
            if (m != null) m.setPower(0.0);
        }
        if (haveLauncher) { launcher.setPower(0.0); launcher2.setPower(0.0); }
        if (haveIntake) { intake.setPower(0.0); intake2.setPower(0.0); }
        if (blocker != null) blocker.setPosition(HiveShotTuning.BLOCKER_BLOCK_POS);
        if (limelight != null) limelight.stop();
    }

    private static double deadzone(double v) {
        return Math.abs(v) < 0.05 ? 0.0 : v;
    }

    /** "30,31,32,33" -> {30, 31, 32, 33}. Anything that is not a number is skipped. */
    private static int[] parseTags(String text) {
        String[] parts = text.split(",");
        int[] out = new int[parts.length];
        int n = 0;
        for (String p : parts) {
            try {
                out[n] = Integer.parseInt(p.trim());
                n++;
            } catch (NumberFormatException ignored) {
                // skip it
            }
        }
        return java.util.Arrays.copyOf(out, n);
    }
}
