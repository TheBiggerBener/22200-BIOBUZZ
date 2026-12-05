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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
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
 * Gamepad 2: HOLD RIGHT BUMPER to aim. Let go and the turret holds still.
 *            left stick left/right = move the aim by hand
 *            Y (bumper released) = turret back to the middle and forget the aim
 *            BACK = restart the gyro (it also restarts itself if it drops out)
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

        HiveAim aim = new HiveAim();
        double[] sentPower = {9, 9, 9, 9};   // nothing sent yet
        double sentPosition = -1;
        // The Pinpoint has its own gyro, which does not drop out the way the Control Hub one does.
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        if (pinpoint == null) pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        GyroGuard gyro = new GyroGuard(imu, imuParameters, pinpoint);
        boolean gyroDead = false;
        int loops = 0;
        double loopHz = 0;
        ElapsedTime rateTimer = new ElapsedTime();
        int[] ids = new int[MAX_TAGS];
        double[] txs = new double[MAX_TAGS];
        String tagText = "";
        int[] hiveTags = new int[0];

        telemetry.addLine("=== Hive Aim ===");
        telemetry.addData("servo", servoName);
        telemetry.addData("gyro", imu == null ? "MISSING - aiming from the camera only" : "ok, hub set as " + orientation);
        telemetry.addData("pinpoint", pinpoint == null ? "not found (looked for odo, pinpoint) - using the hub gyro" : "found - heading comes from it");
        telemetry.addData("limelight", limelight == null ? "MISSING - cannot aim" : "ok");
        telemetry.addLine("Gamepad 2: HOLD RIGHT BUMPER to aim.");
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
                hiveTags = parseTags(tagText);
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
                            count++;
                        }
                    }
                }
            }
            // A result older than half a second is not worth acting on.
            if (ageSec > 0.5) count = 0;

            // ---------------- aim, gamepad 2 ----------------
            boolean engaged = gamepad2.right_bumper;
            // Y re-centres the turret, but ONLY while the bumper is released. On 12-03 it was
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
            telemetry.addLine(engaged ? ">>> AIMING - release the bumper to hold still <<<"
                                      : "HOLDING - hold gamepad 2 RIGHT BUMPER to aim");
            telemetry.addData("hive", !aim.hasAim() ? "not found yet"
                    : seen ? "IN VIEW (" + aim.tagsSeen() + " tags)" : "not in view, holding last aim");
            telemetry.addData("hive tx", aim.centerTx());
            telemetry.addData("turret command deg", aim.commandDeg());
            telemetry.addData("servo position", position);
            telemetry.addData("robot heading", heading);
            if (gyroDead) telemetry.addLine("!! GYRO OUT - holding last heading, restarting it. Aim is from the camera. !!");
            telemetry.addData("heading from", gyro.source());
            telemetry.addData("gyro dropouts / restarts", gyro.dropouts() + " / " + gyro.restarts());
            telemetry.addData("camera age ms", ageSec * 1000.0);
            telemetry.addData("loops per second", loopHz);
            if (aim.atLimit()) telemetry.addLine("TURRET AT ITS LIMIT - turn the robot toward the hive");
            telemetry.update();
        }

        for (DcMotorEx m : drive) {
            if (m != null) m.setPower(0.0);
        }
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
