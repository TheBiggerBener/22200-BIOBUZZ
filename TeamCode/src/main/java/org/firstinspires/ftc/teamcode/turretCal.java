package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.auto.TagDistance;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.YawAim;

/**
 * TURRET YAW CALIBRATION - produces every yaw constant gTurret needs.
 *
 * It touches NOTHING except the turret servo. No drivetrain, no launcher, no intake.
 * A badly tuned gain makes the turret wag and nothing else.
 *
 * ================================ THREE MODES ====================================
 * BACK toggles between JOG and LOCK.
 *
 * JOG  - drive the servo by hand. Finds the endpoints and the straight-ahead zero.
 *        X runs the STEP TEST, which measures how fast the servo actually slews
 *        and so gives YAW_MAX_DEG_PER_SECOND.
 *
 * LOCK - runs the real YawAim loop against the tag, exactly as gTurret will.
 *        Gain and rate are adjustable from the gamepad so you tune in ONE session
 *        instead of one rebuild per guess. This gives YAW_GAIN_PER_SECOND.
 *
 * ============================== UNITS: READ THIS =================================
 * The constants below are in PERCENT OF FULL TRAVEL, not real degrees. YawAim's map
 * is linear and the loop closes on tx, so it converges regardless of what the units
 * are called - the gain simply absorbs the scale. Nothing here is invented: the
 * numbers come straight from the measured marks
 *     right end = 0.0, left end = 1.0, straight ahead = 0.6812
 * so the turret swings 68.12% of its travel right of centre and 31.88% left.
 *
 * If you later measure the REAL total sweep S in degrees, every angle constant
 * scales by S/100 and the gain by 100/S. Lock-on does not need that. The ODOMETRY
 * FALLBACK does, because it commands a real angle open-loop with no tx to correct it.
 *
 * ================================= HOW TO USE ====================================
 *  1. Robot on blocks, turret free to swing, launcher unpowered.
 *  2. AprilTag on a stand a few metres ahead, roughly at camera height. Without one
 *     LOCK mode has nothing to chase and will just sit there - that is not a fault.
 *  3. JOG: dpad LEFT/RIGHT = fine, bumpers = coarse. Y marks straight ahead,
 *     A marks the right limit, B marks the left limit.
 *  4. STEP TEST: press X to fling the turret to the far end, press X AGAIN the
 *     instant it stops moving. The log prints the measured slew and a suggested
 *     YAW_MAX_DEG_PER_SECOND (60% of measured, so there is headroom).
 *  5. LOCK: press BACK. Offset the turret ~20 degrees from the tag and watch it
 *     chase. dpad UP/DOWN scales the gain, bumpers scale the rate limit.
 *     Raise the gain until it first overshoots or hunts, then take 60% of that.
 *  6. Everything is written to the robot log:  adb logcat -d | grep turretCal
 *
 * SIGN CONVENTION: LEFT IS POSITIVE, RIGHT IS NEGATIVE. YawAim takes a
 * "leftPositiveErrorDeg" and raises its commanded angle to chase it, so YAW_MAX is
 * the LEFT end and YAW_MIN is the RIGHT end. Limelight tx is positive when the tag
 * sits RIGHT of centre, so the error handed to YawAim is -tx. If the turret runs
 * AWAY from the tag that sign is wrong for your mount - press Y in LOCK to flip it.
 * =================================================================================
 */
@TeleOp(name = "turretCal - yaw endpoints", group = "calibration")
public class turretCal extends LinearOpMode {

    // Bookkeeping bounds - NOT a travel limit.
    //
    // The SDK already clips: ServoImpl.setPosition() calls Range.clip(position, 0, 1)
    // as its first instruction, and ServoImplEx inherits that unchanged. Commanding
    // -0.5 or 1.5 moves the turret exactly as far as 0.0 or 1.0 does. Removing these
    // would not buy a single degree of extra travel.
    //
    // They exist so the tracked variable matches what the servo actually received.
    // Without them `position` drifts past the end while the turret sits still, and
    // every mark, sample and step-test travel figure logs that drift as if it were
    // real motion. That is how MARK_RIGHT once logged -0.1012 for a turret parked
    // at 0.0. Real travel is set by PWM_MIN_US/PWM_MAX_US below, not by these.
    private static final double POSITION_MIN = 0.0;
    private static final double POSITION_MAX = 1.0;

    // Where the servo goes when the OpMode starts. Mid-travel is the safe default.
    private static final double START_POSITION = 0.5;

    // ===================== PWM RANGE - THIS IS THE TRAVEL LIMIT ======================
    // setPosition(0..1) does NOT mean "the servo's full sweep". It means "the full PWM
    // pulse range the SDK is configured to send", and the SDK default is only 600..2400
    // microseconds. Many servos (Axon especially) accept 500..2500 and rotate visibly
    // further at both ends. 1500 us is centre in BOTH ranges, so widening does not move
    // the start position - the extra travel only appears as you jog toward the ends.
    private static final double PWM_MIN_US = 500.0;
    private static final double PWM_MAX_US = 2500.0;

    // Jog rates, in servo units per second. Time-based so the speed does not depend on
    // how fast the loop happens to run.
    private static final double FINE_RATE = 0.05;
    private static final double COARSE_RATE = 0.25;

    // Log a sample once the servo has moved this far since the last one.
    private static final double SAMPLE_SPACING = 0.01;

    // ===================== MEASURED YAW MAP (percent of travel) ======================
    // From the marks in the calibration log. Feed these to gTurret unchanged.
    private static final double YAW_MIN = -90.0;   // right end, at servo 0.0
    private static final double YAW_MAX = 90.0;    // left end,  at servo 1.0
    private static final double SERVO_AT_MIN = 0.0;
    private static final double SERVO_AT_MAX = 1.0;
    // Tuning starting points. Deliberately slow: the gain is walked UP from here.
    private static final double START_GAIN = 5.5;
    private static final double START_RATE = 50.0;
    private static final double TUNE_STEP = 1.25;   // multiplicative, ~2x in 3 presses

    // Fraction of the MEASURED slew to actually command. Commanding faster than the
    // servo can physically move lets commandedDeg run ahead of the real turret, so the
    // loop believes it has arrived while the turret is still travelling -> overshoot.
    private static final double RATE_HEADROOM = 0.6;

    // ===================== scaleRange WINDOW (gamepad2) ==========================
    // Servo.scaleRange(lo, hi) remaps setPosition(0..1) onto a SUB-RANGE of the
    // servo's travel. That is how "0.5 is straight ahead, 0.0 and 1.0 are +/-90"
    // gets done - in code, with nothing taken apart.
    //
    // It starts OFF on purpose. While it is on, the positions logged by SAMPLE are
    // scaled rather than raw, and the sweep we use to MEASURE the travel has to be
    // raw or the fit means nothing. Measure first with it off, then switch it on.
    //
    // halfSpan is the fraction of RAW travel that equals 90 degrees, so
    //      total travel S = 90 / halfSpan
    // 0.25 is the starting guess (it assumes S = 360, the Axon MINI MK2 maximum).
    // The sweep replaces that guess with the measured value.
    private static final double DEFAULT_SCALE_CENTRE = 0.6812;  // measured MARK_ZERO
    private static final double DEFAULT_SCALE_HALF = 0.25;
    private static final double SCALE_STEP = 0.005;

    private static final String LOG_TAG = "turretCal";

    @Override
    public void runOpMode() {
        // gTurret looks for "yaw" first and falls back to "turret". The robot config
        // (pp.xml) calls it "turret" on Control Hub port 5. Same order here so this
        // OpMode and gTurret can never disagree about which servo they mean.
        Servo yawServo = hardwareMap.tryGet(Servo.class, "yaw");
        String servoName = "yaw";
        if (yawServo == null) {
            yawServo = hardwareMap.tryGet(Servo.class, "turret");
            servoName = "turret";
        }

        if (yawServo == null) {
            telemetry.addLine("!! NO TURRET SERVO IN THE CONFIG !!");
            telemetry.addLine("Looked for a Servo named 'yaw' and then 'turret'.");
            telemetry.addLine("Add it on the Configure Robot screen, then re-run.");
            telemetry.update();
            waitForStart();
            return;
        }

        // Widen the pulse range if the hardware supports it. Servos on a REV hub come
        // back as ServoImplEx; the instanceof check keeps this from throwing if it is
        // ever wired through something that does not.
        String pwmStatus;
        if (yawServo instanceof ServoImplEx) {
            ((ServoImplEx) yawServo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            pwmStatus = String.format("%.0f..%.0f us (WIDENED)", PWM_MIN_US, PWM_MAX_US);
        } else {
            pwmStatus = "SDK default 600..2400 us - cannot widen";
        }

        // The camera is the angle sensor AND the thing LOCK mode chases.
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(TagDistance.APRILTAG_PIPELINE);
            limelight.start();
        }

        double position = clamp(START_POSITION);

        double markRight = Double.NaN;  // -> YAW_MIN_DEG / YAW_SERVO_AT_MIN
        double markLeft = Double.NaN;   // -> YAW_MAX_DEG / YAW_SERVO_AT_MAX
        double markZero = Double.NaN;   // servo position with the turret straight ahead

        double lastSampledPosition = Double.NaN;
        int sampleCount = 0;

        // ---- LOCK mode state ----
        boolean lockMode = false;
        double gain = START_GAIN;
        double rate = START_RATE;
        double errorSign = -1.0;        // tx positive = tag right of centre = turn RIGHT
        YawAim yawAim = null;

        // ---- scaleRange window state ----
        boolean scaleOn = false;
        double scaleCentre = DEFAULT_SCALE_CENTRE;
        double scaleHalf = DEFAULT_SCALE_HALF;
        yawServo.scaleRange(0.0, 1.0);   // identity until asked otherwise

        // ---- step test state ----
        boolean stepRunning = false;
        double stepStartPosition = Double.NaN;
        ElapsedTime stepTimer = new ElapsedTime();

        telemetry.addLine("Turret servo found as '" + servoName + "'.");
        telemetry.addData("pwm range", pwmStatus);
        telemetry.addData("limelight", limelight == null ? "ABSENT - LOCK mode will not work" : "ok");
        telemetry.addLine();
        telemetry.addLine("JOG:  Y = straight ahead, A = right limit, B = left limit");
        telemetry.addLine("      X = step test (press X again when it stops)");
        telemetry.addLine("BACK: switch to LOCK mode to tune the gain");
        telemetry.update();

        waitForStart();

        yawServo.setPosition(position);
        RobotLog.ii(LOG_TAG, "START servo=%s pwm=%s limelight=%s",
                servoName, pwmStatus, limelight == null ? "absent" : "present");

        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // ---- mode toggle ----
            if (gamepad1.backWasPressed()) {
                lockMode = !lockMode;
                if (lockMode) {
                    // Hand the loop the angle the turret is ALREADY at so it does not
                    // snap somewhere else the instant LOCK is entered.
                    yawAim = buildAim(positionToAngle(position), gain, rate);
                    RobotLog.ii(LOG_TAG, "MODE=LOCK gain=%.4f rate=%.2f startDeg=%.2f",
                            gain, rate, positionToAngle(position));
                } else {
                    yawAim = null;
                    stepRunning = false;
                    RobotLog.ii(LOG_TAG, "MODE=JOG pos=%.4f", position);
                }
            }

            // ================= scaleRange window, live on gamepad2 =================
            // Changing the window changes what a given commanded position MEANS, so
            // the servo would jump. Instead the raw position is held: we work out
            // where the turret physically is, change the window, then back-solve the
            // commanded value that keeps it there.
            double scaleLo = clamp(scaleCentre - scaleHalf);
            double scaleHi = clamp(scaleCentre + scaleHalf);
            double rawNow = scaleOn ? scaleLo + position * (scaleHi - scaleLo) : position;

            boolean windowChanged = false;
            if (gamepad2.xWasPressed())         { scaleOn = !scaleOn; windowChanged = true; }
            if (gamepad2.dpadUpWasPressed())    { scaleHalf += SCALE_STEP; windowChanged = true; }
            if (gamepad2.dpadDownWasPressed())  { scaleHalf -= SCALE_STEP; windowChanged = true; }
            if (gamepad2.dpadRightWasPressed()) { scaleCentre += SCALE_STEP; windowChanged = true; }
            if (gamepad2.dpadLeftWasPressed())  { scaleCentre -= SCALE_STEP; windowChanged = true; }
            if (gamepad2.yWasPressed())         { scaleCentre = rawNow; windowChanged = true; }
            if (gamepad2.aWasPressed()) {
                scaleCentre = DEFAULT_SCALE_CENTRE;
                scaleHalf = DEFAULT_SCALE_HALF;
                windowChanged = true;
            }

            if (windowChanged) {
                // Keep the window inside the servo's real travel and non-degenerate.
                scaleCentre = clamp(scaleCentre);
                scaleHalf = Math.max(SCALE_STEP,
                        Math.min(scaleHalf, Math.min(scaleCentre, 1.0 - scaleCentre)));
                scaleLo = clamp(scaleCentre - scaleHalf);
                scaleHi = clamp(scaleCentre + scaleHalf);

                yawServo.scaleRange(scaleOn ? scaleLo : 0.0, scaleOn ? scaleHi : 1.0);

                // Back-solve so the turret does not move because of the remap alone.
                position = scaleOn
                        ? clamp((rawNow - scaleLo) / (scaleHi - scaleLo))
                        : clamp(rawNow);
                yawServo.setPosition(position);

                RobotLog.ii(LOG_TAG, "SCALE on=%b centre=%.4f half=%.4f -> scaleRange(%.4f, %.4f) "
                                + "impliedTravel=%.1fdeg heldRaw=%.4f cmd=%.4f",
                        scaleOn, scaleCentre, scaleHalf, scaleLo, scaleHi,
                        90.0 / scaleHalf, rawNow, position);
            }

            // ---- read the camera (needed by both modes) ----
            double tx = Double.NaN;
            int tagId = -1;
            if (limelight != null) {
                LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid()) {
                    java.util.List<LLResultTypes.FiducialResult> fids = result.getFiducialResults();
                    if (fids != null && !fids.isEmpty()) {
                        // Whichever tag the pipeline sorted first. Keep ONE tag in view
                        // for the whole sweep so every sample shares a reference.
                        LLResultTypes.FiducialResult fid = fids.get(0);
                        tx = fid.getTargetXDegrees();
                        tagId = fid.getFiducialId();
                    }
                }
            }
            boolean tagVisible = !Double.isNaN(tx);

            if (lockMode) {
                // ================= LOCK: the real YawAim loop =================
                boolean retune = false;
                if (gamepad1.dpadUpWasPressed())    { gain *= TUNE_STEP; retune = true; }
                if (gamepad1.dpadDownWasPressed())  { gain /= TUNE_STEP; retune = true; }
                if (gamepad1.rightBumperWasPressed()) { rate *= TUNE_STEP; retune = true; }
                if (gamepad1.leftBumperWasPressed())  { rate /= TUNE_STEP; retune = true; }
                if (gamepad1.yWasPressed()) {
                    errorSign = -errorSign;
                    RobotLog.ii(LOG_TAG, "TUNE errorSign=%+.0f", errorSign);
                }

                if (retune) {
                    // YawAim holds gain and rate final, so changing them means a new one.
                    // Seed it at the current commanded angle to avoid a jump.
                    double hold = yawAim == null ? positionToAngle(position) : yawAim.commandedDegrees();
                    yawAim = buildAim(hold, gain, rate);
                    RobotLog.ii(LOG_TAG, "TUNE gain=%.4f rate=%.2f", gain, rate);
                }

                if (yawAim != null) {
                    // Tag not visible -> targetFresh false -> YawAim holds its command.
                    double errorDeg = tagVisible ? errorSign * tx : Double.NaN;
                    position = clamp(yawAim.update(errorDeg, dt, tagVisible));
                    yawServo.setPosition(position);

                    if (tagVisible) {
                        RobotLog.ii(LOG_TAG, "LOCK tx=%.3f err=%.3f cmdDeg=%.2f pos=%.4f gain=%.4f rate=%.2f",
                                tx, errorDeg, yawAim.commandedDegrees(), position, gain, rate);
                    }
                }

                telemetry.addLine("=== MODE: LOCK   (BACK returns to JOG) ===");
                telemetry.addLine("dpad UP/DOWN = gain   bumpers = rate   Y = flip sign");
                telemetry.addData("gain", "%.4f", gain);
                telemetry.addData("rate limit", "%.2f units/sec", rate);
                telemetry.addData("error sign", "%+.0f * tx", errorSign);
                if (yawAim != null) {
                    telemetry.addData("commanded", "%.2f units", yawAim.commandedDegrees());
                    if (yawAim.atLimit()) telemetry.addLine(">> COMMAND IS AT ITS LIMIT <<");
                }
                telemetry.addLine();
                telemetry.addLine("Raise the gain until it FIRST overshoots or hunts,");
                telemetry.addLine("then come back down to about 60% of that.");

            } else {
                // ===================== JOG: drive it by hand =====================

                // ---- HOLD TEST: is this a positional servo or a continuous one? ----
                if (gamepad1.dpadUpWasPressed() && !stepRunning) {
                    runHoldTest(yawServo, limelight);
                    position = 0.70;
                }

                // ---- CLIP TEST: does setPosition() really clip at 0..1? ----
                if (gamepad1.dpadDownWasPressed() && !stepRunning) {
                    runClipTest(yawServo, limelight);
                    position = 0.50;   // where runClipTest parks it
                }

                // ---- step test: measures how fast the servo really slews ----
                if (gamepad1.xWasPressed()) {
                    if (!stepRunning) {
                        stepStartPosition = position;
                        // Fling it to whichever end is further away.
                        position = (position > 0.5) ? POSITION_MIN : POSITION_MAX;
                        yawServo.setPosition(position);
                        stepTimer.reset();
                        stepRunning = true;
                        RobotLog.ii(LOG_TAG, "STEP_BEGIN from=%.4f to=%.4f",
                                stepStartPosition, position);
                    } else {
                        double seconds = stepTimer.seconds();
                        double travel = Math.abs(position - stepStartPosition);
                        stepRunning = false;
                        if (seconds > 0.01 && travel > 0.01) {
                            // 1.0 of servo travel == 100 units, so this is units/sec.
                            double unitsPerSec = travel * 100.0 / seconds;
                            RobotLog.ii(LOG_TAG,
                                    "STEP_END travel=%.4f seconds=%.3f measured=%.2f units/sec "
                                            + "SUGGESTED_YAW_MAX_DEG_PER_SECOND=%.2f",
                                    travel, seconds, unitsPerSec, unitsPerSec * RATE_HEADROOM);
                        } else {
                            RobotLog.ii(LOG_TAG, "STEP_END discarded travel=%.4f seconds=%.3f",
                                    travel, seconds);
                        }
                    }
                }

                // Jog is locked out while a step test is in flight, otherwise the
                // measured travel would include whatever you jogged mid-flight.
                if (!stepRunning) {
                    // Time-based jog. Holding a button moves at a steady rate rather than
                    // "once per loop", which would be unpredictably fast.
                    double jogRate = 0.0;
                    if (gamepad1.dpad_left) jogRate -= FINE_RATE;
                    if (gamepad1.dpad_right) jogRate += FINE_RATE;
                    if (gamepad1.left_bumper) jogRate -= COARSE_RATE;
                    if (gamepad1.right_bumper) jogRate += COARSE_RATE;

                    position = clamp(position + jogRate * dt);
                    yawServo.setPosition(position);
                    telemetry.addData("yaw servo current pos", yawServo.getPosition());

                }

                // ---- automatic sampling: log whenever we have moved far enough AND can
                // see the tag. Writes to the robot log so nothing is copied by hand. ----
                boolean movedEnough = Double.isNaN(lastSampledPosition)
                        || Math.abs(position - lastSampledPosition) >= SAMPLE_SPACING;
                if (tagVisible && movedEnough) {
                    // raw= is the one the travel fit uses; pos= is what was commanded.
                    RobotLog.ii(LOG_TAG, "SAMPLE pos=%.4f raw=%.4f tx=%.3f tag=%d",
                            position, rawNow, tx, tagId);
                    lastSampledPosition = position;
                    sampleCount++;
                }

                // ---- marks ----
                if (gamepad1.yWasPressed()) {
                    markZero = position;
                    RobotLog.ii(LOG_TAG, "MARK_ZERO pos=%.4f raw=%.4f (turret called straight ahead)",
                            position, rawNow);
                }
                if (gamepad1.aWasPressed()) {
                    markRight = position;
                    RobotLog.ii(LOG_TAG, "MARK_RIGHT pos=%.4f", position);
                }
                if (gamepad1.bWasPressed()) {
                    markLeft = position;
                    RobotLog.ii(LOG_TAG, "MARK_LEFT pos=%.4f", position);
                }

                telemetry.addLine("=== MODE: JOG   (BACK switches to LOCK) ===");
                telemetry.addLine("dpad L/R = fine, bumpers = coarse, X = step test");
                telemetry.addLine("dpad UP = HOLD test (positional or continuous?)");
                telemetry.addLine("dpad DOWN = CLIP test (does 0..1 really clip?)");
                if (stepRunning) {
                    telemetry.addLine(">> STEP TEST RUNNING - press X the instant it STOPS <<");
                    telemetry.addData("elapsed", "%.2f s", stepTimer.seconds());
                }
                telemetry.addData("samples logged", sampleCount);
                telemetry.addLine();
                telemetry.addLine("=== MARKS ===");
                telemetry.addData("Y zero (ahead)", fmt(markZero));
                telemetry.addData("A right limit", fmt(markRight));
                telemetry.addData("B left limit", fmt(markLeft));
            }

            // ---- shared telemetry ----
            telemetry.addLine();
            telemetry.addData("servo position", "%.4f", position);
            telemetry.addData("pwm range", pwmStatus);
            if (position <= POSITION_MIN || position >= POSITION_MAX) {
                telemetry.addLine(">> END OF SERVO TRAVEL - " + pwmStatus + " <<");
                telemetry.addLine("   This is the HARDWARE limit, not a software cap.");
                telemetry.addLine("   setPosition() clips to 0..1 inside the SDK regardless.");
                telemetry.addLine("   If the turret still turns BY HAND, that is gearing.");
            }

            telemetry.addLine();
            if (limelight == null) {
                telemetry.addLine("NO LIMELIGHT - angle cannot be measured, LOCK will not work");
            } else if (!tagVisible) {
                telemetry.addLine("NO TAG IN VIEW - nothing to sample or chase");
            } else {
                telemetry.addData("tx (deg)", "%.2f", tx);
                telemetry.addData("tag id", tagId);
            }

            telemetry.addLine();
            telemetry.addLine("=== scaleRange (GAMEPAD 2) ===");
            telemetry.addData("state", scaleOn ? "ON" : "OFF - raw travel, correct for measuring");
            telemetry.addData("centre / half", "%.4f / %.4f", scaleCentre, scaleHalf);
            telemetry.addData("window", "scaleRange(%.4f, %.4f)", scaleLo, scaleHi);
            telemetry.addData("implies total travel", "%.1f deg", 90.0 / scaleHalf);
            telemetry.addData("raw position now", "%.4f", rawNow);
            if (scaleOn) {
                telemetry.addLine("0.0 = -90, 0.5 = straight ahead, 1.0 = +90");
            } else {
                telemetry.addLine("X(gp2)=on/off  dpadUD=half  dpadLR=centre");
                telemetry.addLine("Y(gp2)=centre here   A(gp2)=reset");
            }
            if (scaleHalf >= Math.min(scaleCentre, 1.0 - scaleCentre) - 1e-9) {
                telemetry.addLine(">> WINDOW IS AT THE EDGE OF TRAVEL <<");
                telemetry.addLine("   Cannot widen further without re-centring.");
            }

            telemetry.addLine();
            telemetry.addLine("Pull the data with:  adb logcat -d | grep turretCal");

            telemetry.update();
        }

        RobotLog.ii(LOG_TAG, "END samples=%d zero=%.4f right=%.4f left=%.4f gain=%.4f rate=%.2f sign=%+.0f",
                sampleCount, markZero, markRight, markLeft, gain, rate, errorSign);

        if (limelight != null) limelight.stop();
    }

    /** Single tx reading, or NaN when no tag is in view. */
    private static double readTx(Limelight3A limelight) {
        if (limelight == null) return Double.NaN;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return Double.NaN;
        java.util.List<LLResultTypes.FiducialResult> fids = result.getFiducialResults();
        if (fids == null || fids.isEmpty()) return Double.NaN;
        return fids.get(0).getTargetXDegrees();
    }

    /**
     * HOLD TEST - commands ONE position, lets go, and watches for five seconds.
     *
     * A positional servo parks and stays. A continuous-rotation servo treats the same
     * command as a SPEED and keeps turning. If tx marches steadily in one direction
     * with no input, the turret is continuous and YawAim is the wrong controller.
     */
    private void runHoldTest(Servo yawServo, Limelight3A limelight) {
        final double holdAt = 0.70;
        RobotLog.ii(LOG_TAG, "HOLD_BEGIN pos=%.4f (hands off for 5s)", holdAt);
        yawServo.setPosition(holdAt);

        double first = Double.NaN, last = Double.NaN;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 5.0) {
            double tx = readTx(limelight);
            if (!Double.isNaN(tx)) {
                if (Double.isNaN(first)) first = tx;
                last = tx;
            }
            RobotLog.ii(LOG_TAG, "HOLD t=%.2f tx=%.3f", t.seconds(), tx);

            telemetry.addLine("=== HOLD TEST RUNNING - HANDS OFF ===");
            telemetry.addData("commanded", "%.2f", holdAt);
            telemetry.addData("elapsed", "%.1f s", t.seconds());
            telemetry.addData("tx now", Double.isNaN(tx) ? "no tag" : String.format("%.2f", tx));
            telemetry.addLine("Drifting steadily = CONTINUOUS. Still = POSITIONAL.");
            telemetry.update();
            sleep(100);
        }

        double drift = (Double.isNaN(first) || Double.isNaN(last)) ? Double.NaN : last - first;
        String verdict;
        if (Double.isNaN(drift)) verdict = "NO TAG - judge it by eye instead";
        else if (Math.abs(drift) > 5.0) verdict = "CONTINUOUS ROTATION - YawAim is the WRONG controller";
        else verdict = "POSITIONAL - it holds, YawAim is correct";
        RobotLog.ii(LOG_TAG, "HOLD_END drift=%.3f deg over 5s -> %s", drift, verdict);
    }

    /**
     * CLIP TEST - proves whether setPosition() really clips at 0..1.
     *
     * Commands a value below 0 and then exactly 0, measuring tx at each. If the SDK
     * clips, the turret sits in the SAME place both times and the two readings match.
     * If it does NOT clip, the turret moves further on the negative command and the
     * readings differ - in which case the clamp really was the limit and I was wrong.
     */
    private void runClipTest(Servo yawServo, Limelight3A limelight) {
        // 1.x group first: the tag is most likely in view at that end.
        final double[] probes = {1.00, 1.50, 1.00, 0.00, -0.50, 0.00};
        RobotLog.ii(LOG_TAG, "CLIP_BEGIN probing below 0 and above 1");

        for (double probe : probes) {
            if (!opModeIsActive()) break;
            yawServo.setPosition(probe);

            telemetry.addLine("=== CLIP TEST RUNNING - HANDS OFF ===");
            telemetry.addData("commanding", "%.2f", probe);
            telemetry.addLine("Watch the turret: does it move FURTHER past the end?");
            telemetry.update();

            sleep(1200);   // let it travel and settle

            // Several readings, because ONE reading cannot tell a turret that moved
            // from a camera that switched to a different tag. The tag id is logged
            // for exactly that reason - comparing tx across two different tags is
            // meaningless, and tags 35 and 37 are both visible from here.
            double sum = 0;
            int n = 0, tagId = -1;
            boolean mixedTags = false;
            for (int i = 0; i < 5 && opModeIsActive(); i++) {
                LLResult result = (limelight == null) ? null : limelight.getLatestResult();
                if (result != null && result.isValid()) {
                    java.util.List<LLResultTypes.FiducialResult> fids = result.getFiducialResults();
                    if (fids != null && !fids.isEmpty()) {
                        LLResultTypes.FiducialResult fid = fids.get(0);
                        if (tagId != -1 && fid.getFiducialId() != tagId) mixedTags = true;
                        tagId = fid.getFiducialId();
                        sum += fid.getTargetXDegrees();
                        n++;
                    }
                }
                sleep(60);
            }

            RobotLog.ii(LOG_TAG,
                    "CLIP commanded=%.2f reported=%.4f tx=%.3f tag=%d n=%d%s",
                    probe, yawServo.getPosition(), (n == 0 ? Double.NaN : sum / n),
                    tagId, n, mixedTags ? " MIXED_TAGS" : "");
        }

        yawServo.setPosition(0.50);
        RobotLog.ii(LOG_TAG, "CLIP_END - compare 1.00 vs 1.50 ONLY when the tag id matches");
    }

    /** YawAim holds gain and rate final, so retuning means building a new one. */
    private static YawAim buildAim(double startDeg, double gain, double rate) {
        double seed = Math.max(YAW_MIN, Math.min(YAW_MAX, startDeg));
        return new YawAim(YAW_MIN, YAW_MAX, SERVO_AT_MIN, SERVO_AT_MAX, seed, gain, rate);
    }

    /** Servo position -> angle, using the same linear map YawAim uses internally. */
    private static double positionToAngle(double pos) {
        double span = SERVO_AT_MAX - SERVO_AT_MIN;
        return YAW_MIN + (pos - SERVO_AT_MIN) / span * (YAW_MAX - YAW_MIN);
    }

    private static String fmt(double v) {
        return Double.isNaN(v) ? "not set" : String.format("%.4f", v);
    }

    private static double clamp(double value) {
        return Math.max(POSITION_MIN, Math.min(POSITION_MAX, value));
    }
}
