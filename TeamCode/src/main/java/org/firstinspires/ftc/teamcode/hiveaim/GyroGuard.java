package org.firstinspires.ftc.teamcode.hiveaim;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;

/**
 * Gives the robot's heading, and keeps it usable when a gyro drops out.
 *
 * WHY THIS EXISTS: the gyro inside newer Control Hubs (the BHI260AP) is known to stop answering
 * part-way through a run, usually after a static shock, sometimes after a dip in battery voltage.
 * REV documents it. When it happens the SDK does not raise an error: it quietly reports a heading
 * of exactly zero (and logs "Failed to retrieve valid quaternion"). Code that trusts that zero
 * swings the turret by however far the robot had turned.
 *
 * WHAT THIS DOES:
 *   1. Uses the goBILDA Pinpoint's gyro when the robot has one. It is a separate chip that does
 *      not have this fault. (Duck Tape aim from theirs.)
 *   2. Falls back to the Control Hub's gyro if there is no Pinpoint or it stops giving numbers.
 *   3. Spots a Control Hub dropout at once (yaw, pitch and roll all exactly 0.0 is not something
 *      a real robot produces), HOLDS the heading so nothing jumps, and restarts that gyro every
 *      few seconds or when the driver asks.
 *
 * HOW: the heading handed out is built from CHANGES in whichever gyro is in use, added up. So
 * switching gyros, or one coming back from a dropout with new numbers, never makes it jump.
 *
 * It cannot know how far the robot turned while NO gyro was working. The camera fixes that as
 * soon as it sees the hive again.
 */
public final class GyroGuard {
    private static final String LOG_TAG = "hiveAim";
    private static final int DEAD_AFTER_LOOPS = 10;   // this many zero readings in a row = out
    private static final double GLITCH_DEG = 90;      // no robot turns this far in one loop

    private final IMU imu;
    private final IMU.Parameters parameters;
    private final GoBildaPinpointDriver pinpoint;

    private double heading = 0;               // the continuous heading handed out
    private double prevHub = Double.NaN;      // last hub yaw used (NaN = start a new stitch)
    private double prevPin = Double.NaN;      // last Pinpoint heading used
    private String source = "none";
    private int zeroLoops = 0, pinBadLoops = 0;
    private boolean out = false;
    private double lastRestartTime = -100;
    private int dropouts = 0, restarts = 0;
    private double lastRestartMs = 0;
    private double yaw = 0, pitch = 0, roll = 0;

    /** Control Hub gyro only. imu may be null (no gyro configured): heading() then stays 0. */
    public GyroGuard(IMU imu, IMU.Parameters parameters) {
        this(imu, parameters, null);
    }

    /** Pinpoint first, Control Hub gyro as the backup. Either may be null. */
    public GyroGuard(IMU imu, IMU.Parameters parameters, GoBildaPinpointDriver pinpoint) {
        this.imu = imu;
        this.parameters = parameters;
        this.pinpoint = pinpoint;
    }

    /** Call once per loop. Returns the heading in degrees, left positive, never a false zero. */
    public double heading(double now) {
        // ---- 1. the Pinpoint, if there is one and it is giving sensible numbers ----
        if (pinpoint != null && HiveAimTuning.USE_PINPOINT) {
            double p = Double.NaN;
            try {
                pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);
                p = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
            } catch (RuntimeException e) {
                p = Double.NaN;
            }
            // An unplugged Pinpoint reads exactly 0 for ever; a working one sitting still at 0
            // also does, and then using the hub gyro instead costs nothing.
            boolean bad = Double.isNaN(p) || Double.isInfinite(p) || p == 0;
            pinBadLoops = bad ? pinBadLoops + 1 : 0;
            if (pinBadLoops < DEAD_AFTER_LOOPS) {
                if (!bad) {
                    if (!Double.isNaN(prevPin) && Math.abs(p - prevPin) < GLITCH_DEG) heading += p - prevPin;
                    prevPin = p;
                }
                prevHub = Double.NaN;
                out = false;
                zeroLoops = 0;
                setSource("pinpoint");
                return heading;
            }
            prevPin = Double.NaN;        // fall through to the hub gyro
        }

        // ---- 2. the Control Hub's gyro ----
        if (imu == null) { setSource("none"); return heading; }
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        yaw = a.getYaw(AngleUnit.DEGREES);
        pitch = a.getPitch(AngleUnit.DEGREES);
        roll = a.getRoll(AngleUnit.DEGREES);
        setSource("hub");

        boolean falseZero = yaw == 0 && pitch == 0 && roll == 0;
        if (falseZero) {
            zeroLoops++;
            if (!out && zeroLoops >= DEAD_AFTER_LOOPS) {
                out = true;
                dropouts++;
                prevHub = Double.NaN;
                RobotLog.ww(LOG_TAG, "GYRO_OUT #%d: holding heading %.1f", dropouts, heading);
            }
            if (out && HiveAimTuning.GYRO_AUTO_RESTART
                    && now - lastRestartTime >= Math.max(1.0, HiveAimTuning.GYRO_RESTART_EVERY_SEC)) {
                restart(now);
            }
            return heading;                          // hold; never pass the zero on
        }

        if (out) {
            out = false;
            RobotLog.ww(LOG_TAG, "GYRO_BACK after %d restarts, heading continues from %.1f", restarts, heading);
        }
        zeroLoops = 0;
        if (!Double.isNaN(prevHub)) {
            double change = yaw - prevHub;
            while (change > 180) change -= 360;
            while (change < -180) change += 360;
            if (Math.abs(change) < GLITCH_DEG) heading += change;
        }
        prevHub = yaw;
        return heading;
    }

    private void setSource(String s) {
        if (!s.equals(source)) {
            RobotLog.ww(LOG_TAG, "GYRO_SOURCE %s -> %s at heading %.1f", source, s, heading);
            source = s;
        }
    }

    /** Restart the Control Hub gyro now. Safe to call from a driver button. Takes a moment. */
    public void restart(double now) {
        if (imu == null) return;
        long start = System.nanoTime();
        try {
            imu.initialize(parameters);
        } catch (RuntimeException e) {
            RobotLog.ww(LOG_TAG, "GYRO restart threw %s", e.getClass().getSimpleName());
        }
        lastRestartMs = (System.nanoTime() - start) / 1e6;
        lastRestartTime = now;
        restarts++;
        RobotLog.ww(LOG_TAG, "GYRO_RESTART #%d took %.0f ms", restarts, lastRestartMs);
    }

    /** "pinpoint", "hub" or "none": which gyro the heading is coming from right now. */
    public String source()        { return source; }
    public boolean isOut()        { return out; }
    public int dropouts()         { return dropouts; }
    public int restarts()         { return restarts; }
    public double lastRestartMs() { return lastRestartMs; }
    public double rawYaw()        { return yaw; }
    public double rawPitch()      { return pitch; }
    public double rawRoll()       { return roll; }
}
