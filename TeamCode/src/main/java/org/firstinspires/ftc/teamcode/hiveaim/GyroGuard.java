package org.firstinspires.ftc.teamcode.hiveaim;

import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Keeps a usable heading when the Control Hub's gyro drops out.
 *
 * WHY THIS EXISTS: the gyro inside newer Control Hubs (the BHI260AP) is known to stop answering
 * part-way through a run, usually after a static shock, sometimes after a dip in battery voltage.
 * REV documents it. When it happens the SDK does not raise an error: it quietly reports a heading
 * of exactly zero (and logs "Failed to retrieve valid quaternion"). Code that trusts that zero
 * swings the turret by however far the robot had turned.
 *
 * WHAT THIS DOES:
 *   1. Spots a dropout at once. Yaw, pitch and roll all reading exactly 0.0 is not something a
 *      real robot produces, so that reading is never passed on.
 *   2. HOLDS the last good heading while the gyro is out, so nothing jumps. The camera keeps
 *      correcting the aim, just more slowly.
 *   3. Tries to restart the gyro by itself every few seconds (and whenever the driver asks).
 *   4. When the gyro comes back its numbers start from somewhere new, so the heading is
 *      stitched on to where it left off.
 *
 * It cannot know how far the robot turned WHILE the gyro was out. The camera fixes that as soon
 * as it sees the hive again.
 */
public final class GyroGuard {
    private static final String LOG_TAG = "hiveAim";
    private static final int DEAD_AFTER_LOOPS = 10;   // this many zero readings in a row = out

    private final IMU imu;
    private final IMU.Parameters parameters;

    private double offset = 0;        // added to the gyro's yaw to give a continuous heading
    private double lastGood = 0;      // the last heading handed out
    private int zeroLoops = 0;
    private boolean out = false;
    private double lastRestartTime = -100;
    private int dropouts = 0, restarts = 0;
    private double lastRestartMs = 0;
    private double yaw = 0, pitch = 0, roll = 0;

    /** imu may be null (no gyro configured): heading() then always returns 0. */
    public GyroGuard(IMU imu, IMU.Parameters parameters) {
        this.imu = imu;
        this.parameters = parameters;
    }

    /** Call once per loop. Returns the heading in degrees, left positive, never the false zero. */
    public double heading(double now) {
        if (imu == null) return 0;
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        yaw = a.getYaw(AngleUnit.DEGREES);
        pitch = a.getPitch(AngleUnit.DEGREES);
        roll = a.getRoll(AngleUnit.DEGREES);

        boolean falseZero = yaw == 0 && pitch == 0 && roll == 0;
        if (falseZero) {
            zeroLoops++;
            if (!out && zeroLoops >= DEAD_AFTER_LOOPS) {
                out = true;
                dropouts++;
                RobotLog.ww(LOG_TAG, "GYRO_OUT #%d: holding heading %.1f", dropouts, lastGood);
            }
            if (out && HiveAimTuning.GYRO_AUTO_RESTART
                    && now - lastRestartTime >= Math.max(1.0, HiveAimTuning.GYRO_RESTART_EVERY_SEC)) {
                restart(now);
            }
            return lastGood;                         // hold; never pass the zero on
        }

        if (out) {
            // Back. Whatever the yaw now reads, make the heading carry on from where it stopped.
            offset = lastGood - yaw;
            out = false;
            RobotLog.ww(LOG_TAG, "GYRO_BACK after %d restarts, heading continues from %.1f", restarts, lastGood);
        }
        zeroLoops = 0;
        lastGood = offset + yaw;
        return lastGood;
    }

    /** Restart the gyro now. Safe to call from a driver button. Takes a moment. */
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

    public boolean isOut()        { return out; }
    public int dropouts()         { return dropouts; }
    public int restarts()         { return restarts; }
    public double lastRestartMs() { return lastRestartMs; }
    public double rawYaw()        { return yaw; }
    public double rawPitch()      { return pitch; }
    public double rawRoll()       { return roll; }
}
