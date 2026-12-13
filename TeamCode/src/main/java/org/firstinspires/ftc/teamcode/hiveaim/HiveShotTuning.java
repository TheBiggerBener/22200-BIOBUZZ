package org.firstinspires.ftc.teamcode.hiveaim;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * Numbers for the shooter loop ({@link HiveShot}). Change them LIVE in Panels or FTC Dashboard.
 * Live edits vanish when the robot restarts: write good values down and put them here.
 */
@Configurable
@Config
public class HiveShotTuning {
    // ---------------- the shot table ----------------
    // "distance in inches : wheel speed in ticks per second", one pair per measured spot.
    // THESE ARE PLACEHOLDERS, NOT MEASURED. Measure real ones: see "Hive Aim" telemetry,
    // gamepad 2 X writes the current distance and speed into the log as a SHOT_POINT.
    public static String  SHOT_TABLE       = "21:780, 28:800, 37.7:870, 49:920, 61.5:1050";
    public static boolean USE_TABLE        = true;  // false = always use the hand-picked speed. Turn on once the table is real.
    public static double  MANUAL_SPEED     = 900;   // starting hand-picked speed, ticks per second (dpad up/down changes it)
    public static double  MANUAL_STEP      = 20;

    // ---------------- distance from the camera ----------------
    // distance = (tag height - camera height) / tan(camera tilt + the tag's up/down angle)
    // MEASURE BOTH. While the camera height is 0 the distance is "unknown" and the table is not used.
    public static double CAMERA_HEIGHT_IN  = 15.5;    // centre of the lens above the floor
    public static double CAMERA_PITCH_DEG  = 35.4;    // how far the camera tilts UP from level
    public static double TAG_HEIGHT_IN     = 42.32;  // centre of the hive tags above the floor (from the field map)
    // To find the tilt without a protractor: put the robot a measured distance from the hive,
    // type that distance here, and read "camera tilt would be" in telemetry. 0 = off.
    public static double CAL_DISTANCE_IN   = 0.0;
    public static double RANGE_FILTER      = 0.05;    // 0..1: how much of each new distance reading to believe
    public static double RANGE_HOLD_SEC    = 1.0;    // keep using the last distance this long after losing the tags

    // ---------------- when is it ready ----------------
    public static boolean REQUIRE_AIM      = true;   // false = fire without the turret being on the hive
    public static double AIM_TOL_DEG       = 5.0;    // the hive must be within this of the middle of the picture
    public static double AIM_SEEN_SEC      = 0.3;    // ...and seen this recently
    public static double READY_FRAC        = 0.05;   // both wheels within 5% of the wanted speed (never tighter than READY_MIN_TPS)
    public static double READY_DWELL_SEC   = 0.05;   // ...and staying there this long
    public static double PAUSE_FRAC        = 0.07;   // while firing: pause the feed if a wheel sags this far below the wanted speed. 12-05: at 0.035 ordinary wobble paused it 15 times in 8 s

    // ---------------- the parts ----------------
    // GUESSED from LlDrivemode (it starts the servo at 0.27 and toggles to 0.0). Swap if backwards.
    public static double BLOCKER_BLOCK_POS = 0.0;   // blocker in the way: balls cannot go up
    public static double BLOCKER_OPEN_POS  = 0.27;    // blocker out of the way
    public static double BLOCKER_OPEN_SEC  = 0.15;   // wait this long after opening before feeding
    public static double FEED_SPEED        = 2800;   // intake speed while feeding, ticks per second
    public static double COLLECT_SPEED     = 2800;   // intake speed while collecting (blocker closed)

    // ---------------- added 12-05 from the shot-table session ----------------
    // The wheel speed reading moves in steps of 20, so "at speed" is never tighter than this.
    public static double READY_MIN_TPS     = 50;   // 12-05: the wheels settle 20-40 ABOVE the wanted speed; at 30 it kept waiting for them
    // Added to every speed from the table. Dpad up/down changes it while the table is in use.
    public static double TABLE_TRIM        = 0;
    // FAST RECOVERY: our own speed-control numbers for the shooter motors, so the wheels come
    // straight back to speed after a ball instead of overshooting. gamepad 2 START switches it.
    public static boolean FAST_RECOVERY    = true;
    public static double LAUNCHER_P        = 271.78;
    public static double LAUNCHER_I        = 0.5;     // small: only mops up the last few ticks of error
    public static double LAUNCHER_F        = 10;    // power per unit of speed. 12-05: at 12.66 the wheels sat at 720 when asked for 780

    // Drivers asked (12-05): ONLY gamepad 2 B moves the blocker. The trigger just runs the intake
    // (still held back until the wheels are at speed). false = the shooter loop opens it when firing.
    public static boolean BLOCKER_B_ONLY   = true;

    // INTAKE JAM GUARD (12-05: the battery dropped to 8 V while the intake ran). When the intake is
    // collecting against the closed blocker and its motors are nearly stopped, they pull their
    // full stall current for nothing. After INTAKE_STALL_SEC of that, ease off to a light push
    // until the trigger is let go.
    public static boolean INTAKE_STALL_GUARD = true;
    public static double INTAKE_STALL_FRAC   = 0.25;  // "nearly stopped" = slower than this share of the asked speed
    public static double INTAKE_STALL_SEC    = 0.4;
    public static double INTAKE_HOLD_POWER   = 0.2;   // the light push that keeps the balls in place

    // RAPID FIRE (drivers asked 12-05): once the wheels are close to speed, keep feeding. The feed
    // only stops if the wheels fall a long way (RAPID_PAUSE_FRAC) and starts again the moment they
    // are back in the ready band. Faster bursts; later balls in a burst can land a little short.
    // false = wait for the wheels to settle after every ball (most accurate, about 0.6 s a ball).
    public static boolean RAPID_FIRE        = true;
    public static double RAPID_PAUSE_FRAC   = 0.10;   // 12-12: was 0.30. The 12-06 match logs: balls left at 70-85% of the wanted speed in most bursts

    // OUR OWN WHEEL SPEED LOOP (12-12, see WheelLoop). true = our loop with battery compensation
    // and a full-power boost after each ball; false = the hub's built-in speed control (LAUNCHER_P/I/F).
    // Change it before INIT in the match teleop; the Hive Aim test mode switches it with START.
    public static boolean OWN_WHEEL_LOOP    = true;
    public static double WHEEL_KV           = 0.0006;  // power per tick/s at 12 V. From 12-05: hub F 18.5 held the speed (18.5/32767 per tick/s on a ~12.8 V battery)
    public static double WHEEL_KS           = 0.0;     // power just to get the wheels turning
    public static double WHEEL_KP           = 0.004;   // extra power per tick/s too slow (100 slow = +0.4)
    public static double WHEEL_BOOST_TPS    = 60;      // more than this too slow: full power until it is back
    public static double WHEEL_NOMINAL_V    = 12.0;

    // UNDER DEFENSE (12-13). Being shoved every second must not stop a burst for good.
    //  - during a burst the wanted speed is held unless the distance REALLY changes (a shove
    //    rocks the camera and the distance reading jumps even when the robot barely moved)
    //  - once a burst is going the aim may be AIM_KEEP_MULT times further off than to start one
    //  - a pause lasts at most MAX_PAUSE_SEC: then it fires if the wheels are at least
    //    FORCE_MIN_FRAC of the wanted speed (one slightly short ball beats four never fired)
    public static double BURST_RETARGET_TPS = 40;
    public static double AIM_KEEP_MULT      = 1.5;
    public static double MAX_PAUSE_SEC      = 0.3;
    public static double FORCE_MIN_FRAC     = 0.85;

    // HOW FAR OFF THE MIDDLE OF THE CELL A SHOT MAY BE. The cell opening is 20 in wide, so close in
    // the turret can be many degrees off and the ball still goes in. The aim is good enough when it
    // points within this many inches of the middle (never tighter than AIM_TOL_DEG).
    // 12-05: with a fixed 3 degrees, 95% of the "wheels ready but nothing shoots" moments were this check.
    public static double AIM_HALF_WIDTH_IN  = 6.0;

    /** Degrees the turret may be off the hive middle at this distance (inches; NaN = not known). */
    public static double aimTolDeg(double rangeIn) {
        if (Double.isNaN(rangeIn) || rangeIn <= 1) return AIM_TOL_DEG;
        return Math.max(AIM_TOL_DEG, Math.toDegrees(Math.atan(AIM_HALF_WIDTH_IN / rangeIn)));
    }
}
