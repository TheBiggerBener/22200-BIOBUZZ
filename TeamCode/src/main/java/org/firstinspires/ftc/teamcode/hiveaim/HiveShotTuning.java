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
    public static String  SHOT_TABLE       = "24:1500, 48:1800, 72:2100";
    public static boolean USE_TABLE        = false;  // false = always use the hand-picked speed. Turn on once the table is real.
    public static double  MANUAL_SPEED     = 1500;   // starting hand-picked speed, ticks per second (dpad up/down changes it)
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
    public static double RANGE_FILTER      = 0.3;    // 0..1: how much of each new distance reading to believe
    public static double RANGE_HOLD_SEC    = 1.0;    // keep using the last distance this long after losing the tags

    // ---------------- when is it ready ----------------
    public static boolean REQUIRE_AIM      = true;   // false = fire without the turret being on the hive
    public static double AIM_TOL_DEG       = 3.0;    // the hive must be within this of the middle of the picture
    public static double AIM_SEEN_SEC      = 0.3;    // ...and seen this recently
    public static double READY_FRAC        = 0.05;   // both wheels within 5% of the wanted speed
    public static double READY_DWELL_SEC   = 0.10;   // ...and staying there this long
    public static double PAUSE_FRAC        = 0.10;   // while firing: pause the feed if a wheel sags 10% below

    // ---------------- the parts ----------------
    // GUESSED from LlDrivemode (it starts the servo at 0.27 and toggles to 0.0). Swap if backwards.
    public static double BLOCKER_BLOCK_POS = 0.0;   // blocker in the way: balls cannot go up
    public static double BLOCKER_OPEN_POS  = 0.27;    // blocker out of the way
    public static double BLOCKER_OPEN_SEC  = 0.15;   // wait this long after opening before feeding
    public static double FEED_SPEED        = 2800;   // intake speed while feeding, ticks per second
    public static double COLLECT_SPEED     = 2800;   // intake speed while collecting (blocker closed)
}
