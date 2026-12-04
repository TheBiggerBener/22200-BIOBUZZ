package org.firstinspires.ftc.teamcode.hiveaim;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * Numbers for the "Hive Aim" OpMode. Change them LIVE in Panels (http://192.168.43.1:8001,
 * Configurables) or FTC Dashboard (http://192.168.43.1:8080/dash, Configuration).
 * Live edits vanish when the robot restarts: write good values down and put them here.
 */
@Configurable
@Config
public class HiveAimTuning {
    // ---------------- which tags ----------------
    // The tags on the hive we are aiming at, in order along the row. All of them count as ONE
    // target, so it does not matter which face the camera happens to see.
    public static String  HIVE_TAGS      = "30,31,32,33";
    // true = aim at the middle of the row (worked out from whichever tags are visible).
    // false = aim at the visible tag nearest the middle of the picture.
    public static boolean AIM_AT_CENTER  = true;

    // ---------------- the turret servo ----------------
    public static double DEG_PER_POS       = 101.1; // degrees the turret turns for servo 0 -> 1 (measured 12-02)
    public static double POS_SIGN          = 1.0;   // +1: a bigger servo number turns the turret LEFT (counter-clockwise)
    public static double TX_SIGN           = -1.0;  // -1: a tag right of centre means "turn right". Flip if it aims AWAY.
    public static double MIN_POS           = 0.0;   // the turret is never sent below this...
    public static double MAX_POS           = 1.0;   // ...or above this
    // How the servo really moves. The code uses these to work out where the turret WAS when each
    // camera picture was taken. Measured 12-02: full travel in 0.68 s, about 150 degrees a second.
    public static double SERVO_DEG_PER_SEC = 150.0;
    public static double SERVO_DEAD_SEC    = 0.05;  // delay before the servo starts to move after a command

    // ---------------- aiming ----------------
    public static double FILTER        = 0.2;   // 0..1: how much each new picture corrects the aim. Lower = calmer.
    public static double JUMP_DEG      = 15.0;  // a correction bigger than this replaces the aim outright
    public static double HOLD_DEG      = 1.0;   // robot not turning: leave the turret alone until the aim is off by this much
    public static double MAX_TURRET_DEG_PER_SEC = 120.0; // the turret is never asked to move faster than this (servo max is about 150)
    public static double DEADBAND_DEG  = 0.15;  // while the robot IS turning: ignore changes smaller than this
    public static double LOOKAHEAD_SEC = 0.05;  // while the robot turns: turret trails -> raise, runs ahead -> lower

    // ---------------- robot turning (the gyro) ----------------
    public static boolean USE_HEADING  = true;  // false = ignore the gyro (aim only from the camera)
    public static double  YAW_WINDOW_SEC = 0.08; // turning speed is measured over this long. Longer = calmer, slower to react.
    public static double  YAW_RATE_FLOOR = 8.0;  // deg/s: slower than this counts as "not turning"
    public static double  HEADING_SIGN = 1.0;   // flip to -1 if the turret turns the WRONG way when the robot spins

    // ---------------- driver ----------------
    public static double NUDGE_DEG_PER_SEC = 40.0;
    public static double LOG_HZ = 10.0;            // log lines per second while aiming. Set to 50 when a coach is diagnosing. // gamepad 2 left stick: move the aim by hand
}
