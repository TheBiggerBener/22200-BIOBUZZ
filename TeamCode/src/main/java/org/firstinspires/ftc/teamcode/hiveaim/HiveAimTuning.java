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
    // One group per FACE of the hive, groups separated by ";". The camera only ever sees one face.
    public static String  HIVE_TAGS      = "30,31,32,33; 34,35,36,37";   // the Hive Aim test mode uses this one
    public static String  HIVE_TAGS_RED  = "30,31,32,33; 34,35,36,37";   // the RED hive: 30-33 far-side cell, 34-37 audience-side cell (manual 9.9, Figure 9-17)
    public static String  HIVE_TAGS_BLUE = "38,39,40,41; 42,43,44,45";   // the BLUE hive: 38-41 audience-side cell, 42-45 far-side cell
    // true = aim at the middle of the row (worked out from whichever tags are visible).
    // false = aim at the visible tag nearest the middle of the picture.
    public static boolean AIM_AT_CENTER  = true;
    // Balls landing LEFT or RIGHT of the hive middle while the aim is locked: change this.
    // It is where the hive should sit in the picture, in degrees. + = hive right of the picture centre.
    public static double  AIM_TRIM_DEG   = 0.0;

    // ---------------- the turret servo ----------------
    public static double DEG_PER_POS       = 130.0; // degrees the turret turns for servo 0 -> 1. Checked against the gyro
                                                    // on 12-03 (80 settled readings, fit 0.994): 1.29 x the earlier 101.1.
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
    public static double TURN_CALM_DEG_PER_SEC = 40.0; // while the robot turns this fast the camera counts half as much; faster, less still
    public static double JUMP_DEG      = 15.0;  // a correction bigger than this replaces the aim outright
    public static double HOLD_DEG      = 1.0;   // the aim must shift by this much before the turret starts to follow
    public static double FOLLOW_SEC    = 0.4;   // then it keeps following until nothing has shifted for this long
    public static double MAX_TURRET_DEG_PER_SEC = 150.0; // the turret is never asked to move faster than this (servo max is about 150)
    public static double DEADBAND_DEG  = 0.15;  // while following: ignore changes smaller than this
    public static double LOOKAHEAD_SEC = 0.06;  // aim this far ahead of the robot's turn, to cover the servo's delay.
                                                // Turret trails in a turn -> raise. Runs ahead or kicks at the end -> lower.

    // ---------------- robot turning (the gyro) ----------------
    // ON: with the hub set as "USB ports up" the gyro and the camera agree (12-03, 0.95).
    // false = aim from the camera alone (slower in turns, but needs no gyro).
    public static boolean USE_HEADING  = true;
    // The hub's gyro is known to drop out mid-run (static shock, voltage dip). GyroGuard holds
    // the heading through a dropout and restarts the gyro. If the restart makes the robot
    // hesitate while driving, set GYRO_AUTO_RESTART to false and use gamepad 2 BACK instead.
    // Take the heading from the goBILDA Pinpoint when the robot has one (the Control Hub gyro is
    // then only the backup). Set false to go back to the Control Hub gyro.
    public static boolean USE_PINPOINT           = true;
    public static boolean GYRO_AUTO_RESTART      = true;
    public static double  GYRO_RESTART_EVERY_SEC = 3.0;
    // How the Control Hub sits on the robot. Read when the OpMode is initialised (press INIT again
    // after changing). Each is one of: UP DOWN FORWARD BACKWARD LEFT RIGHT
    // Our hub stands on end: USB ports UP (coach checked 12-03). The logo cannot be seen, and for
    // turning left/right it does not matter which sideways direction it faces, only what is up.
    public static String  LOGO_FACING  = "FORWARD";  // which way the REV logo faces
    public static String  USB_FACING   = "UP";       // which way the USB ports point
    // KEEP FALSE. Asking this hub's gyro for its turning speed as well as its heading made every
    // heading read fail ("Failed to retrieve valid quaternion", 12-03): the heading went to zero
    // and the turret fell back to the camera alone. Left here only so it can be tried on other hardware.
    public static boolean USE_GYRO_RATE  = false;
    public static double  YAW_WINDOW_SEC = 0.04; // turning speed is measured over this long. Longer = calmer, later.
    public static double  YAW_SMOOTH     = 0.5;  // 0..1: how quickly the turning speed follows a change. Higher = quicker, noisier.
    public static double  YAW_RATE_FLOOR = 8.0;  // deg/s: slower than this counts as "not turning"
    public static double  HEADING_SIGN = 1.0;   // flip to -1 if the turret turns the WRONG way when the robot spins

    // ---------------- driver ----------------
    public static double NUDGE_DEG_PER_SEC = 40.0;
    public static double LOG_HZ = 10.0;            // log lines per second while aiming. Set to 50 when a coach is diagnosing. // gamepad 2 left stick: move the aim by hand
}
