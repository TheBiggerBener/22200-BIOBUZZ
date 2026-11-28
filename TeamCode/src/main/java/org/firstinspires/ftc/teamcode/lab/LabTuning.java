package org.firstinspires.ftc.teamcode.lab;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * The numbers for the "Lab Bench" OpMode. Change them LIVE from a browser while it runs:
 *
 *   Panels:        http://192.168.43.1:8001      (Configurables)
 *   FTC Dashboard: http://192.168.43.1:8080/dash (Configuration)
 *
 * Live edits are temporary. They vanish when the robot is switched off or restarted, so when
 * you find a value you like, WRITE IT DOWN and put it in the real robot code.
 *
 * Nothing moves until you turn on its ENABLED switch.
 */
@Configurable
@Config
public class LabTuning {
    // ================= TURRET (Axon MINI MK2 servo) =================
    // The bench looks for a servo named "yaw" first, then "turret" - same as the robot code.
    public static boolean TURRET_ENABLED    = false; // true = the servo goes to TURRET_POSITION
    public static double  TURRET_POSITION   = 0.5;   // 0.0 - 1.0
    public static double  TURRET_MIN        = 0.0;   // the bench never commands below this...
    public static double  TURRET_MAX        = 1.0;   // ...or above this. Find your safe ends here.
    public static boolean TURRET_FULL_RANGE = false; // true = 500-2500 us signal (the Axon's full travel).
                                                     // Positions mean something different after this,
                                                     // so find your limits again. Stays on until restart.
    public static String  TURRET_FEEDBACK_NAME = "turretFeedback"; // analog port for the Axon's 4th wire, if wired

    // ================= SHOOTER (flywheels) =================
    // Motors "launcherMotor" (front) and "launcherMotor2" (rear), speed held by the motor controller.
    public static boolean SHOOTER_ENABLED       = false; // true = the wheels SPIN. Stand clear.
    public static double  SHOOTER_FRONT_RPM     = 0.0;   // wheel-motor RPM you are asking for
    public static double  SHOOTER_REAR_RPM      = 0.0;
    public static boolean SHOOTER_REAR_REVERSED = true;  // the teleop spins the rear wheel the other way
    public static double  SHOOTER_MAX_RPM       = 3000.0; // the bench will not ask for more than this (hard cap 6000)
    public static boolean SHOOTER_USE_PIDF      = false; // true = apply the P and F below to both motors
    public static double  SHOOTER_P             = 430.0; // same starting values as the autonomous code
    public static double  SHOOTER_F             = 14.8;

    // ================= LIMELIGHT (AprilTags) =================
    public static int LIMELIGHT_PIPELINE = 8;   // the AprilTag pipeline number on the camera
    public static int WATCH_TAG_ID       = -1;  // -1 = report the first tag seen; or one tag id, e.g. 30
}
