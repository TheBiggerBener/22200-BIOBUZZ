package org.firstinspires.ftc.teamcode.lab;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * The numbers for the "Lab Test Controller" OpMode. Change them LIVE from a browser while it runs:
 *
 *   Panels:        http://192.168.43.1:8001      (Configurables)
 *   FTC Dashboard: http://192.168.43.1:8080/dash (Configuration)
 *
 * The starting values are copied from the teleop (LlDrivemode), so the controller feels the same.
 * Live edits are temporary. When you find a value you like, WRITE IT DOWN and put it in the
 * real robot code.
 */
@Configurable
@Config
public class LabControllerTuning {
    // ================= SHOOTER (gamepad 2 bumpers, d-pad, left stick) =================
    // Speeds are in encoder TICKS PER SECOND, the same unit the teleop uses.
    public static double  SHOOTER_START_VELOCITY = 1500.0; // speed when the OpMode starts
    public static double  PRESET_DPAD_LEFT       = 2100.0;
    public static double  PRESET_DPAD_RIGHT      = 1800.0;
    public static double  PRESET_DPAD_DOWN       = 1500.0;
    public static double  SPEED_STICK_STEP       = 20.0;   // left stick: added every loop while pushed
    public static double  SHOOTER_MAX_VELOCITY   = 2800.0; // the bench will not ask for more than this
    public static double  REVERSE_POWER          = 1.0;    // left bumper: run backwards at this power
    public static boolean SHOOTER_REAR_FLIP      = false;  // false = rear wheel as in LlDrivemode,
                                                           // true = the other way (as in gTurret)
    public static boolean SHOOTER_USE_PIDF       = false;  // true = apply the P and F below to both motors
    public static double  SHOOTER_P              = 430.0;
    public static double  SHOOTER_F              = 14.8;

    // ================= INTAKE (gamepad 2 triggers) =================
    public static double INTAKE_MAX_VELOCITY = 2800.0; // ticks per second at full trigger

    // ================= GARDEN and TRAP servos (gamepad 2 X and B) =================
    public static double GARDEN_POSITION_A = 0.4;
    public static double GARDEN_POSITION_B = 1.0;
    public static double TRAP_POSITION_A   = 0.15;
    public static double TRAP_POSITION_B   = 0.8;

    // ================= TURRET (gamepad 2 right stick, Y) =================
    // The turret does not move until you press Y or push the right stick.
    public static double TURRET_START = 0.5;  // Y sends the turret here
    public static double TURRET_MIN   = 0.0;  // the stick never goes below this...
    public static double TURRET_MAX   = 1.0;  // ...or above this
    public static double TURRET_RATE  = 0.25; // servo travel per second at full stick

    // ================= LIMELIGHT (AprilTags, read only) =================
    public static int LIMELIGHT_PIPELINE = 8;
    public static int WATCH_TAG_ID       = -1; // -1 = report the first tag seen
}
