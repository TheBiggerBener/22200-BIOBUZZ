package org.firstinspires.ftc.teamcode.lab;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.auto.TagDistance;

import java.util.List;

/**
 * Lab Test Controller: run the mechanisms from GAMEPAD 2 with the same buttons as the teleop,
 * while every number behind those buttons can be changed live in {@link LabControllerTuning}.
 * No driving.
 *
 * Gamepad 2 (same as LlDrivemode):
 *   right trigger / left trigger   intake in / out
 *   right bumper (hold)            spin the shooter at the current speed
 *   left bumper (hold)             run the shooter backwards
 *   d-pad left / right / down      speed presets
 *   left stick up / down           change the speed
 *   X                              garden servos
 *   B                              trap servo
 * Extra, for the turret:
 *   right stick left / right       move the turret
 *   Y                              turret to TURRET_START
 */
@TeleOp(name = "Lab Test Controller", group = "Lab")
public class LabTestController extends OpMode {
    private DcMotorEx launcher, launcher2, intake, intake2;
    private Servo garden1, garden2, trap, turret;
    private String turretName = "none";
    private Limelight3A limelight;
    double poss = 0.28;
    private final ElapsedTime runtimew = new ElapsedTime();
    private double launcherVelocity;
    private boolean gardenAtB, trapAtB, turretActive;
    private double turretPosition;
    private double appliedP = Double.NaN, appliedF = Double.NaN;
    private int pipeline = Integer.MIN_VALUE;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry());

        launcher  = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor");
        launcher2 = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2");
        intake    = hardwareMap.tryGet(DcMotorEx.class, "intake");
        intake2   = hardwareMap.tryGet(DcMotorEx.class, "intake2");
        // Directions and modes are the same as LlDrivemode.
        setUp(launcher,  DcMotorSimple.Direction.FORWARD);
        setUp(launcher2, DcMotorSimple.Direction.REVERSE);
        setUp(intake,    DcMotorSimple.Direction.FORWARD);
        setUp(intake2,   DcMotorSimple.Direction.REVERSE);

        garden1 = hardwareMap.tryGet(Servo.class, "garden");
        garden2 = hardwareMap.tryGet(Servo.class, "garden2");
        trap    = hardwareMap.tryGet(Servo.class, "trap");
        turret  = hardwareMap.tryGet(Servo.class, "yaw");
        turretName = "yaw";
        if (turret == null) { turret = hardwareMap.tryGet(Servo.class, "turret"); turretName = "turret"; }

        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");

        launcherVelocity = LabControllerTuning.SHOOTER_START_VELOCITY;
        turretPosition = LabControllerTuning.TURRET_START;
        telemetry.addLine("Lab Test Controller ready. Use GAMEPAD 2. Nothing moves until you press something.");
        telemetry.update();
    }

    private static void setUp(DcMotorEx m, DcMotorSimple.Direction direction) {
        if (m == null) return;
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setPower(0);
    }

    @Override
    public void start() {
        if (limelight != null) limelight.start();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        loopShooter();
        loopIntake();
        loopServos();
        loopTurret(dt);
        loopLimelight();
        for (VoltageSensor v : hardwareMap.voltageSensor) {
            telemetry.addData("battery volts", v.getVoltage());
            break;
        }
        telemetry.update();
    }

    // ---------------------------------------------------------------- shooter
    private void loopShooter() {
        if (gamepad2.dpad_left) launcherVelocity = LabControllerTuning.PRESET_DPAD_LEFT;
        else if (gamepad2.dpad_right) launcherVelocity = LabControllerTuning.PRESET_DPAD_RIGHT;
        else if (gamepad2.dpad_down) launcherVelocity = LabControllerTuning.PRESET_DPAD_DOWN;

        // Same as the teleop: a positive stick value (stick pulled DOWN) raises the speed.
        if (gamepad2.left_stick_y > 0.0) launcherVelocity += LabControllerTuning.SPEED_STICK_STEP;
        else if (gamepad2.left_stick_y < 0.0) launcherVelocity -= LabControllerTuning.SPEED_STICK_STEP;
        launcherVelocity = Range.clip(launcherVelocity, 0, Math.abs(LabControllerTuning.SHOOTER_MAX_VELOCITY));

        if (LabControllerTuning.SHOOTER_USE_PIDF
                && (LabControllerTuning.SHOOTER_P != appliedP || LabControllerTuning.SHOOTER_F != appliedF)) {
            PIDFCoefficients c = new PIDFCoefficients(LabControllerTuning.SHOOTER_P, 0.0, 0.0, LabControllerTuning.SHOOTER_F);
            if (launcher != null) launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            if (launcher2 != null) launcher2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            appliedP = LabControllerTuning.SHOOTER_P;
            appliedF = LabControllerTuning.SHOOTER_F;
        }

        double rearSign = LabControllerTuning.SHOOTER_REAR_FLIP ? 1.0 : -1.0;
        String state;
        if (gamepad2.right_bumper) {
            state = "SPINNING";
            run(launcher, launcherVelocity, DcMotor.ZeroPowerBehavior.FLOAT);
            run(launcher2, rearSign * launcherVelocity, DcMotor.ZeroPowerBehavior.FLOAT);
        } else if (gamepad2.left_bumper) {
            state = "REVERSE";
            double p = Range.clip(Math.abs(LabControllerTuning.REVERSE_POWER), 0, 1);
            power(launcher, -p);
            power(launcher2, -rearSign * p);
        } else {
            state = "off";
            power(launcher, 0);
            power(launcher2, 0);
        }

        telemetry.addData("shooter", state);
        telemetry.addData("shooter target ticks per sec", launcherVelocity);
        report("front", launcher, gamepad2.right_bumper ? launcherVelocity : 0);
        report("rear", launcher2, gamepad2.right_bumper ? rearSign * launcherVelocity : 0);
        telemetry.addData("shooter PIDF", Double.isNaN(appliedP) ? "motor defaults" : "P " + appliedP + "  F " + appliedF);
    }

    private static void run(DcMotorEx m, double velocity, DcMotor.ZeroPowerBehavior behavior) {
        if (m == null) return;
        m.setVelocity(velocity);
        m.setZeroPowerBehavior(behavior);
    }

    private static void power(DcMotorEx m, double power) {
        if (m == null) return;
        m.setPower(power);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void report(String label, DcMotorEx m, double target) {
        if (m == null) {
            telemetry.addData(label + " wheel", "motor not in the configuration");
            return;
        }
        double actual = m.getVelocity();
        double ticksPerRev = m.getMotorType().getTicksPerRev();
        telemetry.addData(label + " target ticks per sec", target);
        telemetry.addData(label + " actual ticks per sec", actual);
        telemetry.addData(label + " error ticks per sec", target - actual);
        if (ticksPerRev > 0) telemetry.addData(label + " actual rpm", actual / ticksPerRev * 60.0);
        telemetry.addData(label + " amps", m.getCurrent(CurrentUnit.AMPS));
    }

    // ---------------------------------------------------------------- intake
    private void loopIntake() {
        double max = Math.abs(LabControllerTuning.INTAKE_MAX_VELOCITY);
        double velocity = 0;
        if (gamepad2.right_trigger > 0.0) velocity = gamepad2.right_trigger * max;
        else if (gamepad2.left_trigger > 0.0) velocity = -gamepad2.left_trigger * max;
        for (DcMotorEx m : new DcMotorEx[]{intake, intake2}) {
            if (m == null) continue;
            if (velocity != 0) m.setVelocity(velocity); else m.setPower(0.0);
        }
        if (intake == null && intake2 == null) {
            telemetry.addData("intake", "motors not in the configuration");
            return;
        }
        telemetry.addData("intake target ticks per sec", velocity);
        if (intake != null) telemetry.addData("intake actual ticks per sec", intake.getVelocity());
        if (intake2 != null) telemetry.addData("intake2 actual ticks per sec", intake2.getVelocity());
    }

    // ---------------------------------------------------------------- garden + trap
    private void loopServos() {
        if (gamepad2.xWasPressed()) {
            gardenAtB = !gardenAtB;
            double p = gardenAtB ? LabControllerTuning.GARDEN_POSITION_B : LabControllerTuning.GARDEN_POSITION_A;
            if (garden1 != null) garden1.setPosition(Range.clip(p, 0, 1));
            if (garden2 != null) garden2.setPosition(Range.clip(p, 0, 1));
        }
        if (gamepad2.bWasPressed()) {
            trapAtB = !trapAtB;
            double p = trapAtB ? LabControllerTuning.TRAP_POSITION_B : LabControllerTuning.TRAP_POSITION_A;
            if (trap != null) trap.setPosition(Range.clip(p, 0, 1));
        }
        telemetry.addData("garden servos", garden1 == null && garden2 == null ? "not in the configuration"
                : "last sent " + (garden1 != null ? garden1.getPosition() : garden2.getPosition()));
        telemetry.addData("trap servo", trap == null ? "not in the configuration" : "last sent " + trap.getPosition());
    }

    // ---------------------------------------------------------------- turret
    private void loopTurret(double dt) {
        if (turret == null) {
            telemetry.addData("turret", "NO servo named yaw or turret in the configuration");
            return;
        }
        double lo = Math.max(0, Math.min(LabControllerTuning.TURRET_MIN, LabControllerTuning.TURRET_MAX));
        double hi = Math.min(1, Math.max(LabControllerTuning.TURRET_MIN, LabControllerTuning.TURRET_MAX));
        if (gamepad2.yWasPressed()) {
            turretPosition = LabControllerTuning.TURRET_START;
            turretActive = true;
        }
        double stick = gamepad2.right_stick_x;
        if (Math.abs(stick) > 0.05) {
            turretPosition += stick * LabControllerTuning.TURRET_RATE * dt;
            turretActive = true;
        }
        turretPosition = Range.clip(turretPosition, lo, hi);
        if (turretActive) turret.setPosition(turretPosition);
        telemetry.addData("turret servo", turretName + (turretActive ? " ACTIVE" : " not moved yet (press Y or use the right stick)"));
        telemetry.addData("turret position", turretPosition);
    }

    // ---------------------------------------------------------------- limelight
    private void loopLimelight() {
        if (limelight == null) {
            telemetry.addData("limelight", "not in the configuration");
            return;
        }
        if (LabControllerTuning.LIMELIGHT_PIPELINE != pipeline) {
            pipeline = LabControllerTuning.LIMELIGHT_PIPELINE;
            limelight.pipelineSwitch(pipeline);
        }
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addData("limelight", "no data yet (is it plugged in and powered?)");
            return;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        int count = (result.isValid() && tags != null) ? tags.size() : 0;
        telemetry.addData("tags in view", count);
        for (int i = 0; i < count; i++) {
            LLResultTypes.FiducialResult t = tags.get(i);
            int want = LabControllerTuning.WATCH_TAG_ID;
            if (want >= 0 && t.getFiducialId() != want) continue;
            telemetry.addData("tag id", t.getFiducialId());
            telemetry.addData("tag left-right deg", t.getTargetXDegrees());
            telemetry.addData("tag up-down deg", t.getTargetYDegrees());
            telemetry.addData("tag distance in", TagDistance.forTag(result, t.getFiducialId()));
            break;
        }
    }

    @Override
    public void stop() {
        for (DcMotorEx m : new DcMotorEx[]{launcher, launcher2, intake, intake2}) {
            if (m != null) m.setPower(0);
        }
        if (limelight != null) limelight.stop();
    }
}
