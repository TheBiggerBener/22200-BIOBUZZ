package org.firstinspires.ftc.teamcode.lab;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.auto.TagDistance;

import java.util.List;

/**
 * Lab Bench: test the TURRET servo, the SHOOTER wheels and the LIMELIGHT's AprilTag reading,
 * one number at a time, from a browser. No driving, no gamepad, no rebuild.
 *
 * Every number is in {@link LabTuning}. Nothing moves until you turn on an ENABLED switch
 * there, and everything stops when this OpMode stops.
 *
 * It only reads the Limelight. It never aims or shoots by itself.
 */
@TeleOp(name = "Lab Bench (turret, shooter, Limelight)", group = "Lab")
public class LabBench extends OpMode {
    private static final double HARD_MAX_RPM = 6000.0;

    private Servo turret;
    private String turretName = "none";
    private boolean turretFullRange;
    private AnalogInput turretFeedback;
    private String feedbackName = "";

    private DcMotorEx front, rear;
    private double appliedP = Double.NaN, appliedF = Double.NaN;

    private Limelight3A limelight;
    private int pipeline = Integer.MIN_VALUE;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry());

        turret = hardwareMap.tryGet(Servo.class, "yaw");
        turretName = "yaw";
        if (turret == null) { turret = hardwareMap.tryGet(Servo.class, "turret"); turretName = "turret"; }

        front = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor");
        rear  = hardwareMap.tryGet(DcMotorEx.class, "launcherMotor2");
        for (DcMotorEx m : new DcMotorEx[]{front, rear}) {
            if (m == null) continue;
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // let the wheels coast down
            m.setPower(0);
        }

        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");

        telemetry.addLine("Lab Bench ready. Nothing moves until you enable it in LabTuning.");
        telemetry.update();
    }

    @Override
    public void start() {
        if (limelight != null) limelight.start();
    }

    @Override
    public void loop() {
        loopTurret();
        loopShooter();
        loopLimelight();
        for (VoltageSensor v : hardwareMap.voltageSensor) {
            telemetry.addData("battery volts", v.getVoltage());
            break;
        }
        telemetry.update();
    }

    // ---------------------------------------------------------------- turret
    private void loopTurret() {
        double lo = Math.min(LabTuning.TURRET_MIN, LabTuning.TURRET_MAX);
        double hi = Math.max(LabTuning.TURRET_MIN, LabTuning.TURRET_MAX);
        double target = Range.clip(LabTuning.TURRET_POSITION, Math.max(0, lo), Math.min(1, hi));

        if (turret == null) {
            telemetry.addData("turret", "NO servo named yaw or turret in the configuration");
        } else {
            if (LabTuning.TURRET_ENABLED) {
                if (LabTuning.TURRET_FULL_RANGE && !turretFullRange && turret instanceof ServoImplEx) {
                    ((ServoImplEx) turret).setPwmRange(new PwmControl.PwmRange(500, 2500));
                    turretFullRange = true;
                }
                turret.setPosition(target);
            }
            telemetry.addData("turret servo", turretName + (LabTuning.TURRET_ENABLED ? " ENABLED" : " off"));
            telemetry.addData("turret target", target);
            telemetry.addData("turret signal", turretFullRange ? "500-2500 us (full)" : "hub default");
        }

        if (!LabTuning.TURRET_FEEDBACK_NAME.equals(feedbackName)) {
            feedbackName = LabTuning.TURRET_FEEDBACK_NAME;
            turretFeedback = feedbackName.isEmpty() ? null : hardwareMap.tryGet(AnalogInput.class, feedbackName);
        }
        if (turretFeedback != null) telemetry.addData("turret feedback volts", turretFeedback.getVoltage());
        else telemetry.addData("turret feedback", "no analog input named '" + feedbackName + "'");
    }

    // ---------------------------------------------------------------- shooter
    private void loopShooter() {
        double cap = Range.clip(Math.abs(LabTuning.SHOOTER_MAX_RPM), 0, HARD_MAX_RPM);
        double frontRpm = Range.clip(LabTuning.SHOOTER_FRONT_RPM, -cap, cap);
        double rearRpm  = Range.clip(LabTuning.SHOOTER_REAR_RPM, -cap, cap);
        if (LabTuning.SHOOTER_REAR_REVERSED) rearRpm = -rearRpm;

        if (LabTuning.SHOOTER_USE_PIDF
                && (LabTuning.SHOOTER_P != appliedP || LabTuning.SHOOTER_F != appliedF)) {
            PIDFCoefficients c = new PIDFCoefficients(LabTuning.SHOOTER_P, 0.0, 0.0, LabTuning.SHOOTER_F);
            if (front != null) front.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            if (rear != null) rear.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            appliedP = LabTuning.SHOOTER_P;
            appliedF = LabTuning.SHOOTER_F;
        }

        spin(front, "front", frontRpm);
        spin(rear, "rear", rearRpm);
        telemetry.addData("shooter", LabTuning.SHOOTER_ENABLED ? "ENABLED" : "off");
        telemetry.addData("shooter PIDF", Double.isNaN(appliedP) ? "motor defaults" : "P " + appliedP + "  F " + appliedF);
    }

    private void spin(DcMotorEx m, String label, double targetRpm) {
        if (m == null) {
            telemetry.addData(label + " wheel", "motor not in the configuration");
            return;
        }
        double ticksPerRev = m.getMotorType().getTicksPerRev();
        if (LabTuning.SHOOTER_ENABLED && ticksPerRev > 0) m.setVelocity(targetRpm * ticksPerRev / 60.0);
        else m.setPower(0);
        double actualRpm = ticksPerRev > 0 ? m.getVelocity() / ticksPerRev * 60.0 : Double.NaN;
        double shownTarget = LabTuning.SHOOTER_ENABLED ? targetRpm : 0;
        telemetry.addData(label + " target rpm", shownTarget);
        telemetry.addData(label + " actual rpm", actualRpm);
        telemetry.addData(label + " rpm error", shownTarget - actualRpm);
        telemetry.addData(label + " amps", m.getCurrent(CurrentUnit.AMPS));
    }

    // ---------------------------------------------------------------- limelight
    private void loopLimelight() {
        if (limelight == null) {
            telemetry.addData("limelight", "not in the configuration");
            return;
        }
        if (LabTuning.LIMELIGHT_PIPELINE != pipeline) {
            pipeline = LabTuning.LIMELIGHT_PIPELINE;
            limelight.pipelineSwitch(pipeline);
        }
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addData("limelight", "no data yet (is it plugged in and powered?)");
            return;
        }
        telemetry.addData("limelight pipeline asked", pipeline);
        telemetry.addData("limelight pipeline running", result.getPipelineIndex());
        telemetry.addData("limelight frame age ms", result.getStaleness());
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        int count = (result.isValid() && tags != null) ? tags.size() : 0;
        telemetry.addData("tags in view", count);

        LLResultTypes.FiducialResult watched = null;
        StringBuilder ids = new StringBuilder();
        for (int i = 0; i < count; i++) {
            LLResultTypes.FiducialResult t = tags.get(i);
            ids.append(t.getFiducialId()).append(' ');
            if (watched == null && (LabTuning.WATCH_TAG_ID < 0 || t.getFiducialId() == LabTuning.WATCH_TAG_ID)) watched = t;
        }
        telemetry.addData("tag ids", count == 0 ? "none" : ids.toString().trim());
        if (watched != null) {
            telemetry.addData("tag id", watched.getFiducialId());
            telemetry.addData("tag left-right deg", watched.getTargetXDegrees());
            telemetry.addData("tag up-down deg", watched.getTargetYDegrees());
            // The same distance the robot code computes (inches); NaN until the camera is calibrated.
            telemetry.addData("tag distance in", TagDistance.forTag(result, watched.getFiducialId()));
        } else {
            telemetry.addData("tag id", LabTuning.WATCH_TAG_ID < 0 ? "none in view" : "tag " + LabTuning.WATCH_TAG_ID + " not in view");
        }
    }

    @Override
    public void stop() {
        if (front != null) front.setPower(0);
        if (rear != null) rear.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
