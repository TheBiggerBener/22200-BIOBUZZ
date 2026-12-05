package org.firstinspires.ftc.teamcode.pll;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Read-only bring-up: no motors, gate or yaw servo is mapped or commanded. */
@TeleOp(name="PLL 1: Sensors only",group="Power Potatoes")
public final class PllSensorsOnly extends LinearOpMode {
    @Override public void runOpMode() {
        // tryGet, not get: this is a DIAGNOSTIC OpMode, so a sensor this robot does not
        // have must not stop the rest of it running. pp.xml has no "throat" beam-break -
        // that was planned for the intake and is not wired - so get() threw at init and
        // killed the OpMode before it read anything.
        Limelight3A ll=hardwareMap.tryGet(Limelight3A.class,"limelight");
        DigitalChannel beam=hardwareMap.tryGet(DigitalChannel.class,"throat");
        if(beam!=null) beam.setMode(DigitalChannel.Mode.INPUT);
        // pp.xml configures the Pinpoint as "odo", not "pinpoint". tryGet so a config
        // without it shows a clear message instead of crashing on init.
        GoBildaPinpointDriver odo=hardwareMap.tryGet(GoBildaPinpointDriver.class,"odo");
        if(ll!=null){ll.setPollRateHz(100);ll.pipelineSwitch(0);ll.start();}

        // The Pinpoint forgets its settings on every power cycle, so they must be set
        // every run or the distances it reports are meaningless. These match
        // auto/Constants.java exactly - this OpMode is here to CHECK that config, so it
        // must not quietly use a different one.
        if (odo != null) {
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);   // our pods are the 4-bar kind
            odo.setOffsets(-40.213, -109.378, DistanceUnit.MM);
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
                                     GoBildaPinpointDriver.EncoderDirection.REVERSED);
            odo.resetPosAndIMU();
        }

        telemetry.addLine(odo == null
                ? "NO PINPOINT named 'odo' in this config - load pp.xml on the Driver Station."
                : "Read-only. ODOMETRY CHECK: hold the robot still, press START, then push it"
                  + " straight forward exactly the push distance shown and read the verdict.");
        telemetry.addLine("gamepad1: A = zero the pods   dpad U/D = change push distance");
        telemetry.update();waitForStart();

        double pushInches = 24.0;
        try {
            while(opModeIsActive()) {
                // Use this only if the existing TeleOp owns MANUAL cache mode; no mode changed here.
                for(LynxModule hub:hardwareMap.getAll(LynxModule.class))
                    if(hub.getBulkCachingMode()==LynxModule.BulkCachingMode.MANUAL)hub.clearBulkCache();
                if (odo == null) {
                    telemetry.addLine("NO PINPOINT named 'odo' - nothing to measure.");
                } else {
                    odo.update();
                    if (gamepad1.aWasPressed()) odo.resetPosAndIMU();
                    if (gamepad1.dpadUpWasPressed())   pushInches += 6.0;
                    if (gamepad1.dpadDownWasPressed()) pushInches = Math.max(6.0, pushInches - 6.0);

                    telemetry.addData("Pinpoint status",odo.getDeviceStatus());
                    telemetry.addData("Pose (inch)","x %.2f  y %.2f  heading %.1f deg",
                        odo.getPosX(DistanceUnit.INCH), odo.getPosY(DistanceUnit.INCH),
                        odo.getHeading(AngleUnit.DEGREES));

                    // Raw ticks are the one reading the pod-type setting cannot distort:
                    // ticks come straight off the encoder. Dividing them by the distance
                    // actually travelled gives the pod's TRUE ticks/mm, which says which
                    // pod is really on the robot regardless of what the config claims.
                    int tx = odo.getEncoderX(), ty = odo.getEncoderY();
                    telemetry.addLine();
                    telemetry.addLine("--- ODOMETRY CHECK ---");
                    telemetry.addData("raw ticks X / Y", tx + " / " + ty);
                    telemetry.addData("push distance (dpad U/D)","%.0f in", pushInches);
                    telemetry.addData("config says","4-BAR pods, 19.894 ticks/mm");

                    double impliedPerMm = Math.abs(tx) / (pushInches * 25.4);
                    if (Math.abs(tx) < 100) {
                        telemetry.addLine("push the robot forward to measure");
                    } else {
                        telemetry.addData("implied ticks/mm","%.3f", impliedPerMm);
                        // Compare against the MEASURED value now in auto/Constants.java,
                        // not the goBILDA presets - neither preset matches these pods.
                        double off = impliedPerMm - 19.89;
                        telemetry.addData("vs config (19.894)", "%+.3f ticks/mm  %s",
                                off, Math.abs(off) < 0.5 ? "AGREES" : "DISAGREES - remeasure");
                        telemetry.addData("for reference", "4-BAR 19.894 / SWINGARM 13.263");
                        telemetry.addData("reported vs actual","%.2f in reported for %.0f in pushed  (x%.2f)",
                                odo.getPosX(DistanceUnit.INCH), pushInches,
                                odo.getPosX(DistanceUnit.INCH) / pushInches);
                    }
                    telemetry.addLine();
                }
                telemetry.addData("Throat HIGH = ball",beam==null?"no \"throat\" in this config":beam.getState());
                double voltage=Double.POSITIVE_INFINITY;
                for(VoltageSensor v:hardwareMap.voltageSensor)if(v.getVoltage()>0)voltage=Math.min(voltage,v.getVoltage());
                telemetry.addData("Hub voltage",Double.isFinite(voltage)?voltage:Double.NaN);
                LLResult r=ll==null?null:ll.getLatestResult();
                if(ll==null) telemetry.addLine("no \"limelight\" in this config");
                if(r!=null) {
                    telemetry.addData("LL valid/pipeline",r.isValid()+" / "+r.getPipelineIndex());
                    telemetry.addData("Receipt age ms",r.getStaleness());
                    telemetry.addData("LL frame timestamp",r.getTimestamp());
                    for(LLResultTypes.FiducialResult f:r.getFiducialResults()) {
                        telemetry.addData("Tag "+f.getFiducialId(),"tx %.1f ty %.1f",f.getTargetXDegrees(),f.getTargetYDegrees());
                        telemetry.addData("Tag camera-space "+f.getFiducialId(),f.getTargetPoseCameraSpace());
                    }
                }
                telemetry.update();idle();
            }
        } finally {if(ll!=null)ll.stop();}
    }
}
