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
        Limelight3A ll=hardwareMap.get(Limelight3A.class,"limelight");
        DigitalChannel beam=hardwareMap.get(DigitalChannel.class,"throat");
        beam.setMode(DigitalChannel.Mode.INPUT);
        GoBildaPinpointDriver odo=hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
        ll.setPollRateHz(100);ll.pipelineSwitch(0);ll.start();
        telemetry.addLine("Read-only. Deploy pods; configure Pinpoint before trusting distances.");
        telemetry.update();waitForStart();
        try {
            while(opModeIsActive()) {
                // Use this only if the existing TeleOp owns MANUAL cache mode; no mode changed here.
                for(LynxModule hub:hardwareMap.getAll(LynxModule.class))
                    if(hub.getBulkCachingMode()==LynxModule.BulkCachingMode.MANUAL)hub.clearBulkCache();
                odo.update();
                telemetry.addData("Pinpoint status",odo.getDeviceStatus());
                telemetry.addData("Pose (uncalibrated until setup)","x %.3f y %.3f heading %.1f",
                    odo.getPosition().getX(DistanceUnit.METER),odo.getPosition().getY(DistanceUnit.METER),
                    odo.getPosition().getHeading(AngleUnit.DEGREES));
                telemetry.addData("Throat HIGH = ball",beam.getState());
                double voltage=Double.POSITIVE_INFINITY;
                for(VoltageSensor v:hardwareMap.voltageSensor)if(v.getVoltage()>0)voltage=Math.min(voltage,v.getVoltage());
                telemetry.addData("Hub voltage",Double.isFinite(voltage)?voltage:Double.NaN);
                LLResult r=ll.getLatestResult();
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
        } finally {ll.stop();}
    }
}
