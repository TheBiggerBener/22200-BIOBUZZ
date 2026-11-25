package org.firstinspires.ftc.teamcode.pll;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.VisionMath;
import org.firstinspires.ftc.teamcode.powerpotatoes.pll.PotatoLoop;

/** Small real-SDK adapters. The team supplies measured calibration and owns drive code. */
public final class FtcAdapters {
    private FtcAdapters() {}
    public static void configurePods(GoBildaPinpointDriver p,double xPodOffsetMm,double yPodOffsetMm,
        GoBildaPinpointDriver.GoBildaOdometryPods pod,
        GoBildaPinpointDriver.EncoderDirection xDir,GoBildaPinpointDriver.EncoderDirection yDir) {
        if(!Double.isFinite(xPodOffsetMm)||!Double.isFinite(yPodOffsetMm))throw new IllegalArgumentException("Measure pod offsets");
        p.setOffsets(xPodOffsetMm,yPodOffsetMm,DistanceUnit.MM);
        p.setEncoderResolution(pod);p.setEncoderDirections(xDir,yDir);
        // Only call after pods deployed and robot stationary during INIT.
        p.resetPosAndIMU();
    }
    public static LLResultTypes.FiducialResult selectedTag(LLResult r,int requiredPipeline,int id) {
        if(r==null||!r.isValid()||r.getPipelineIndex()!=requiredPipeline)return null;
        for(LLResultTypes.FiducialResult f:r.getFiducialResults())if(f.getFiducialId()==id)return f;
        return null;
    }
    public static double conservativeAgeSeconds(LLResult r) {
        if(r==null||r.getStaleness()<0)return Double.POSITIVE_INFINITY;
        return (r.getStaleness()+r.getCaptureLatency()+r.getTargetingLatency()+r.getParseLatency())/1000.0;
    }
    /** Per-tag rigid transform, after known-pose calibration verifies rotation and camera roll.
     * Distances in metres. Missing/incorrect offset is a calibration error, not a default zero. */
    public static double[] releaseVector(LLResultTypes.FiducialResult tag,double[] tagToOpening,
        double pitchDeg,double[] cameraOrigin,double[] releaseOrigin,boolean framesVerified) {
        if(!framesVerified||tag==null)throw new IllegalStateException("Validate frames and offsets first");
        for(double[] v:new double[][]{tagToOpening,cameraOrigin,releaseOrigin}) {
            if(v.length!=3)throw new IllegalArgumentException("XYZ vectors required");
            for(double x:v)if(!Double.isFinite(x))throw new IllegalArgumentException("Unknown offset");
        }
        if(!Double.isFinite(pitchDeg))throw new IllegalArgumentException("Unknown pitch");
        Pose3D pose=tag.getTargetPoseCameraSpace();Position p=pose.getPosition().toUnit(DistanceUnit.METER);
        YawPitchRollAngles a=pose.getOrientation();
        double[][] rotation=VisionMath.rotationZYX(a.getRoll(AngleUnit.RADIANS),a.getPitch(AngleUnit.RADIANS),a.getYaw(AngleUnit.RADIANS));
        double[] mouth=VisionMath.openingInCamera(new double[]{p.x,p.y,p.z},rotation,tagToOpening);
        return VisionMath.fromRelease(mouth,pitchDeg,cameraOrigin,releaseOrigin);
    }
    public static final class Shooter {
        private final DcMotorEx front,rear,feeder;private final Servo gate;
        private final double frontTicks,rearTicks,closed,open,feederPower,slew;
        private double frontCmd,rearCmd;
        public Shooter(DcMotorEx f,DcMotorEx r,DcMotorEx feed,Servo g,double ticksFront,double ticksRear,
                       DcMotorSimple.Direction frontDirection,DcMotorSimple.Direction rearDirection,
                       double closedPosition,double openPosition,double feedPower,double rpmPerSecond) {
            if(ticksFront<=0||ticksRear<=0||closedPosition<0||closedPosition>1||openPosition<0||openPosition>1||
               closedPosition==openPosition||Math.abs(feedPower)>1||feedPower==0||rpmPerSecond<=0)
                throw new IllegalArgumentException("Complete the bench calibration first");
            for(double v:new double[]{ticksFront,ticksRear,closedPosition,openPosition,feedPower,rpmPerSecond})
                if(!Double.isFinite(v))throw new IllegalArgumentException("No unknown calibrations");
            front=f;rear=r;feeder=feed;gate=g;frontTicks=ticksFront;rearTicks=ticksRear;
            closed=closedPosition;open=openPosition;feederPower=feedPower;slew=rpmPerSecond;
            front.setDirection(frontDirection);rear.setDirection(rearDirection);
            for(DcMotorEx m:new DcMotorEx[]{front,rear}) {
                m.setPower(0);m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            }
            feeder.setPower(0); // Verify its existing run mode/direction in the host TeleOp.
        }
        private static double ramp(double old,double target,double step) {
            if(target==0)return 0;return old+Math.max(-step,Math.min(step,target-old));
        }
        public void apply(PotatoLoop.Output o,double dt) {
            if(!Double.isFinite(dt)||dt<=0||dt>0.15) {stopMotors();return;}
            frontCmd=ramp(frontCmd,o.frontRpm,slew*dt);rearCmd=ramp(rearCmd,o.rearRpm,slew*dt);
            if(frontCmd==0)front.setPower(0);else front.setVelocity(frontCmd*frontTicks/60.0);
            if(rearCmd==0)rear.setPower(0);else rear.setVelocity(rearCmd*rearTicks/60.0);
            feeder.setPower(o.feeder*feederPower);
            if(o.gate==PotatoLoop.Gate.OPEN)gate.setPosition(open);
            else if(o.gate==PotatoLoop.Gate.CLOSED)gate.setPosition(closed);
        }
        public double frontRpm() {return front.getVelocity()*60.0/frontTicks;}
        public double rearRpm() {return rear.getVelocity()*60.0/rearTicks;}
        public void stopMotors() {front.setPower(0);rear.setPower(0);feeder.setPower(0);frontCmd=rearCmd=0;}
    }
}
