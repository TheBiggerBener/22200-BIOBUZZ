package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** Camera-on-turret visual correction, bounded and rate limited. No absolute feedback claim. */
public final class YawAim {
    private final double minAngle,maxAngle,minPwm,maxPwm,k,rate;
    private double commandedDeg;
    public YawAim(double minDeg,double maxDeg,double positionAtMin,double positionAtMax,
                  double initialDeg,double gainPerSecond,double maxDegPerSecond) {
        if(!(minDeg<maxDeg)||positionAtMin<0||positionAtMin>1||positionAtMax<0||positionAtMax>1||
           positionAtMin==positionAtMax||initialDeg<minDeg||initialDeg>maxDeg||gainPerSecond<=0||maxDegPerSecond<=0)
            throw new IllegalArgumentException("Calibrate yaw endpoints, sign and rate first");
        for(double v:new double[]{minDeg,maxDeg,positionAtMin,positionAtMax,initialDeg,gainPerSecond,maxDegPerSecond})
            if(!Double.isFinite(v))throw new IllegalArgumentException("Finite calibration required");
        minAngle=minDeg;maxAngle=maxDeg;minPwm=positionAtMin;maxPwm=positionAtMax;
        commandedDeg=initialDeg;k=gainPerSecond;rate=maxDegPerSecond;
    }
    public double update(double leftPositiveErrorDeg,double dt,boolean targetFresh) {
        if(targetFresh&&Double.isFinite(leftPositiveErrorDeg)&&dt>0&&dt<=0.15) {
            double speed=Math.max(-rate,Math.min(rate,k*leftPositiveErrorDeg));
            commandedDeg=Math.max(minAngle,Math.min(maxAngle,commandedDeg+speed*dt));
        }
        return minPwm+(commandedDeg-minAngle)/(maxAngle-minAngle)*(maxPwm-minPwm);
    }
    public boolean atLimit() {return commandedDeg<=minAngle+0.1||commandedDeg>=maxAngle-0.1;}
    public double commandedDegrees() {return commandedDeg;} // NOT a measured angle.
}
