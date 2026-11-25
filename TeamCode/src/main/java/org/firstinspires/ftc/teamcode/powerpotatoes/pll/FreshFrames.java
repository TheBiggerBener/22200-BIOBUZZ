package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** Distinct Limelight-local timestamps plus local elapsed time. No cross-clock subtraction. */
public final class FreshFrames {
    private double lastStamp=Double.NaN,lastNew=Double.NEGATIVE_INFINITY;
    private int consecutive;
    public boolean observe(double now,double stamp,double ageSeconds,boolean acceptable,
                           double maxAge,int requiredFrames) {
        boolean finite=Double.isFinite(now)&&Double.isFinite(stamp)&&stamp>0&&
                       Double.isFinite(ageSeconds)&&ageSeconds>=0&&ageSeconds<=maxAge;
        if(!finite||!acceptable) { consecutive=0; return false; }
        boolean fresh=Double.isNaN(lastStamp)||stamp>lastStamp;
        if(!Double.isNaN(lastStamp)&&stamp<lastStamp) { // Camera restarted; reacquire.
            consecutive=0; lastStamp=stamp; lastNew=now; return false;
        }
        if(now-lastNew>maxAge) consecutive=0;
        if(fresh) { lastStamp=stamp;lastNew=now;consecutive++; }
        return now>=lastNew&&now-lastNew<=maxAge&&consecutive>=requiredFrames;
    }
    public void reset() {lastStamp=Double.NaN;lastNew=Double.NEGATIVE_INFINITY;consecutive=0;}
}
