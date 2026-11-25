package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** Pure geometry. Camera axes: right, down, forward. Turret axes: forward, left, up. */
public final class VisionMath {
    private VisionMath() {}
    public static int cellForTag(int id) { return id>=30&&id<=45 ? (id-30)/4 : -1; }
    public static boolean allowed(int id, boolean red, int selectedCell) {
        int c=cellForTag(id);
        return c==selectedCell && (red ? c==0||c==1 : c==2||c==3);
    }
    public static double[] cameraToTurret(double right,double down,double forward,double pitchDeg) {
        double a=Math.toRadians(pitchDeg);
        return new double[]{forward*Math.cos(a)+down*Math.sin(a),-right,
                            forward*Math.sin(a)-down*Math.cos(a)};
    }
    /** Standard active Rz(yaw) Ry(pitch) Rx(roll), radians. Bench-check LL axis convention. */
    public static double[][] rotationZYX(double roll,double pitch,double yaw) {
        double cr=Math.cos(roll),sr=Math.sin(roll),cp=Math.cos(pitch),sp=Math.sin(pitch),cy=Math.cos(yaw),sy=Math.sin(yaw);
        return new double[][]{{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
            {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
    }
    /** Supply a validated tag orientation matrix and tag->opening vector in tag coordinates.
     * Do not replace the offset with zero: the tag center is not the basket opening. */
    public static double[] openingInCamera(double[] tagTranslation,double[][] tagRotation,double[] offset) {
        double[] p=tagTranslation.clone();
        for(int i=0;i<3;i++) for(int j=0;j<3;j++) p[i]+=tagRotation[i][j]*offset[j];
        return p;
    }
    /** cameraOrigin and releaseOrigin are both in the rigid turret frame, metres. */
    public static double[] fromRelease(double[] openingCamera,double pitchDeg,
                                      double[] cameraOrigin,double[] releaseOrigin) {
        double[] p=cameraToTurret(openingCamera[0],openingCamera[1],openingCamera[2],pitchDeg);
        for(int i=0;i<3;i++) p[i]+=cameraOrigin[i]-releaseOrigin[i];
        return p;
    }
    public static double horizontalRange(double[] p) { return Math.hypot(p[0],p[1]); }
    public static double bearingDeg(double[] p) { return Math.toDegrees(Math.atan2(p[1],p[0])); }
    /** Teaching vacuum model only; never use as an untested match RPM table. */
    public static double idealExitSpeed(double range,double rise,double launchDeg) {
        double a=Math.toRadians(launchDeg),d=2*Math.cos(a)*Math.cos(a)*(range*Math.tan(a)-rise);
        return range>0&&d>0 ? Math.sqrt(9.80665*range*range/d) : Double.NaN;
    }
}
