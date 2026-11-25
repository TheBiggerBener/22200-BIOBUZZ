package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** A synthetic transcript of one interrupted burst. Never use this fixture as calibration. */
public final class ModeledDemo {
    public static void main(String[] args) {
        PotatoLoop loop=new PotatoLoop(new PotatoLoop.Limits(.1,.08,.25,2,.15,1.5,.03,.03,3,11,1));
        PotatoLoop.Input i=new PotatoLoop.Input();
        i.aim=i.configured=i.visionFresh=i.cellStableUp=i.odomReady=i.yawWithinLimits=i.gateSafeToClose=true;
        i.shot=new ShotTable(new double[][]{{1,2000,2050},{2,3000,3050}}).at(1);
        i.frontRpm=2000;i.rearRpm=2050;i.voltage=12.5;i.aimError=0;i.yawRate=0;
        System.out.println("MODELED_seconds,state,feeder,gate,reason");
        for(int n=0;n<100;n++) {
            i.now=n*.02;i.trigger=n>=5;i.speed=n>=20&&n<25?.2:0;
            i.ball=n<38?Presence.Value.BALL:Presence.Value.CLEAR;
            PotatoLoop.Output o=loop.tick(i);
            System.out.printf(java.util.Locale.US,"%.2f,%s,%.0f,%s,%s%n",i.now,o.state,o.feeder,o.gate,o.reason);
        }
    }
}
