package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** One owner for shooter requests. No sleep(), drive motors or SDK dependencies. */
public final class PotatoLoop {
    public enum State { IDLE, TRACK, SPINUP, READY, OPENING, FEEDING, RECOVER, COMPLETE, FAULT }
    public enum Gate { CLOSED, OPEN, HOLD }
    public static final class Limits {
        public final double readyDwell,gateOpenDelay,emptyClearTime,maxBurstTime,maxLoopGap;
        public final double aimTolerance,rpmFraction,stillSpeed,stillYawRate,minVoltage,maxAcquireTime;
        public Limits(double dwell,double gateDelay,double emptyTime,double burstTime,double loopGap,
                      double aimDeg,double rpmFrac,double speed,double yawRate,double voltage,double acquireTime) {
            for(double x:new double[]{dwell,gateDelay,emptyTime,burstTime,loopGap,aimDeg,rpmFrac,speed,yawRate,voltage,acquireTime})
                if(!Double.isFinite(x)||x<=0)throw new IllegalArgumentException("All limits require calibration");
            if(emptyTime>=burstTime||rpmFrac>=1)throw new IllegalArgumentException("Invalid time/RPM limits");
            readyDwell=dwell;gateOpenDelay=gateDelay;emptyClearTime=emptyTime;maxBurstTime=burstTime;maxLoopGap=loopGap;
            aimTolerance=aimDeg;rpmFraction=rpmFrac;stillSpeed=speed;stillYawRate=yawRate;minVoltage=voltage;maxAcquireTime=acquireTime;
        }
    }
    public static final class Input {
        public double now,frontRpm=Double.NaN,rearRpm=Double.NaN,voltage=Double.NaN;
        public double aimError=Double.NaN,speed=Double.NaN,yawRate=Double.NaN;
        public boolean aim,trigger,cancel,acknowledge,configured,visionFresh,cellStableUp,odomReady,yawWithinLimits;
        public boolean gateSafeToClose; // Team must verify the paddle's safe closing policy.
        public Presence.Value ball=Presence.Value.UNKNOWN;
        public ShotTable.Shot shot; // null for unknown type, range outside table, or uncalibrated geometry.
    }
    public static final class Output {
        public final State state;public final Gate gate;public final double frontRpm,rearRpm,feeder;
        public final boolean requestDriveHold;public final String reason;
        Output(State s,Gate g,double f,double r,double p,boolean hold,String why) {
            state=s;gate=g;frontRpm=f;rearRpm=r;feeder=p;requestDriveHold=hold;reason=why;
        }
    }
    private final Limits l;private State state=State.IDLE;private Gate gate=Gate.CLOSED;
    private double last=Double.NaN,readySince=Double.NaN,opened=0,burst=Double.NaN,clearSince=Double.NaN,requested=0;
    private boolean previousTrigger,pending;private String reason="idle";
    private ShotTable.Shot latchedShot;
    public PotatoLoop(Limits limits) {l=limits;}
    private void fail(String why,Input i) {
        state=State.FAULT;reason=why;pending=false;
        gate=i.gateSafeToClose?Gate.CLOSED:Gate.HOLD;
    }
    private String blocked(Input i) {
        if(!i.configured)return "calibration incomplete";
        if(!i.visionFresh)return "target missing, stale, wrong ID or pipeline";
        if(!i.cellStableUp)return "CELL not confirmed stable/up";
        if(!i.yawWithinLimits)return "yaw limit: reposition chassis";
        if(i.shot==null)return "unknown ball type or range outside calibrated table";
        if(!Double.isFinite(i.voltage)||i.voltage<l.minVoltage)return "battery low/invalid";
        if(!i.odomReady||!Double.isFinite(i.speed)||!Double.isFinite(i.yawRate)||
           Math.abs(i.speed)>l.stillSpeed||Math.abs(i.yawRate)>l.stillYawRate)return "robot moving/odometry unready";
        if(!Double.isFinite(i.aimError)||Math.abs(i.aimError)>l.aimTolerance)return "aim not settled";
        if(!Double.isFinite(i.frontRpm)||!Double.isFinite(i.rearRpm)||
           Math.abs(i.frontRpm-i.shot.frontRpm)>l.rpmFraction*i.shot.frontRpm||
           Math.abs(i.rearRpm-i.shot.rearRpm)>l.rpmFraction*i.shot.rearRpm)return "flywheel RPM not ready";
        return "";
    }
    public Output tick(Input i) {
        boolean edge=i.trigger&&!previousTrigger;previousTrigger=i.trigger;
        boolean badClock=!Double.isFinite(i.now)||(!Double.isNaN(last)&&(i.now<last||i.now-last>l.maxLoopGap));
        last=i.now;
        if(badClock)fail("loop timing invalid",i);
        else if(i.cancel||!i.aim) {
            pending=false;readySince=clearSince=burst=Double.NaN;latchedShot=null;
            if(gate!=Gate.CLOSED&&!i.gateSafeToClose)fail("cancel: inspect throat before closing",i);
            else {state=State.IDLE;gate=Gate.CLOSED;reason="driver owns drive";}
        } else if(state==State.FAULT) {
            if(i.acknowledge&&i.gateSafeToClose&&i.ball==Presence.Value.CLEAR) {
                state=State.IDLE;gate=Gate.CLOSED;burst=readySince=clearSince=Double.NaN;latchedShot=null;reason="fault acknowledged";
            }
        } else {
            if(state==State.IDLE) {state=State.TRACK;burst=Double.NaN;}
            if(edge&&state!=State.COMPLETE) {pending=true;requested=i.now;}
            String why=blocked(i);
            // A burst uses one stable pair of setpoints. Repositioning needs a new request.
            if(latchedShot!=null&&i.shot!=null&&
              (Math.abs(i.shot.frontRpm-latchedShot.frontRpm)>l.rpmFraction*latchedShot.frontRpm||
               Math.abs(i.shot.rearRpm-latchedShot.rearRpm)>l.rpmFraction*latchedShot.rearRpm)) {
                fail("range/type changed during burst: reacquire",i);
            } else if(state!=State.COMPLETE) {
                if(!Double.isNaN(burst)&&i.now-burst>l.maxBurstTime)fail("maximum burst time: jam or sensor issue",i);
                else if(pending&&Double.isNaN(burst)&&i.now-requested>l.maxAcquireTime)fail("shot request timed out",i);
                else if(state==State.OPENING) {
                    if(!why.isEmpty()||i.ball!=Presence.Value.BALL)fail("interlock lost during gate opening",i);
                    else if(i.now-opened>=l.gateOpenDelay) {state=State.FEEDING;clearSince=Double.NaN;}
                } else if(state==State.FEEDING||state==State.RECOVER) {
                    if(i.ball==Presence.Value.UNKNOWN) {state=State.RECOVER;readySince=clearSince=Double.NaN;reason="ball sensor unsettled";}
                    else if(!why.isEmpty()) {state=State.RECOVER;readySince=clearSince=Double.NaN;reason=why;}
                    else if(state==State.RECOVER) {
                        if(Double.isNaN(readySince))readySince=i.now;
                        if(i.now-readySince>=l.readyDwell) {state=State.FEEDING;clearSince=Double.NaN;}
                    } else {
                        reason="feeding while ready";
                        if(i.ball==Presence.Value.BALL)clearSince=Double.NaN;
                        else {
                            if(Double.isNaN(clearSince))clearSince=i.now;
                            if(i.now-clearSince>=l.emptyClearTime) {
                                if(i.gateSafeToClose) {state=State.COMPLETE;gate=Gate.CLOSED;pending=false;reason="throat clear timeout: payload presumed empty";}
                                else fail("empty timeout but gate closure unverified",i);
                            }
                        }
                    }
                } else {
                    reason=why;
                    if(!why.isEmpty()||i.ball!=Presence.Value.BALL) {
                        readySince=Double.NaN;state=State.SPINUP;
                        if(why.isEmpty())reason="waiting for ball";
                    } else {
                        if(Double.isNaN(readySince))readySince=i.now;
                        if(i.now-readySince>=l.readyDwell) {
                            state=State.READY;reason="ready";
                            if(pending) {state=State.OPENING;gate=Gate.OPEN;opened=burst=i.now;latchedShot=i.shot;}
                        }
                    }
                }
            }
        }
        boolean active=state!=State.IDLE&&state!=State.FAULT&&state!=State.COMPLETE;
        // Loss of aim stops feeding immediately. Spin only with valid range/target/power.
        ShotTable.Shot target=latchedShot!=null?latchedShot:i.shot;
        boolean spin=active&&i.configured&&i.visionFresh&&i.cellStableUp&&target!=null&&
                     Double.isFinite(i.voltage)&&i.voltage>=l.minVoltage;
        return new Output(state,gate,spin?target.frontRpm:0,spin?target.rearRpm:0,
                          state==State.FEEDING?1:0,active&&pending,reason);
    }
}
