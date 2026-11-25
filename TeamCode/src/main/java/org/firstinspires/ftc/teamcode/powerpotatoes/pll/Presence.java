package org.firstinspires.ftc.teamcode.powerpotatoes.pll;

/** Active-HIGH goBILDA digital sensor. Wiring failures can mimic an object or clear path. */
public final class Presence {
    public enum Value { UNKNOWN, CLEAR, BALL }
    private Value candidate=Value.UNKNOWN,value=Value.UNKNOWN;
    private double since=Double.NaN,last=-1;
    public Value update(double now,boolean high,boolean readingValid,double dwell) {
        if(!readingValid||!Double.isFinite(now)||now<last) {
            candidate=value=Value.UNKNOWN;since=Double.NaN;last=now;return value;
        }
        last=now;Value next=high?Value.BALL:Value.CLEAR;
        if(next!=candidate) {candidate=next;since=now;value=Value.UNKNOWN;}
        if(now-since>=dwell)value=candidate;
        return value;
    }
}
