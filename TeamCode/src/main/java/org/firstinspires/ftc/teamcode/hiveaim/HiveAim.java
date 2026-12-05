package org.firstinspires.ftc.teamcode.hiveaim;

/**
 * Keeps a servo turret pointed at a hive while the robot moves.
 *
 * The idea comes from our sister team Duck Tape's AutoAim, shared with us and adapted here for a
 * SERVO turret (theirs is a motor with an encoder). Thank you, Duck Tape.
 *
 * What is different from "turn until the tag is in the middle of the picture":
 *
 *   A camera picture is always old news - about a tenth of a second by the time the turret has
 *   reacted to it. Steering straight from the picture means correcting for something that has
 *   already been corrected, which is what made the turret swing back and forth.
 *
 *   Instead, each picture is turned into a DIRECTION ON THE FIELD:
 *
 *       direction to the hive = where the robot was facing
 *                             + where the turret was pointing
 *                             + where the tag sat in the picture
 *
 *   all three taken at the moment the picture was captured. That direction does not change when
 *   the turret moves, so an old picture is still a correct picture. The turret is then simply
 *   sent to (hive direction - robot heading), every loop, using the gyro for the heading. It keeps
 *   aiming through blurred or missing pictures, and it turns against the robot's own spin
 *   without waiting for the camera to notice.
 *
 *   A servo does not report where it is, so "where the turret was pointing" comes from a small
 *   model of the servo: it follows its commands after a short delay, at a limited speed.
 *
 * Angles are degrees, counter-clockwise (left) positive, the same as the gyro. Turret angle 0 is
 * servo position 0.5.
 *
 * This class has no robot hardware in it on purpose, so the logic can be read and tested alone.
 */
public final class HiveAim {

    // ---- a short memory of (time, turret angle, heading) and of the commands sent ----
    private static final int HIST = 512;
    private final double[] hT = new double[HIST], hTurret = new double[HIST], hHeading = new double[HIST];
    private int hIdx = 0, hCount = 0;
    private final double[] cT = new double[HIST], cDeg = new double[HIST];
    private int cIdx = 0, cCount = 0;

    private double commandDeg = 0;     // where the turret is being told to point
    private double goalDeg = 0;        // where it should end up; commandDeg walks toward this
    private double anchorDeg = 0;      // the wanted angle the last time it shifted noticeably
    private double lastMoveTime = -100;
    private double modelDeg = 0;       // where the servo model says it actually is

    private boolean hasBearing = false;
    private double bearing = 0;        // direction from the robot to the hive, on the field
    private double lastCaptureTime = -100;
    private double lastSeenTime = -100;

    private double lastTime = -1;
    private double lastHeading = 0;
    private double yawRate = 0;        // deg/s
    private double measuredYawRate = Double.NaN;   // straight from the gyro, when the OpMode supplies it

    private double stepDeg = Double.NaN;   // picture angle between neighbouring tags, learned
    private int tagsSeen = 0;
    private double centerTx = Double.NaN;

    /** Forget everything. Call when the OpMode starts, with the turret at servo position 0.5. */
    public void reset() {
        hIdx = hCount = cIdx = cCount = 0;
        commandDeg = modelDeg = goalDeg = anchorDeg = 0;
        lastMoveTime = -100;
        hasBearing = false;
        lastCaptureTime = lastSeenTime = -100;
        lastTime = -1;
        yawRate = 0;
        stepDeg = Double.NaN;
        tagsSeen = 0;
        centerTx = Double.NaN;
    }

    /**
     * Call once every loop.
     *
     * @param now         seconds, from a clock that only goes forward
     * @param headingDeg  robot heading from the gyro (pass 0 to ignore the gyro)
     * @param hiveTags    the hive's tag ids, in order along the row
     * @param ids         tag ids in the newest camera result
     * @param txs         each tag's left/right angle in the picture
     * @param count       how many entries of ids/txs are filled in (0 = no result)
     * @param frameAgeSec how old that camera result is
     * @param engaged     true = move the turret; false = keep learning but hold still
     */
    public void update(double now, double headingDeg, int[] hiveTags,
                       int[] ids, double[] txs, int count, double frameAgeSec, boolean engaged) {
        double dt = lastTime < 0 ? 0 : clamp(now - lastTime, 0, 0.1);
        // How fast the robot is turning. Measured across a WINDOW of headings, not from one loop
        // to the next: the gyro's last digit flickers, and a flicker of 0.2 degrees over a 3 ms
        // loop reads as 60 degrees a second. That false speed, times the look-ahead, shook the
        // turret by several degrees on the first run (12-03) with the robot standing still.
        if (!Double.isNaN(measuredYawRate)) {
            // The gyro's own turning speed: no delay. Working it out from heading changes (below)
            // runs about a tenth of a second late, which on 12-03 kept pushing the turret for a
            // moment after each turn had already stopped.
            yawRate += 0.6 * (measuredYawRate - yawRate);
        } else {
            double window = clamp(HiveAimTuning.YAW_WINDOW_SEC, 0.02, 0.5);
            double past = headingAt(now - window);
            if (!Double.isNaN(past)) {
                yawRate += clamp(HiveAimTuning.YAW_SMOOTH, 0.05, 1.0) * (wrap(headingDeg - past) / window - yawRate);
            }
        }
        lastTime = now;
        lastHeading = headingDeg;

        // Where is the servo really? It acts on the command from a moment ago, at a limited speed.
        double delayed = commandAt(now - HiveAimTuning.SERVO_DEAD_SEC);
        double maxStep = Math.abs(HiveAimTuning.SERVO_DEG_PER_SEC) * dt;
        modelDeg += clamp(delayed - modelDeg, -maxStep, maxStep);
        remember(now, modelDeg, headingDeg);

        // A camera result: turn it into a direction on the field.
        centerTx = hiveCenterTx(hiveTags, ids, txs, count);
        // Side-to-side trim: the camera and the shooter do not point exactly the same way.
        if (!Double.isNaN(centerTx)) centerTx -= HiveAimTuning.AIM_TRIM_DEG;
        if (!Double.isNaN(centerTx)) {
            double captureTime = now - Math.max(0, frameAgeSec);
            if (captureTime - lastCaptureTime > 0.005) {          // a genuinely new picture
                double[] then = stateAt(captureTime);             // {turret angle, heading}
                double measured = then[1] + then[0] + HiveAimTuning.TX_SIGN * centerTx;
                double change = wrap(measured - bearing);
                if (!hasBearing || Math.abs(change) > HiveAimTuning.JUMP_DEG) {
                    bearing = measured;
                } else {
                    // Trust the camera LESS while the robot is turning. That is when its pictures
                    // are worst (blurred, and any small timing error becomes degrees), and it is
                    // exactly when the gyro is doing the work. On 12-03 the camera pushed the aim
                    // around by about 3 degrees during 110 deg/s turns.
                    double calm = Math.max(1.0, HiveAimTuning.TURN_CALM_DEG_PER_SEC);
                    double trust = clamp(HiveAimTuning.FILTER, 0.01, 1.0) / (1.0 + Math.abs(yawRate) / calm);
                    bearing += trust * change;
                }
                hasBearing = true;
                lastCaptureTime = captureTime;
            }
            lastSeenTime = now;
        }

        // Point the turret at it, from where the robot is facing NOW (plus a little ahead).
        if (engaged && hasBearing) {
            // Below the floor the robot counts as not turning, so gyro noise cannot move the turret.
            double turning = Math.abs(yawRate) < HiveAimTuning.YAW_RATE_FLOOR ? 0 : yawRate;
            double want = wrap(bearing - headingDeg - turning * HiveAimTuning.LOOKAHEAD_SEC);
            want = clamp(want, minDeg(), maxDeg());

            // FOLLOW while the hive's direction is on the move, HOLD STILL once it has stopped.
            // "On the move" = the wanted angle has shifted by more than HOLD_DEG from where it
            // last settled (or the gyro says the robot is turning). While following, the turret
            // tracks closely and smoothly. Once nothing has shifted for FOLLOW_SEC it freezes,
            // so camera and gyro flicker of a degree or less cannot make it buzz.
            if (Math.abs(want - anchorDeg) > Math.max(0, HiveAimTuning.HOLD_DEG) || turning != 0) {
                anchorDeg = want;
                lastMoveTime = now;
            }
            boolean following = now - lastMoveTime < HiveAimTuning.FOLLOW_SEC;
            if (following && Math.abs(want - goalDeg) > HiveAimTuning.DEADBAND_DEG) goalDeg = want;
        } else {
            goalDeg = commandDeg;
        }
        // Move toward the goal no faster than the servo can really go, so the servo model above
        // stays true: a command the servo cannot keep up with is a turret we have lost track of.
        double maxMove = Math.abs(HiveAimTuning.MAX_TURRET_DEG_PER_SEC) * dt;
        commandDeg += clamp(goalDeg - commandDeg, -maxMove, maxMove);
        cT[cIdx] = now;
        cDeg[cIdx] = commandDeg;
        cIdx = (cIdx + 1) % HIST;
        if (cCount < HIST) cCount++;
    }

    /** Turning speed straight from the gyro, deg/s, left positive. Call before update(). NaN = not available. */
    public void setMeasuredYawRate(double degPerSec) {
        measuredYawRate = degPerSec;
    }

    /** Move the aim by hand (degrees, left positive). Works with or without a tag in view. */
    public void nudge(double degrees) {
        if (!hasBearing) {
            bearing = lastHeading + commandDeg;
            hasBearing = true;
        }
        bearing += degrees;
    }

    /** The servo position to send, 0..1. */
    public double servoPosition() {
        double p = 0.5 + HiveAimTuning.POS_SIGN * commandDeg / HiveAimTuning.DEG_PER_POS;
        return clamp(p, Math.min(HiveAimTuning.MIN_POS, HiveAimTuning.MAX_POS),
                Math.max(HiveAimTuning.MIN_POS, HiveAimTuning.MAX_POS));
    }

    public boolean hasAim()            { return hasBearing; }
    public boolean seenWithin(double now, double seconds) { return now - lastSeenTime < seconds; }
    public boolean atLimit()           { return commandDeg <= minDeg() + 0.2 || commandDeg >= maxDeg() - 0.2; }
    public int tagsSeen()              { return tagsSeen; }
    public double centerTx()           { return centerTx; }
    public double bearingDeg()         { return bearing; }
    public double commandDeg()         { return commandDeg; }
    public double goalDeg()            { return goalDeg; }
    public double modelDeg()           { return modelDeg; }
    public double yawRate()            { return yawRate; }
    public double tagStepDeg()         { return stepDeg; }

    // ---------------- the hive as one target ----------------

    /**
     * Left/right picture angle of the hive from whichever of its tags are visible, or NaN if none.
     * With two or more tags the spacing between neighbours is measured, so the middle of the row
     * can be found even when only one end of it is in view. (Duck Tape's method.)
     */
    private double hiveCenterTx(int[] hiveTags, int[] ids, double[] txs, int count) {
        tagsSeen = 0;
        if (hiveTags == null || hiveTags.length == 0 || count <= 0) return Double.NaN;

        double centerIndex = (hiveTags.length - 1) / 2.0;
        int n = 0;
        double sumI = 0, sumTx = 0, sumII = 0, sumITx = 0;
        double nearestTx = Double.NaN;
        double singleTx = 0;
        int singleIdx = 0;

        for (int k = 0; k < count; k++) {
            int idx = indexOf(hiveTags, ids[k]);
            if (idx < 0) continue;
            double t = txs[k];
            n++;
            sumI += idx;
            sumTx += t;
            sumII += (double) idx * idx;
            sumITx += idx * t;
            if (Double.isNaN(nearestTx) || Math.abs(t) < Math.abs(nearestTx)) nearestTx = t;
            singleTx = t;
            singleIdx = idx;
        }
        tagsSeen = n;
        if (n == 0) return Double.NaN;
        if (!HiveAimTuning.AIM_AT_CENTER) return nearestTx;

        if (n >= 2) {
            double meanI = sumI / n, meanTx = sumTx / n;
            double varI = sumII / n - meanI * meanI;
            if (varI > 1e-9) {
                double step = (sumITx / n - meanI * meanTx) / varI;
                stepDeg = Double.isNaN(stepDeg) ? step : stepDeg + 0.2 * (step - stepDeg);
            }
            if (Double.isNaN(stepDeg)) return meanTx;
            return meanTx + (centerIndex - meanI) * stepDeg;
        }
        // One tag: shift from it to the middle of the row, once the spacing has been learned.
        if (Double.isNaN(stepDeg)) return singleTx;
        return singleTx + (centerIndex - singleIdx) * stepDeg;
    }

    // ---------------- internals ----------------

    private double minDeg() {
        double a = (HiveAimTuning.MIN_POS - 0.5) * HiveAimTuning.DEG_PER_POS * HiveAimTuning.POS_SIGN;
        double b = (HiveAimTuning.MAX_POS - 0.5) * HiveAimTuning.DEG_PER_POS * HiveAimTuning.POS_SIGN;
        return Math.min(a, b);
    }

    private double maxDeg() {
        double a = (HiveAimTuning.MIN_POS - 0.5) * HiveAimTuning.DEG_PER_POS * HiveAimTuning.POS_SIGN;
        double b = (HiveAimTuning.MAX_POS - 0.5) * HiveAimTuning.DEG_PER_POS * HiveAimTuning.POS_SIGN;
        return Math.max(a, b);
    }

    private void remember(double t, double turretDeg, double headingDeg) {
        hT[hIdx] = t;
        hTurret[hIdx] = turretDeg;
        hHeading[hIdx] = headingDeg;
        hIdx = (hIdx + 1) % HIST;
        if (hCount < HIST) hCount++;
    }

    /** {turret angle, heading} at time t, read back from the memory. */
    private double[] stateAt(double t) {
        if (hCount == 0) return new double[]{modelDeg, lastHeading};
        int newest = (hIdx - 1 + HIST) % HIST;
        if (t >= hT[newest]) return new double[]{hTurret[newest], hHeading[newest]};
        int newer = newest;
        for (int i = 1; i < hCount; i++) {
            int idx = (newest - i + HIST) % HIST;
            if (hT[idx] <= t) {
                double span = hT[newer] - hT[idx];
                double f = span > 0 ? (t - hT[idx]) / span : 0;
                return new double[]{
                        hTurret[idx] + f * (hTurret[newer] - hTurret[idx]),
                        hHeading[idx] + f * wrap(hHeading[newer] - hHeading[idx])};
            }
            newer = idx;
        }
        int oldest = (hIdx - hCount + HIST) % HIST;
        return new double[]{hTurret[oldest], hHeading[oldest]};
    }

    /** The heading at time t, or NaN if the memory does not reach back that far yet. */
    private double headingAt(double t) {
        if (hCount == 0) return Double.NaN;
        int oldest = (hIdx - hCount + HIST) % HIST;
        if (hT[oldest] > t) return Double.NaN;
        return stateAt(t)[1];
    }

    /** The command that was being sent at time t. */
    private double commandAt(double t) {
        if (cCount == 0) return commandDeg;
        int newest = (cIdx - 1 + HIST) % HIST;
        for (int i = 0; i < cCount; i++) {
            int idx = (newest - i + HIST) % HIST;
            if (cT[idx] <= t) return cDeg[idx];
        }
        return cDeg[(cIdx - cCount + HIST) % HIST];
    }

    private static int indexOf(int[] arr, int v) {
        for (int i = 0; i < arr.length; i++) if (arr[i] == v) return i;
        return -1;
    }

    private static double wrap(double deg) {
        return ((deg + 180) % 360 + 360) % 360 - 180;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // ---------------- a hive has more than one face ----------------
    /**
     * "30,31,32,33; 34,35,36,37" -> {{30,31,32,33},{34,35,36,37}}. Each group is the tags on ONE
     * face of the hive, in order along that face. (BIOBUZZ.fmap: 30-33 are on one side of the
     * hive and 34-37 on the opposite side, facing the other way.)
     */
    public static int[][] parseFaces(String text) {
        String[] groups = text.split(";");
        int[][] out = new int[groups.length][];
        int g = 0;
        for (String group : groups) {
            String[] parts = group.split(",");
            int[] ids = new int[parts.length];
            int n = 0;
            for (String part : parts) {
                try { ids[n] = Integer.parseInt(part.trim()); n++; } catch (NumberFormatException ignored) { }
            }
            if (n > 0) { out[g] = java.util.Arrays.copyOf(ids, n); g++; }
        }
        return java.util.Arrays.copyOf(out, g);
    }

    /** Which face the camera is looking at: stay on the current one unless only another is in view. */
    public static int pickFace(int[][] faces, int[] ids, int count, int current) {
        if (faces.length == 0) return 0;
        if (current < 0 || current >= faces.length) current = 0;
        int best = current, bestSeen = seenOn(faces[current], ids, count);
        if (bestSeen > 0) return current;
        for (int f = 0; f < faces.length; f++) {
            int seen = seenOn(faces[f], ids, count);
            if (seen > bestSeen) { best = f; bestSeen = seen; }
        }
        return best;
    }

    private static int seenOn(int[] face, int[] ids, int count) {
        int n = 0;
        for (int i = 0; i < count; i++) for (int tag : face) if (ids[i] == tag) { n++; break; }
        return n;
    }
}
