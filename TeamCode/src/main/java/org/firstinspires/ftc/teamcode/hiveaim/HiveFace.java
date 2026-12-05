package org.firstinspires.ftc.teamcode.hiveaim;

/**
 * WHICH CELL OF THE HIVE TO AIM AT.
 *
 * Each hive has two cells, each with its own row of four tags, and the camera often sees BOTH
 * rows at once. On 12-05 the aim hopped between the two rows 592 times in a few minutes and the
 * turret shook. The rule now: aim at the NEARER cell (its tags sit higher in the picture), and
 * only change cells when the other one has clearly been the nearer one for a moment, or the
 * current one has been out of sight for half a second.
 */
public final class HiveFace {
    private int current = 0;
    private int candidate = -1;
    private double candidateSince = 0;
    private double currentSeenAt = -100;

    public void reset() { current = 0; candidate = -1; currentSeenAt = -100; }
    public int current() { return current; }

    public int pick(int[][] faces, int[] ids, double[] tys, int count, double now) {
        if (faces.length == 0) return 0;
        if (current >= faces.length) current = 0;
        int best = -1;
        double bestTy = 0, currentTy = Double.NaN;
        for (int f = 0; f < faces.length; f++) {
            double sum = 0;
            int n = 0;
            for (int i = 0; i < count; i++) {
                for (int tag : faces[f]) if (ids[i] == tag) { sum += tys[i]; n++; break; }
            }
            if (n == 0) continue;
            double mean = sum / n;
            if (f == current) currentTy = mean;
            if (best < 0 || mean > bestTy) { best = f; bestTy = mean; }
        }
        boolean currentSeen = !Double.isNaN(currentTy);
        if (currentSeen) currentSeenAt = now;
        boolean other = best >= 0 && best != current
                && (currentSeen ? bestTy > currentTy + 2.0 : now - currentSeenAt > 0.5);
        if (!other) { candidate = -1; return current; }
        if (candidate != best) { candidate = best; candidateSince = now; }
        else if (now - candidateSince >= 0.3) { current = best; candidate = -1; currentSeenAt = now; }
        return current;
    }
}
