package org.firstinspires.ftc.teamcode.hiveaim;

/**
 * WHICH CELL OF THE HIVE TO AIM AT.
 *
 * Each hive has two cells, each with its own row of four tags, and the camera often sees BOTH
 * rows at once, with tags dropping in and out from one picture to the next. The rule: aim at
 * the NEARER cell (its tags sit higher in the picture). It remembers where each row was last
 * seen, so a row missing from one picture changes nothing, and it only changes cells when the
 * other row has been clearly nearer for a moment or the current row has not been seen at all
 * for half a second.
 *
 * 12-05 history: the first version hopped between rows 592 times in minutes (turret shook);
 * the second never changed rows on the far side of the blue hive (it aimed at the far cell,
 * read 92 inches, and every shot went long).
 */
public final class HiveFace {
    private static final int MAX = 4;
    private int current = 0;
    private int candidate = -1;
    private double candidateSince = 0;
    private final double[] lastTy = new double[MAX];
    private final double[] seenAt = {-100, -100, -100, -100};

    public void reset() {
        current = 0; candidate = -1;
        for (int f = 0; f < MAX; f++) seenAt[f] = -100;
    }
    public int current() { return current; }

    public int pick(int[][] faces, int[] ids, double[] tys, int count, double now) {
        int n = Math.min(faces.length, MAX);
        if (n == 0) return 0;
        if (current >= n) current = 0;
        for (int f = 0; f < n; f++) {
            double sum = 0;
            int hits = 0;
            for (int i = 0; i < count; i++) {
                for (int tag : faces[f]) if (ids[i] == tag) { sum += tys[i]; hits++; break; }
            }
            if (hits > 0) {
                double mean = sum / hits;
                // a little smoothing: one tag of a row sits a touch higher or lower than the row's middle
                lastTy[f] = now - seenAt[f] > 0.5 ? mean : lastTy[f] + 0.3 * (mean - lastTy[f]);
                seenAt[f] = now;
            }
        }
        boolean currentFresh = now - seenAt[current] <= 0.5;
        int best = -1;
        for (int f = 0; f < n; f++) {
            if (f == current || now - seenAt[f] > 0.3) continue;       // must have been seen just now
            if (best < 0 || lastTy[f] > lastTy[best]) best = f;
        }
        boolean other = best >= 0 && (!currentFresh || lastTy[best] > lastTy[current] + 2.0);
        if (!other) { candidate = -1; return current; }
        if (candidate != best) { candidate = best; candidateSince = now; }
        else if (now - candidateSince >= 0.3) { current = best; candidate = -1; }
        return current;
    }
}
