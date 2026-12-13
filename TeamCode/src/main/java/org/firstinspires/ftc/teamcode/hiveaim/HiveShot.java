package org.firstinspires.ftc.teamcode.hiveaim;

/**
 * THE SHOOTER LOOP - decides the wheel speed for the distance, and when it is safe to feed.
 *
 * Pure logic: it owns no motors or servos. Each loop the OpMode tells it what the sensors say
 * and what the drivers are asking for; it answers with three things to do:
 *     wheelSpeed()   what speed to hold the shooter wheels at (0 = off)
 *     blockerOpen()  whether the blocker should be out of the way
 *     feed()         whether the intake should be pushing balls up into the shooter
 *
 * THE RULES:
 *   - Wheel speed comes from the SHOT TABLE (distance -> speed, measured by shooting). If the
 *     distance is not known it uses the speed the driver picked by hand.
 *   - It only starts feeding when EVERYTHING lines up: turret on the hive, both wheels at
 *     speed and steady, and the fire trigger held.
 *   - While feeding, every ball slows the wheels. If they sag too far it PAUSES the feed until
 *     they are back at speed, then carries on. That is what keeps ball 2, 3 and 4 landing where
 *     ball 1 did.
 *   - Let go of the trigger: the feed stops and the blocker closes.
 *
 * The numbers are in {@link HiveShotTuning}.
 */
public final class HiveShot {
    public enum State { IDLE, REV, READY, OPENING, FEEDING, RECOVER }

    private State state = State.IDLE;
    private double stateSince = 0;
    private double speedOkSince = Double.NaN;   // when the wheels last came into tolerance
    private double range = Double.NaN;          // smoothed distance, inches
    private double rangeTime = -100;            // when a distance last arrived
    private double target = 0;
    private boolean fromTable = false;
    private String reason = "idle";
    private int pauses = 0;
    private int forced = 0;      // pauses ended by MAX_PAUSE_SEC rather than by the wheels recovering

    private String tableText = null;
    private double[] tableRange = new double[0], tableSpeed = new double[0];

    public void reset() {
        state = State.IDLE; target = 0; reason = "idle"; speedOkSince = Double.NaN;
        range = Double.NaN; rangeTime = -100; pauses = 0; forced = 0;
    }

    /**
     * @param now          seconds
     * @param rangeIn      distance to the hive in inches, or NaN if not known this loop
     * @param aimOk        the turret is on the hive right now
     * @param wheelA       shooter wheel 1 speed, ticks per second (sign does not matter)
     * @param wheelB       shooter wheel 2 speed
     * @param rev          the driver wants the wheels spinning
     * @param fire         the driver is holding the fire trigger
     * @param manualSpeed  wheel speed to use when the distance is not known
     */
    public void update(double now, double rangeIn, boolean aimOk, double wheelA, double wheelB,
                       boolean rev, boolean fire, double manualSpeed) {
        // ---- distance: smooth it, and remember it through short gaps ----
        if (!Double.isNaN(rangeIn) && !Double.isInfinite(rangeIn) && rangeIn > 0) {
            boolean stale = now - rangeTime > HiveShotTuning.RANGE_HOLD_SEC;
            range = (Double.isNaN(range) || stale) ? rangeIn
                    : range + HiveShotTuning.RANGE_FILTER * (rangeIn - range);
            rangeTime = now;
        }
        boolean rangeKnown = !Double.isNaN(range) && now - rangeTime <= HiveShotTuning.RANGE_HOLD_SEC;

        // ---- wheel speed ----
        loadTable();
        double tableSpeedNow = rangeKnown && HiveShotTuning.USE_TABLE ? lookup(range) : Double.NaN;
        // Whole steps of 10 so a wobbling distance does not keep nudging the target.
        if (!Double.isNaN(tableSpeedNow)) tableSpeedNow = Math.max(0, Math.round((tableSpeedNow + HiveShotTuning.TABLE_TRIM) / 10.0) * 10.0);
        fromTable = !Double.isNaN(tableSpeedNow);
        boolean want = rev || fire;
        double newTarget = !want ? 0 : fromTable ? tableSpeedNow : manualSpeed;
        // During a burst, hold the wanted speed unless it really changed (see BURST_RETARGET_TPS).
        boolean inBurst = state == State.OPENING || state == State.FEEDING || state == State.RECOVER;
        if (inBurst && want && target > 0 && newTarget > 0
                && Math.abs(newTarget - target) < HiveShotTuning.BURST_RETARGET_TPS) newTarget = target;
        target = newTarget;

        double a = Math.abs(wheelA), b = Math.abs(wheelB);
        double tol = Math.max(HiveShotTuning.READY_FRAC * target, HiveShotTuning.READY_MIN_TPS);
        boolean atSpeed = target > 0 && Math.abs(a - target) <= tol && Math.abs(b - target) <= tol;
        boolean sagging = target > 0 && Math.min(a, b) < target * (1.0 - (HiveShotTuning.RAPID_FIRE
                ? HiveShotTuning.RAPID_PAUSE_FRAC : HiveShotTuning.PAUSE_FRAC));
        if (atSpeed) { if (Double.isNaN(speedOkSince)) speedOkSince = now; }
        else speedOkSince = Double.NaN;
        boolean steady = atSpeed && now - speedOkSince >= HiveShotTuning.READY_DWELL_SEC;
        boolean aimGood = aimOk || !HiveShotTuning.REQUIRE_AIM;
        boolean ready = steady && aimGood;

        // ---- the state machine ----
        boolean firing = state == State.OPENING || state == State.FEEDING || state == State.RECOVER;
        if (!want) {
            go(State.IDLE, now); reason = "idle";
        } else if (!fire) {
            go(ready ? State.READY : State.REV, now);
            reason = ready ? "READY - pull the trigger" : waitingFor(aimGood, a, b);
        } else if (!firing) {
            if (ready) { go(State.OPENING, now); reason = "opening the blocker"; }
            else { go(State.REV, now); reason = "trigger held, " + waitingFor(aimGood, a, b); }
        } else if (state == State.OPENING) {
            reason = "opening the blocker";
            // With the blocker on the B button there is nothing to wait for.
            if (HiveShotTuning.BLOCKER_B_ONLY || now - stateSince >= HiveShotTuning.BLOCKER_OPEN_SEC) go(State.FEEDING, now);
        } else if (state == State.FEEDING) {
            reason = "FIRING";
            if (sagging || !aimGood) { go(State.RECOVER, now); pauses++; }
        } else { // RECOVER
            reason = !aimGood ? "PAUSED - aim lost" : "PAUSED - wheels recovering";
            // Wait until the wheels have SETTLED at speed, not just passed through it on the way up.
            // (12-05: feeding on the way up sent ball 2 out 5% faster than ball 1.)
            boolean recovered = HiveShotTuning.RAPID_FIRE ? atSpeed : steady;
            // Never wait for ever: under steady defense the wheels may not get back in time.
            boolean waitedLongEnough = now - stateSince >= HiveShotTuning.MAX_PAUSE_SEC
                    && Math.min(a, b) >= target * HiveShotTuning.FORCE_MIN_FRAC;
            if ((recovered || waitedLongEnough) && aimGood) {
                if (!recovered) forced++;
                go(State.FEEDING, now);
            }
        }
    }

    private String waitingFor(boolean aimGood, double a, double b) {
        if (!aimGood) return "waiting: turret not on the hive";
        return String.format("waiting: wheels %.0f / %.0f, want %.0f", a, b, target);
    }

    private void go(State s, double now) {
        if (s != state) { state = s; stateSince = now; }
    }

    // ---------------- the shot table ----------------
    /** "24:1500, 48:1800" -> sorted rows. Re-read only when the text changes. */
    private void loadTable() {
        String text = HiveShotTuning.SHOT_TABLE;
        if (text.equals(tableText)) return;
        tableText = text;
        String[] parts = text.split(",");
        double[] r = new double[parts.length], s = new double[parts.length];
        int n = 0;
        for (String part : parts) {
            String[] pair = part.trim().split(":");
            if (pair.length != 2) continue;
            try {
                double rr = Double.parseDouble(pair[0].trim()), ss = Double.parseDouble(pair[1].trim());
                if (rr > 0 && ss > 0) { r[n] = rr; s[n] = ss; n++; }
            } catch (NumberFormatException ignored) { }
        }
        // sort by distance (tiny table, simple sort)
        for (int i = 1; i < n; i++) {
            for (int j = i; j > 0 && r[j] < r[j - 1]; j--) {
                double t = r[j]; r[j] = r[j - 1]; r[j - 1] = t;
                t = s[j]; s[j] = s[j - 1]; s[j - 1] = t;
            }
        }
        tableRange = java.util.Arrays.copyOf(r, n);
        tableSpeed = java.util.Arrays.copyOf(s, n);
    }

    /** Speed for a distance: straight line between the two nearest rows; never beyond the ends. */
    private double lookup(double d) {
        int n = tableRange.length;
        if (n == 0) return Double.NaN;
        if (d <= tableRange[0]) return tableSpeed[0];
        if (d >= tableRange[n - 1]) return tableSpeed[n - 1];
        for (int i = 1; i < n; i++) {
            if (d <= tableRange[i]) {
                double span = tableRange[i] - tableRange[i - 1];
                double f = span <= 0 ? 0 : (d - tableRange[i - 1]) / span;
                return tableSpeed[i - 1] + f * (tableSpeed[i] - tableSpeed[i - 1]);
            }
        }
        return tableSpeed[n - 1];
    }

    // ---------------- what to do ----------------
    public double wheelSpeed()   { return target; }
    public boolean blockerOpen() { return state == State.OPENING || state == State.FEEDING || state == State.RECOVER; }
    public boolean feed()        { return state == State.FEEDING; }

    // ---------------- what is going on ----------------
    public State state()         { return state; }
    public String reason()       { return reason; }
    public boolean ready()       { return state == State.READY; }
    public boolean speedFromTable() { return fromTable; }
    public double rangeIn()      { return range; }
    public int tableRows()       { return tableRange.length; }
    public int pauses()          { return pauses; }
    public int forced()          { return forced; }
}
