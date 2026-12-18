package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.Collections;

/**
 * Counts the balls in the robot from the current (amps) of the 1st intake wheel "m0", and decides what m0 should do
 * (2026-12-15). No sensor: the more balls are queued up against the spinning m0 (the 2nd / 3rd stages stand still
 * during pickup), the harder it works and the more current it draws.
 *
 * What it does while m0 is picking up:
 *  - the count follows the current (median of the last few readings, so one spike does not change it);
 *  - one reading in the "4 balls" range or above = a ball came in that may be the 4th (or the 4th + 5th together):
 *    m0 keeps spinning for CHECK_S (1 s), then the median of that second decides:
 *      4 balls          -> NUDGE: the 2nd stage (m3) spins inward at 1.0 for NUDGE_S (0.3 s) while m0 still
 *                          spins (0.7), so every
 *                          ball moves up a little and the outermost one can't roll back out (team, 2026-12-15),
 *                          then FULL: m0 and m3 stop (so we can't pick up a 5th),
 *      5 or more        -> FLUSH ONE: m0 spins backwards for FLUSH_ONE_S (0.1 s) to push one ball out, then the
 *                          pickup starts again and counts again (a 4 then ends in NUDGE + FULL as above),
 *      less (a spike)   -> back to counting;
 *  - FULL lasts until reset() (Main: shooting, DPAD DOWN flush, or switching the counter off and on).
 *
 * AUTO mode (new BallCounter(false), 2026-12-15g): no FLUSH ONE. 4 or more = NUDGE + FULL, and the auto ends the
 * pickup step it is in. assume(n) = a known count without measuring (ASSUMED): 4 preloaded at the start of the auto
 * (they sit deeper in the robot, the current can't see them), 0 after a shot. startCounting() then measures again.
 *
 * The class has no hardware: the OpMode reads the current, gives it to update(), and sets m0 to m0Power() and the
 * 2nd stage (m3) to m3Power(). The 3rd stage (m1) is never touched (it would feed the shooter).
 * That way Main and the autos can share it.
 *
 * Battery voltage: in steady state a DC motor's current is set by the LOAD (torque), not by the voltage. A weaker
 * battery makes m0 spin slower at the same power, but it draws about the same current for the same balls. So the
 * limits are not voltage-corrected. Check: note the amps with 4 balls on a full (13+ V) and a weak (~12 V) battery;
 * Main's telemetry shows both on one line, and every decision goes to the robot log with the voltage.
 */
public class BallCounter {

    // The limits, measured by the team on 2026-12-15 with m0 at 0.7 power (Main's INTAKE_POWER; re-measure if that
    // changes): 0 balls 0.6-0.7 A, 1: 0.9-1.0 A, 2: 1.15-1.25 A, 3: 1.4-1.5 A, 4: 2.1-2.3 A, 5: well above 2.5 A.
    // Each limit is halfway between two measured ranges (4 -> 5: halfway between 2.3 and 2.5).
    // BALL_MIN_AMPS[n] = the lowest current that still counts as n balls.
    public static final double[] BALL_MIN_AMPS = {0.0, 0.80, 1.08, 1.33, 1.80, 2.40};
    public static final int FULL_COUNT = 4;          // this many = full, m0 stops
    public static final double SETTLE_S = 0.6;       // after m0 (re)starts: its start-up current is not counted
    public static final double CHECK_S = 1.0;        // a ball came in: m0 keeps spinning this long, then decides 4 / 5
    // 5 balls: m0 backwards this long (pushes one out). 0.1 s since 2026-12-15 (team: 2 s pushed out too much).
    public static final double FLUSH_ONE_S = 0.1;
    public static final double FLUSH_ONE_POWER = -0.7;   // m0's power while pushing one out (- = outward)
    // 4 balls: the 2nd stage (m3) gives this short push inward while m0 still spins, then both stop (team, 2026-12-15:
    // with m0 stopped the outermost ball could roll back out; nothing can come in, but it can go out).
    public static final double NUDGE_S = 0.3;            // 0.2 not enough (15c), 0.7 too much (team, 2026-12-15e)
    public static final double NUDGE_M3_POWER = 1.0;     // + = inward (Main sets m3's direction); 0.7 until 2026-12-15c
    public static final int COUNT_WINDOW = 3;        // counting: the median of this many latest readings

    public enum State {
        SETTLING,       // m0 just (re)started, waiting SETTLE_S before trusting the current
        COUNTING,       // m0 picks up, the count follows the current
        CHECKING,       // a 4th ball (or more) may have come in: m0 keeps spinning, CHECK_S later it decides
        FLUSHING_ONE,   // 5 balls: m0 backwards for FLUSH_ONE_S, then the pickup starts again (SETTLING)
        NUDGING,        // 4 balls: m3 pushes the balls up for NUDGE_S, m0 still spins
        FULL,           // 4 balls: m0 (and m3) stopped
        ASSUMED         // a known count, not measured (auto: 4 preloaded, 0 after a shot); m0 as the OpMode wants
    }

    // true = teleop (5 balls: push one out); false = auto (5 is handled like 4: nudge + full, the auto moves on).
    private final boolean flushFive;

    public BallCounter() {
        this(true);
    }

    public BallCounter(boolean flushFive) {
        this.flushFive = flushFive;
    }

    private State state = State.SETTLING;
    private double stateStart = Double.NaN;   // when the current state started (seconds, the caller's clock)
    private final ArrayList<Double> recent = new ArrayList<>();          // COUNTING: the latest readings
    private final ArrayList<Double> checkReadings = new ArrayList<>();   // CHECKING: the readings of that second
    private int count = -1;                   // -1 = not known yet
    private double decidedAmps = 0;           // the median the last 4 / 5 decision was made on
    private int flushes = 0;                  // how many times it pushed a ball out (telemetry)
    private boolean changed = false;          // the state changed in the last update() (for a buzz / log)

    /** Ball count from one current value (no filtering). */
    public static int countFor(double amps) {
        int n = 0;
        for (int i = 1; i < BALL_MIN_AMPS.length; i++) {
            if (amps >= BALL_MIN_AMPS[i]) {
                n = i;
            }
        }
        return n;
    }

    /**
     * m0 is not picking up (shooting, flush, off): forget the count and start over. Call it every loop while m0 is
     * doing something else; when the pickup starts again, the count is measured again after SETTLE_S.
     */
    public void reset(double nowS) {
        changed = state != State.SETTLING;
        state = State.SETTLING;
        stateStart = nowS;
        count = -1;
        recent.clear();
        checkReadings.clear();
    }

    /** A known count, without measuring (auto: 4 preloaded at START, 0 after a shot). update() then changes nothing. */
    public void assume(int n, double nowS) {
        changed = state != State.ASSUMED || count != n;
        state = State.ASSUMED;
        stateStart = nowS;
        count = n;
        recent.clear();
        checkReadings.clear();
    }

    /**
     * Measure again from now (after SETTLE_S of pickup), showing knownCount until then (-1 = "?"). Auto: when the
     * pickup starts after a shot, or again after m0 was paused (tip check).
     */
    public void startCounting(double nowS, int knownCount) {
        reset(nowS);
        count = knownCount;
    }

    /**
     * Call every loop while m0 should pick up.
     * @param nowS        the time in seconds (any clock that only goes forward, e.g. getRuntime())
     * @param freshAmps   true if m0's current was read in this loop (it is only read a few times a second)
     * @param amps        that reading
     */
    public void update(double nowS, boolean freshAmps, double amps) {
        changed = false;
        if (Double.isNaN(stateStart)) {
            stateStart = nowS;
        }
        double inState = nowS - stateStart;
        switch (state) {
            case SETTLING:
                if (inState >= SETTLE_S) {
                    setState(State.COUNTING, nowS);
                }
                break;
            case COUNTING:
                if (freshAmps) {
                    recent.add(amps);
                    while (recent.size() > COUNT_WINDOW) {
                        recent.remove(0);
                    }
                    count = countFor(median(recent));
                    if (amps >= BALL_MIN_AMPS[FULL_COUNT]) {
                        checkReadings.clear();   // a ball came in, maybe the 4th: watch it for CHECK_S
                        setState(State.CHECKING, nowS);
                    }
                }
                break;
            case CHECKING:
                if (freshAmps) {
                    checkReadings.add(amps);
                }
                if (inState >= CHECK_S) {
                    decidedAmps = checkReadings.isEmpty() ? amps : median(checkReadings);
                    int n = countFor(decidedAmps);
                    if (n > FULL_COUNT && flushFive) {
                        count = n;
                        flushes++;
                        setState(State.FLUSHING_ONE, nowS);   // 5 (teleop): push one out
                    } else if (n >= FULL_COUNT) {
                        count = n;                            // 4 (auto: or more)
                        setState(State.NUDGING, nowS);        // push them up a little, then stop
                    } else {
                        count = n;                            // only a spike: keep counting
                        recent.clear();
                        recent.add(decidedAmps);
                        setState(State.COUNTING, nowS);
                    }
                }
                break;
            case FLUSHING_ONE:
                if (inState >= FLUSH_ONE_S) {
                    // One pushed out: the pickup starts again and counts again (team, 2026-12-15: it used to stop
                    // here for good). A 4 then ends in NUDGING + FULL, a 5 pushes one out again.
                    count = -1;
                    recent.clear();
                    checkReadings.clear();
                    setState(State.SETTLING, nowS);
                }
                break;
            case NUDGING:
                if (inState >= NUDGE_S) {
                    setState(State.FULL, nowS);
                }
                break;
            case FULL:
                break;   // stays until reset()
            case ASSUMED:
                break;   // not measured: stays until startCounting() / reset()
        }
    }

    /** What m0 should get now, given the normal pickup power. */
    public double m0Power(double pickupPower) {
        switch (state) {
            case FLUSHING_ONE:
                return FLUSH_ONE_POWER;
            case FULL:
                return 0;
            default:
                return pickupPower;   // SETTLING, COUNTING, CHECKING, NUDGING: keep picking up
        }
    }

    /** What the 2nd stage (m3) should get now: only the short push at 4 balls, else it stands still. */
    public double m3Power() {
        return state == State.NUDGING ? NUDGE_M3_POWER : 0;
    }

    public State state() { return state; }
    public int count() { return count; }
    public double decidedAmps() { return decidedAmps; }
    public int flushes() { return flushes; }
    /** True if the last update() / reset() changed the state. */
    public boolean changed() { return changed; }

    /** One line for the telemetry. */
    public String statusText(double nowS) {
        double inState = Double.isNaN(stateStart) ? 0 : nowS - stateStart;
        String flushed = flushes > 0 ? String.format("  [pushed out %d x]", flushes) : "";
        switch (state) {
            case SETTLING:
                return (count >= 0 ? String.valueOf(count) : "?") + " (intake starting, "
                        + String.format("%.1f", Math.max(0, SETTLE_S - inState)) + " s)" + flushed;
            case COUNTING:
                return (count >= 0 ? String.valueOf(count) : "?") + " (counting)" + flushed;
            case CHECKING:
                return String.format("4 or 5? checking %.1f / %.1f s", inState, CHECK_S) + flushed;
            case FLUSHING_ONE:
                return String.format("%d (%.2f A) -> PUSHING ONE OUT %.1f / %.1f s", count, decidedAmps, inState,
                        FLUSH_ONE_S) + flushed;
            case NUDGING:
                return String.format("%d (%.2f A) -> moving them up (m3) %.1f / %.1f s", count, decidedAmps, inState, NUDGE_S)
                        + flushed;
            case ASSUMED:
                return count + " (assumed, not measured)" + flushed;
            case FULL:
            default:
                return String.format("%d = FULL, intake stopped (%.2f A)", count, decidedAmps) + flushed;
        }
    }

    private void setState(State s, double nowS) {
        changed = changed || s != state;
        state = s;
        stateStart = nowS;
    }

    private static double median(ArrayList<Double> values) {
        ArrayList<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int n = sorted.size();
        if (n == 0) {
            return 0;
        }
        return n % 2 == 1 ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2.0;
    }
}
