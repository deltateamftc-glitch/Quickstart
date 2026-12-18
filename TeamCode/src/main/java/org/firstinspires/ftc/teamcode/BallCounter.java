package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.Collections;

/**
 * Counts the balls in the robot ONE BY ONE from the current (amps) of the 1st intake wheel "m0", and decides what m0
 * and the 2nd stage "m3" should do. No sensor.
 *
 * NEW METHOD since 2026-12-18 (team). The old one (2026-12-15) had a fixed amps range for "1 ball", "2 balls"...; balls
 * stuck behind each other and a cold / warm bearing shifted the current, so it stopped at 3 or went on at 4.
 * Now only the CHANGE counts, measured from a baseline that is measured again after every ball:
 *
 *   SETTLING   m0 just started (or m3 just pulled a ball in): wait until the current calms down
 *   BASELINE   measure what m0 draws right now = the baseline (the bearing / battery / balls inside don't matter)
 *   WATCHING   the current is RISE_AMPS above the baseline -> maybe a ball
 *   CHECKING   wait CHECK_S. Still that high -> it IS a ball. Back down -> only a spike (hit the wall), not counted
 *   PULLING    ball 1 and 2: m3 pulls the ball in for PULL_S while m0 spins on, so the next ball can't get stuck behind
 *              it; then SETTLING + a new BASELINE. Ball 3: no pull (it stays under m0), straight to a new BASELINE
 *   FULL       ball 4: m0 stops. Until reset() (shooting, DPAD DOWN flush, counter off / on)
 *
 * It starts from 0, so the robot must be EMPTY when the counting starts (after a shot / flush).
 * What it can't see (yet): 2 balls that come in at the same moment count as one, and so does a ball that comes in while
 * it is still checking / pulling in / measuring after the one before: they must come about 1.8 s apart. 5-ball detection: removed for now (team), later.
 *
 * assume(n) = a known count without measuring (ASSUMED): the auto's 4 preloaded balls, 0 after a shot.
 *
 * The class has no hardware: the OpMode reads the current, gives it to update(), and sets m0 to m0Power() and the
 * 2nd stage (m3) to m3Power(). The 3rd stage (m1) is never touched (it would feed the shooter).
 * That way Main and the autos can share it.
 */
public class BallCounter {

    public static final int FULL_COUNT = 4;          // this many = full, m0 stops

    // A ball = the current stays at least this much above the baseline, for ball 1, 2, 3, 4. First guess: half of the
    // smallest step between two counts in the team's measurement of 2026-12-15 (0.7 power: 0.65 / 0.95 / 1.2 / 1.45 A).
    // Misses balls -> smaller; counts balls that aren't there -> bigger.
    public static final double[] RISE_AMPS = {0.15, 0.15, 0.15, 0.15};
    // m3 pulls inward this long after ball 1, 2, 3, 4 (0 = no pull). Team, 2026-12-18: only after the first two.
    // 0.3 s was right for the old push at 4 balls (0.2 not enough, 0.7 too much: 2026-12-15).
    public static final double[] PULL_S = {0.3, 0.3, 0, 0};
    public static final double PULL_M3_POWER = 1.0;  // + = inward (the OpMode sets m3's direction)

    public static final double CHECK_S = 0.5;        // the current went up: look again this much later (a spike is gone by then)
    public static final double START_SETTLE_S = 0.6; // after m0 (re)starts: its start-up current is not used
    public static final double PULL_SETTLE_S = 0.4;  // after m3's pull: the same
    public static final int BASELINE_READINGS = 3;   // the baseline = the median of this many readings (0.1 s apart)...
    public static final double BASELINE_SPREAD_AMPS = 0.10;   // ...that are this close to each other (= the current is calm)
    public static final double BASELINE_MAX_S = 2.0; // never calm: take the median anyway after this long
    // The current stays below the baseline this much, this long: the baseline follows it down (the ball rolled farther in,
    // the bearing got warmer). Else the next ball would be compared with a too high number and missed.
    public static final double LOWER_AMPS = 0.05;
    public static final double LOWER_S = 1.0;

    public enum State {
        SETTLING,       // waiting for a calm current (m0 started, or m3 pulled)
        BASELINE,       // measuring the baseline
        WATCHING,       // m0 picks up, waiting for a rise
        CHECKING,       // the current went up: a ball or only a spike?
        PULLING,        // a ball came in: m3 pulls it in, m0 still spins
        FULL,           // 4 balls: m0 (and m3) stopped
        ASSUMED         // a known count, not measured (auto: 4 preloaded, 0 after a shot); m0 as the OpMode wants
    }

    private State state = State.SETTLING;
    private double stateStart = Double.NaN;   // when the current state started (seconds, the caller's clock)
    private double settleS = START_SETTLE_S;  // how long this SETTLING lasts
    private final ArrayList<Double> readings = new ArrayList<>();   // of the state it is in now
    private double lowerSince = Double.NaN;   // WATCHING: below the baseline since then
    private int count = 0;
    private double baselineAmps = Double.NaN; // NaN = not measured yet
    private double decidedAmps = 0;           // the current the last ball / spike decision was made on
    private int spikes = 0;                   // rises that were not a ball (telemetry)
    private boolean changed = false;          // the state changed in the last call (for a buzz / log)

    /** m0 is not picking up (shooting, flush, off): the robot is empty (0 balls) and everything is measured again. */
    public void reset(double nowS) {
        startCounting(nowS, 0);
    }

    /** A known count, without measuring (auto: 4 preloaded at START, 0 after a shot). update() then changes nothing. */
    public void assume(int n, double nowS) {
        boolean different = state != State.ASSUMED || count != n;
        setState(State.ASSUMED, nowS);
        changed = different;
        count = n;
        baselineAmps = Double.NaN;
    }

    /**
     * Go on counting from knownCount balls, with a new baseline: after a shot (0), or when m0 was paused (tip check,
     * AprilTags). May be called in every loop while m0 stands still.
     */
    public void startCounting(double nowS, int knownCount) {
        boolean different = state != State.SETTLING;
        setState(State.SETTLING, nowS);
        changed = different;
        settleS = START_SETTLE_S;
        count = Math.max(0, knownCount);
        baselineAmps = Double.NaN;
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
                if (inState >= settleS) {
                    setState(State.BASELINE, nowS);
                }
                break;
            case BASELINE:
                if (freshAmps) {
                    measureBaseline(nowS, inState, amps);
                }
                break;
            case WATCHING:
                if (freshAmps) {
                    if (amps >= ballAmps()) {
                        setState(State.CHECKING, nowS);
                    } else {
                        followDown(nowS, amps);
                    }
                }
                break;
            case CHECKING:
                if (freshAmps) {
                    readings.add(amps);
                    if (inState >= CHECK_S) {
                        decide(nowS);
                    }
                }
                break;
            case PULLING:
                if (inState >= PULL_S[count - 1]) {
                    if (count >= FULL_COUNT) {
                        setState(State.FULL, nowS);
                        break;
                    }
                    settleS = PULL_SETTLE_S;
                    setState(State.SETTLING, nowS);
                }
                break;
            case FULL:
                break;   // stays until reset()
            case ASSUMED:
                break;   // not measured: stays until startCounting() / reset()
        }
    }

    // BASELINE: the last BASELINE_READINGS readings are close to each other = calm = the baseline.
    private void measureBaseline(double nowS, double inState, double amps) {
        // Two calm readings, then a clear rise: the next ball is already here. Use the calm ones as the baseline.
        if (readings.size() >= 2 && spread(readings) <= BASELINE_SPREAD_AMPS
                && amps >= median(readings) + RISE_AMPS[count]) {
            baselineAmps = median(readings);
            setState(State.CHECKING, nowS);
            return;
        }
        readings.add(amps);
        while (readings.size() > BASELINE_READINGS) {
            readings.remove(0);
        }
        boolean calm = readings.size() == BASELINE_READINGS && spread(readings) <= BASELINE_SPREAD_AMPS;
        if (calm || inState >= BASELINE_MAX_S) {
            baselineAmps = median(readings);
            setState(State.WATCHING, nowS);
        }
    }

    // WATCHING: the current stayed lower than the baseline for LOWER_S -> that is the baseline now.
    private void followDown(double nowS, double amps) {
        if (amps > baselineAmps - LOWER_AMPS) {
            lowerSince = Double.NaN;
            readings.clear();
            return;
        }
        if (Double.isNaN(lowerSince)) {
            lowerSince = nowS;
        }
        readings.add(amps);
        if (nowS - lowerSince >= LOWER_S) {
            baselineAmps = median(readings);
            lowerSince = Double.NaN;
            readings.clear();
        }
    }

    // CHECKING is over: a ball only if the LAST TWO readings are both still high.
    private void decide(double nowS) {
        int n = readings.size();
        decidedAmps = n >= 2 ? Math.min(readings.get(n - 1), readings.get(n - 2)) : readings.get(n - 1);
        if (decidedAmps < ballAmps()) {
            spikes++;                              // hit the wall or similar: same baseline, keep watching
            setState(State.WATCHING, nowS);
            return;
        }
        count++;
        if (count >= FULL_COUNT && PULL_S[count - 1] <= 0) {
            setState(State.FULL, nowS);
        } else if (PULL_S[count - 1] > 0) {
            setState(State.PULLING, nowS);
        } else {
            setState(State.BASELINE, nowS);        // ball 3 stays where it is: what m0 draws now is the new baseline
        }
    }

    /** The current from which on it would be the next ball (NaN = no baseline yet). */
    public double ballAmps() {
        return baselineAmps + RISE_AMPS[Math.min(count, RISE_AMPS.length - 1)];
    }

    /** What m0 should get now, given the normal pickup power. */
    public double m0Power(double pickupPower) {
        return state == State.FULL ? 0 : pickupPower;
    }

    /** What the 2nd stage (m3) should get now: only the pull after ball 1 and 2, else it stands still. */
    public double m3Power() {
        return state == State.PULLING ? PULL_M3_POWER : 0;
    }

    public State state() { return state; }
    public int count() { return count; }
    public double baselineAmps() { return baselineAmps; }
    public double decidedAmps() { return decidedAmps; }
    /** True if the last update() / reset() changed the state. */
    public boolean changed() { return changed; }

    /** One line for the telemetry. */
    public String statusText(double nowS) {
        double inState = Double.isNaN(stateStart) ? 0 : nowS - stateStart;
        String end = spikes > 0 ? String.format("  [%d spikes ignored]", spikes) : "";
        switch (state) {
            case SETTLING:
                return String.format("%d (settling %.1f s)", count, Math.max(0, settleS - inState)) + end;
            case BASELINE:
                return count + " (measuring the baseline)" + end;
            case WATCHING:
                return String.format("%d (baseline %.2f A, next ball from %.2f A)", count, baselineAmps, ballAmps()) + end;
            case CHECKING:
                return String.format("%d (ball or spike? %.1f / %.1f s)", count, inState, CHECK_S) + end;
            case PULLING:
                return String.format("%d (%.2f A) -> m3 pulls it in", count, decidedAmps) + end;
            case ASSUMED:
                return count + " (assumed, not measured)";
            case FULL:
            default:
                return String.format("%d = FULL, intake stopped (%.2f A)", count, decidedAmps) + end;
        }
    }

    private void setState(State s, double nowS) {
        changed = changed || s != state;
        state = s;
        stateStart = nowS;
        readings.clear();
        lowerSince = Double.NaN;
    }

    private static double spread(ArrayList<Double> values) {
        return Collections.max(values) - Collections.min(values);
    }

    private static double median(ArrayList<Double> values) {
        ArrayList<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int n = sorted.size();
        return n % 2 == 1 ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2.0;
    }
}
