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
 *              HOW MUCH it rose says how many balls came in together (BALL_RISE_AMPS, 2026-12-18d)
 *   PULLING    the first two balls: m3 pulls one in for PULL_S while m0 spins on, so the next one can't get stuck behind
 *              it. Then SETTLING + BASELINE: is the current back down? If not, another ball is already waiting at m0
 *              (it came in together with the last one or right after it): it is counted, and pulled in too if it is
 *              one of the first two. Ball 3 stays under m0: no pull, only a new BASELINE
 *   FULL       4 balls: m0 stops. Until reset() (shooting, DPAD DOWN flush, counter off / on)
 *
 * Safety net (OVERLOAD): 2+ balls counted and the current as high as with 4 balls for OVERLOAD_S = FULL, whatever the
 * steps above say.
 *
 * It starts from 0, so the robot must be EMPTY when the counting starts (after a shot / flush).
 * What it can't see: pushing the wall longer than about 0.6 s looks like a ball. 5-ball push-out: removed for now (team).
 *
 * assume(n) = a known count without measuring (ASSUMED): the auto's 4 preloaded balls, 0 after a shot.
 *
 * The class has no hardware: the OpMode reads the current, gives it to update(), and sets m0 to m0Power() and the
 * 2nd stage (m3) to m3Power(). The 3rd stage (m1) is never touched (it would feed the shooter).
 * That way Main and the autos can share it.
 */
public class BallCounter {

    public static final int FULL_COUNT = 4;          // this many = full, m0 stops

    // How much the current is above the baseline when 1, 2, 3, 4 balls push against m0 together: the limits are halfway
    // between the team's measurements of 2026-12-15 (0.7 power; empty 0.65 A, then 0.95 / 1.2 / 1.45 / 2.2 A).
    // Misses balls -> smaller; counts balls that aren't there (stops at 3) -> bigger.
    public static final double[] BALL_RISE_AMPS = {0.15, 0.45, 0.70, 1.15};
    // After a pull the current should be back at the baseline. Still this much above it = another ball waits at m0.
    // Counts 2 for every single ball -> bigger (9 = switched off); misses a ball right behind another -> smaller.
    public static final double STILL_AMPS = 0.20;
    public static final int PULLED_BALLS = 2;        // m3 pulls in the first this many balls (team, 2026-12-18)
    public static final double PULL_S = 0.3;         // m3 pulls this long (2026-12-15: 0.2 not enough, 0.7 too much)
    public static final double OVERLOAD_S = 1.0;     // the 4-ball current this long with 2+ balls counted = FULL
    public static final double PULL_M3_POWER = 1.0;  // + = inward (the OpMode sets m3's direction)

    public static final double CHECK_S = 0.5;        // the current went up: look again this much later (a spike is gone by then)
    public static final double START_SETTLE_S = 0.6; // after m0 (re)starts: its start-up current is not used
    public static final double PULL_SETTLE_S = 0.4;  // after m3's pull: the same
    public static final int BASELINE_READINGS = 3;   // the baseline = the median of this many readings (0.1 s apart)...
    public static final double BASELINE_SPREAD_AMPS = 0.10;   // ...that are this close to each other (= the current is calm)
    public static final double BASELINE_MAX_S = 1.0; // never calm: take the median anyway after this long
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
    private int settled = 0;                  // balls that are already part of the baseline (the rest pushes on m0)
    private boolean pulled = false;           // BASELINE: it is the first one after a pull
    private double emptyAmps = Double.NaN;    // the baseline with 0 balls
    private double overloadSince = Double.NaN;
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
        settled = n;
        pulled = false;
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
        settled = count;
        pulled = false;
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
        if (freshAmps && overloaded(nowS, amps)) {
            decidedAmps = amps;
            count = FULL_COUNT;
            setState(State.FULL, nowS);
            return;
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
                // A ball that comes in right now may be pulled in together with this one: only now it shows on m0.
                if (freshAmps) {
                    readings.add(amps);
                    int n = readings.size();
                    if (n >= 2) {
                        double both = Math.min(readings.get(n - 1), readings.get(n - 2));
                        count = Math.min(FULL_COUNT, Math.max(count, settled + ballsFor(both - baselineAmps)));
                    }
                }
                if (inState >= PULL_S) {
                    settled = Math.min(count, settled + 1);   // that one is in, it doesn't push on m0 any more
                    pulled = true;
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

    // With 2+ balls counted: has the current been as high as with 4 balls for OVERLOAD_S without a break?
    private boolean overloaded(double nowS, double amps) {
        boolean high = state != State.FULL && state != State.ASSUMED && state != State.PULLING && count >= 2
                && amps >= emptyAmps + BALL_RISE_AMPS[FULL_COUNT - 1];   // (false while emptyAmps is NaN)
        if (!high) {
            overloadSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(overloadSince)) {
            overloadSince = nowS;
        }
        return nowS - overloadSince >= OVERLOAD_S;
    }

    // BASELINE: the last BASELINE_READINGS readings are close to each other = calm = measured.
    private void measureBaseline(double nowS, double inState, double amps) {
        // Two calm readings, then a clear rise: the next ball is already coming. Use the calm ones.
        if (readings.size() >= 2 && spread(readings) <= BASELINE_SPREAD_AMPS
                && amps >= median(readings) + BALL_RISE_AMPS[0]) {
            measured(nowS, median(readings));
            if (state == State.WATCHING && amps >= ballAmps()) {
                setState(State.CHECKING, nowS);
            }
            return;
        }
        readings.add(amps);
        while (readings.size() > BASELINE_READINGS) {
            readings.remove(0);
        }
        boolean calm = readings.size() == BASELINE_READINGS && spread(readings) <= BASELINE_SPREAD_AMPS;
        if (calm || inState >= BASELINE_MAX_S) {
            measured(nowS, median(readings));
        }
    }

    // The calm current is known. Compared with the OLD baseline it shows balls that still push on m0 (after a pull: the ones
    // that came in with the last ball or right behind it). Nothing new = this is the new baseline.
    private void measured(double nowS, double amps) {
        if (!Double.isNaN(baselineAmps) && count > 0) {
            double rise = amps - baselineAmps;
            int waiting = pulled && rise < STILL_AMPS ? 0 : ballsFor(rise);
            pulled = false;
            count = Math.min(FULL_COUNT, Math.max(count, settled + waiting));
            if (waiting > 0 && settled < PULLED_BALLS) {
                decidedAmps = amps;
                setState(State.PULLING, nowS);     // pull the next one in too
                return;
            }
            if (count >= FULL_COUNT) {
                decidedAmps = amps;
                setState(State.FULL, nowS);
                return;
            }
        }
        baselineAmps = amps;
        settled = count;
        if (count == 0) {
            emptyAmps = amps;
        }
        setState(State.WATCHING, nowS);
    }

    /** How many balls push against m0 when its current is this much above the baseline. */
    public static int ballsFor(double riseAmps) {
        int n = 0;
        while (n < BALL_RISE_AMPS.length && riseAmps >= BALL_RISE_AMPS[n]) {
            n++;
        }
        return n;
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
            if (count == 0) {
                emptyAmps = baselineAmps;
            }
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
        count = Math.min(FULL_COUNT, settled + ballsFor(decidedAmps - baselineAmps));   // 1 or more came in
        if (settled < PULLED_BALLS) {
            setState(State.PULLING, nowS);         // one of the first two: pull it in (4 at once: pull, then FULL)
        } else if (count >= FULL_COUNT) {
            setState(State.FULL, nowS);
        } else {
            setState(State.BASELINE, nowS);        // ball 3 stays under m0: measure with it
        }
    }

    /** The current from which on it would be the next ball (NaN = no baseline yet). */
    public double ballAmps() {
        return baselineAmps + BALL_RISE_AMPS[0];
    }

    /** What m0 should get now, given the normal pickup power. */
    public double m0Power(double pickupPower) {
        return state == State.FULL ? 0 : pickupPower;
    }

    /** What the 2nd stage (m3) should get now: only the pull for the first two balls, else it stands still. */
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
