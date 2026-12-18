package org.firstinspires.ftc.teamcode;

import java.util.Locale;

/**
 * Holds an intake wheel (the 3rd stage "m1") in place with its encoder, so a ball pushing on it can't turn it.
 * (2026-12-18g, team: BRAKE alone let it turn, slowly turning backwards made the ball roll out.)
 *
 * Every loop the OpMode asks for m1's power:
 *   drive(power, ...)  the wheel has a job (shooting, flush): that power goes through
 *   hold(...)          otherwise: first BRAKE until the wheel stands still, remember that place, then push back against
 *                      every turn away from it, harder the further it was turned
 *
 * The motor must be on RUN_WITHOUT_ENCODER (this is our own control; getCurrentPosition() works in that mode too) and
 * ZeroPowerBehavior BRAKE.
 *
 * Why not simply "more power": the encoder sees only 28 steps per motor turn, so 20 degrees of the wheel are 8 steps, and
 * our loop answers about 25 ms late. With much bigger gains the wheel swings back and forth (simulated). These are about the
 * strongest ones that stay calm in loops of 15 to 45 ms.
 *
 * Safety: turned away more than LET_GO_DEG although it pushes back (encoder counting the wrong way, or much too strong a
 * push) = it stops pushing and only brakes until the next drive(). With a dead encoder it never pushes = only the brake.
 */
public class WheelHold {

    // REV HD Hex motor: 28 steps per motor turn (SDK: 560 with the 20:1 gearbox). The "5:1" UltraPlanetary cartridge is
    // really 5.23:1. Only used to show degrees and for LET_GO_DEG.
    public static final double TICKS_PER_TURN = 28 * 5.23;

    public static final double KP = 0.012;             // power per step away (20 deg = 8 steps). Swings back and forth -> smaller
    public static final double KI = 0.05;              // power per step and second: turns it all the way back while a ball keeps pushing
    public static final double KD = 0.0005;            // power per step/s: calms it down
    public static final double FULL_GAIN_LOOP_S = 0.025; // a loop slower than this makes KP and KD weaker (else it would swing)
    public static final double MAX_POWER = 1.0;
    public static final double MAX_I_POWER = 0.4;      // the KI part alone never pushes harder than this
    public static final double LET_GO_DEG = 360;
    public static final double STOP_MAX_S = 0.3;       // after drive(): brake at most this long, then hold where it is
    private static final double NO_ENCODER_S = 0.5;    // driven this long at 0.5 power or more without moving = no encoder / jammed
    private static final int NO_ENCODER_TICKS = 10;

    private boolean holding = false;
    private boolean letGo = false;
    private boolean noEncoder = false;
    private int target;
    private int lastPosition;
    private double lastS = Double.NaN;
    private double stopSinceS = Double.NaN;
    private double driveSinceS = Double.NaN;
    private int driveFrom;
    private double iPower = 0;
    private double power = 0;
    private double awayDeg = 0;
    private double worstDeg = 0;

    /** The wheel has a job: gives back the same power. */
    public double drive(double wanted, int position, double nowS) {
        if (Double.isNaN(driveSinceS) || Math.abs(wanted) < 0.5) {
            driveSinceS = nowS;
            driveFrom = position;
        } else if (Math.abs(position - driveFrom) >= NO_ENCODER_TICKS) {
            noEncoder = false;
        } else if (nowS - driveSinceS > NO_ENCODER_S) {
            noEncoder = true;
        }
        holding = false;
        letGo = false;
        stopSinceS = Double.NaN;
        lastS = nowS;
        lastPosition = position;
        power = wanted;
        return power;
    }

    /** No job: the power that keeps the wheel where it stopped. */
    public double hold(int position, double nowS) {
        driveSinceS = Double.NaN;
        double dt = Double.isNaN(lastS) ? 0 : nowS - lastS;
        double speed = dt > 0 ? (position - lastPosition) / dt : 0;   // steps per second
        boolean moved = Math.abs(position - lastPosition) > 1;
        boolean firstLoop = Double.isNaN(lastS);
        lastS = nowS;
        lastPosition = position;

        if (!holding) {
            if (Double.isNaN(stopSinceS)) {
                stopSinceS = nowS;
                moved = !firstLoop;   // just came from drive(): at least one loop of braking
            }
            if (moved && nowS - stopSinceS < STOP_MAX_S) {
                power = 0;            // BRAKE until it stands
                return power;
            }
            holding = true;
            target = position;
            iPower = 0;
            worstDeg = 0;
            speed = 0;
        }
        int error = target - position;
        awayDeg = -error * 360.0 / TICKS_PER_TURN;
        worstDeg = Math.max(worstDeg, Math.abs(awayDeg));
        if (Math.abs(awayDeg) > LET_GO_DEG) {
            letGo = true;
        }
        if (letGo) {
            power = 0;
            return power;
        }
        if (error == 0) {
            iPower *= 0.9;            // back in place: let the extra push fade away
        } else {
            iPower = clip(iPower + KI * error * Math.min(dt, 0.1), MAX_I_POWER);
        }
        double gain = Math.min(1, FULL_GAIN_LOOP_S / Math.max(dt, 0.001));
        double p = clip((KP * error - KD * speed) * gain + iPower, MAX_POWER);
        power = Math.round(p * 100) / 100.0;   // 0.01 steps: fewer sends to the hub (each about 2 ms)
        return power;
    }

    private static double clip(double x, double max) {
        return Math.max(-max, Math.min(max, x));
    }

    public boolean holding() {
        return holding;
    }

    /** The furthest a ball turned it since it holds this place. */
    public double worstDeg() {
        return worstDeg;
    }

    public boolean letGo() {
        return letGo;
    }

    /** One line for the telemetry / log. */
    public String statusText() {
        String warn = noEncoder ? "  !! encoder not counting (cable?) or wheel jammed" : "";
        if (letGo) {
            return "LET GO, only braking (turned more than a full turn: encoder direction / port?)" + warn;
        }
        if (!holding) {
            return String.format(Locale.US, "power %.2f", power) + warn;
        }
        return String.format(Locale.US, "HOLDING, %+.0f deg away (most %.0f), power %+.2f", awayDeg, worstDeg, power) + warn;
    }
}
