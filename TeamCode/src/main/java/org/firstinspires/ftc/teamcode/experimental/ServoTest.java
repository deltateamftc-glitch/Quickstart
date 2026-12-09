package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

// Servo Test: for the front arm that rolls the balls out.
// Two servos hold the same arm, facing each other, so one turns the opposite way of the other.
// This OpMode moves the servos in small steps, so we can find:
//   1) the direction of each servo (then set SL_REVERSED / SR_REVERSED),       done 2026-11-27: sL reversed
//   2) the positions where the two servos are in sync (same arm angle),         UP: sR 0.07 = sL 0.10 (2026-11-30)
//   3) the DOWN positions: move both together from UP until the arm is down, then fix the sync with the bumpers.
//
// Hardware (DS config, type "Servo"):
//   "sL" = Expansion Hub servo port 0 (left side)
//   "sR" = Control Hub servo port 0 (right side)
//
// Controls (gamepad1):
//   START             = both servos go to the in-sync UP position (sR 0.07, sL 0.10); nothing moves during INIT
//   DPAD UP / DOWN    = BOTH + 0.01 / - 0.01 (they stay in sync)
//   DPAD RIGHT / LEFT = BOTH + 0.05 / - 0.05 (faster)
//   LEFT BUMPER       = sL + 0.01        LEFT TRIGGER  = sL - 0.01
//   RIGHT BUMPER      = sR + 0.01        RIGHT TRIGGER = sR - 0.01
//   SQUARE            = sL limp / on (limp = no power, you can move it by hand; use it if the two servos fight)
//   CIRCLE            = sR limp / on
@TeleOp(name = "Servo Test", group = "Test")
public class ServoTest extends LinearOpMode {

    static final String SL_NAME = "sL";
    static final String SR_NAME = "sR";

    // Flip one of these once we know the directions (true = the servo turns the other way).
    static final boolean SL_REVERSED = true;    // 2026-11-27: the left one turned the wrong way
    static final boolean SR_REVERSED = false;

    // Where each servo goes at START: the in-sync UP position (same as Main TeleOp's ARM_UP).
    static final double SL_START = 0.10;
    static final double SR_START = 0.07;

    static final double STEP = 0.01;        // one press moves this much
    static final double BIG_STEP = 0.05;    // DPAD RIGHT / LEFT

    @Override
    public void runOpMode() {
        ServoImplEx sL = (ServoImplEx) hardwareMap.get(Servo.class, SL_NAME);
        ServoImplEx sR = (ServoImplEx) hardwareMap.get(Servo.class, SR_NAME);
        sL.setDirection(SL_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        sR.setDirection(SR_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        telemetry.addLine("Servo Test ready. The servos do NOT move until START.");
        telemetry.addData("At START", "sL %.2f, sR %.2f (in sync, arm UP)", SL_START, SR_START);
        telemetry.addLine("DPAD UP / DOWN = both + / - " + STEP + ",  DPAD RIGHT / LEFT = both + / - " + BIG_STEP);
        telemetry.addLine("LB / LT = sL up / down,  RB / RT = sR up / down  (" + STEP + " per press)");
        telemetry.addLine("SQUARE = sL limp / on,  CIRCLE = sR limp / on");
        telemetry.addData("reversed", "sL %b, sR %b", SL_REVERSED, SR_REVERSED);
        telemetry.update();

        waitForStart();

        double posL = SL_START;
        double posR = SR_START;
        boolean limpL = false;
        boolean limpR = false;
        sL.setPosition(posL);
        sR.setPosition(posR);

        // last loop's button states, so one press = one step (not one step per loop)
        boolean lastLB = false, lastLT = false, lastRB = false, lastRT = false;
        boolean lastSquare = false, lastCircle = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;

        while (opModeIsActive()) {
            boolean lb = gamepad1.left_bumper;
            boolean lt = gamepad1.left_trigger > 0.5;
            boolean rb = gamepad1.right_bumper;
            boolean rt = gamepad1.right_trigger > 0.5;
            boolean square = gamepad1.square;
            boolean circle = gamepad1.circle;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;

            // ---- both together (only if neither would go past 0 or 1, so they stay in sync)
            double both = 0;
            if (up && !lastUp) both += STEP;
            if (down && !lastDown) both -= STEP;
            if (right && !lastRight) both += BIG_STEP;
            if (left && !lastLeft) both -= BIG_STEP;
            if (both != 0) {
                double newL = Math.round((posL + both) * 100.0) / 100.0;
                double newR = Math.round((posR + both) * 100.0) / 100.0;
                if (newL >= 0 && newL <= 1 && newR >= 0 && newR <= 1) {
                    posL = newL;
                    posR = newR;
                } else {
                    gamepad1.rumble(300);   // one of them is at the end of its travel
                }
            }

            // ---- sL alone
            if (lb && !lastLB) posL += STEP;
            if (lt && !lastLT) posL -= STEP;
            posL = clamp(posL);

            // ---- sR alone
            if (rb && !lastRB) posR += STEP;
            if (rt && !lastRT) posR -= STEP;
            posR = clamp(posR);

            // ---- limp toggles
            if (square && !lastSquare) {
                limpL = !limpL;
                if (limpL) sL.setPwmDisable(); else sL.setPwmEnable();
            }
            if (circle && !lastCircle) {
                limpR = !limpR;
                if (limpR) sR.setPwmDisable(); else sR.setPwmEnable();
            }

            // send the positions (a limp servo gets none, so it stays limp)
            if (!limpL) sL.setPosition(posL);
            if (!limpR) sR.setPosition(posR);

            lastLB = lb; lastLT = lt; lastRB = rb; lastRT = rt;
            lastSquare = square; lastCircle = circle;
            lastUp = up; lastDown = down; lastRight = right; lastLeft = left;

            telemetry.addData("sL (Expansion Hub p0)", "%.2f%s", posL, limpL ? "  LIMP" : "");
            telemetry.addData("sR (Control Hub p0)", "%.2f%s", posR, limpR ? "  LIMP" : "");
            telemetry.addData("sL - sR", "%.2f", posL - posR);
            telemetry.addData("reversed", "sL %b, sR %b", SL_REVERSED, SR_REVERSED);
            telemetry.addLine("DPAD UP / DOWN = both + / - 0.01,  DPAD RIGHT / LEFT = both + / - 0.05");
            telemetry.addLine("LB / LT = sL up / down,  RB / RT = sR up / down");
            telemetry.addLine("SQUARE = sL limp / on,  CIRCLE = sR limp / on");
            telemetry.update();
        }
    }

    // keeps a position inside 0 .. 1 and rounds it to 2 decimals (so 0.1 + 0.01 shows 0.11, not 0.10999)
    private static double clamp(double p) {
        p = Math.round(p * 100.0) / 100.0;
        return Math.max(0.0, Math.min(1.0, p));
    }
}
