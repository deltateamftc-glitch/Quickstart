package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

// Camera Servo Test: for the two servos that pitch the webcam up and down
// (the camera that searches for balls, and later for AprilTags).
// The two servos hold the same camera mount, facing each other, so one turns the opposite way of the other.
// Same idea as Servo Test (the ball arm). This OpMode moves the servos in small steps, so we can find:
//   1) the direction of each servo: press LB a few times, then RB a few times, and see which way each one turns.
//      If they turn opposite ways, flip S2L_REVERSED (or S2R_REVERSED).
//   2) the positions where the two servos are in sync (the mount sits straight, no buzzing).
//   3) the camera angles we want: move both together with the DPAD, then fix the sync with the bumpers.
//
// Hardware (DS config, type "Servo"): "s2L" (left) and "s2R" (right).
//
// Controls (gamepad1):
//   START             = both servos go to the in-sync 0 (s2R 0.00, s2L 0.03); nothing moves during INIT
//   DPAD UP / DOWN    = BOTH + 0.01 / - 0.01 (they stay in sync)
//   DPAD RIGHT / LEFT = BOTH + 0.05 / - 0.05 (faster)
//   LEFT BUMPER       = s2L + 0.01        LEFT TRIGGER  = s2L - 0.01
//   RIGHT BUMPER      = s2R + 0.01        RIGHT TRIGGER = s2R - 0.01
//   SQUARE            = s2L limp / on (limp = no power, you can move it by hand; use it if the two servos fight)
//   CIRCLE            = s2R limp / on
@TeleOp(name = "Camera Servo Test", group = "Test")
public class CameraServoTest extends LinearOpMode {

    static final String S2L_NAME = "s2L";
    static final String S2R_NAME = "s2R";

    // They face each other, so one of them must be reversed: s2L (checked on the robot 2026-12-01).
    static final boolean S2L_REVERSED = true;
    static final boolean S2R_REVERSED = false;

    // Where each servo goes at START: "0" for the camera, with s2L's offset (in sync: s2R 0.10 = s2L 0.13,
    // so s2L always needs 0.03 more than s2R).
    static final double S2L_START = 0.03;
    static final double S2R_START = 0.00;

    static final double STEP = 0.01;        // one press moves this much
    static final double BIG_STEP = 0.05;    // DPAD RIGHT / LEFT

    @Override
    public void runOpMode() {
        ServoImplEx s2L = (ServoImplEx) hardwareMap.get(Servo.class, S2L_NAME);
        ServoImplEx s2R = (ServoImplEx) hardwareMap.get(Servo.class, S2R_NAME);
        s2L.setDirection(S2L_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        s2R.setDirection(S2R_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        telemetry.addLine("Camera Servo Test ready. The servos do NOT move until START.");
        telemetry.addData("At START", "s2L %.2f, s2R %.2f", S2L_START, S2R_START);
        telemetry.addLine("DPAD UP / DOWN = both + / - " + STEP + ",  DPAD RIGHT / LEFT = both + / - " + BIG_STEP);
        telemetry.addLine("LB / LT = s2L up / down,  RB / RT = s2R up / down  (" + STEP + " per press)");
        telemetry.addLine("SQUARE = s2L limp / on,  CIRCLE = s2R limp / on");
        telemetry.addData("reversed", "s2L %b, s2R %b", S2L_REVERSED, S2R_REVERSED);
        telemetry.update();

        waitForStart();

        double posL = S2L_START;
        double posR = S2R_START;
        boolean limpL = false;
        boolean limpR = false;
        s2L.setPosition(posL);
        s2R.setPosition(posR);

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
                double newL = round2(posL + both);
                double newR = round2(posR + both);
                if (newL >= 0 && newL <= 1 && newR >= 0 && newR <= 1) {
                    posL = newL;
                    posR = newR;
                } else {
                    gamepad1.rumble(300);   // one of them is at the end of its travel
                }
            }

            // ---- s2L alone
            if (lb && !lastLB) posL += STEP;
            if (lt && !lastLT) posL -= STEP;
            posL = clamp(posL);

            // ---- s2R alone
            if (rb && !lastRB) posR += STEP;
            if (rt && !lastRT) posR -= STEP;
            posR = clamp(posR);

            // ---- limp toggles
            if (square && !lastSquare) {
                limpL = !limpL;
                if (limpL) s2L.setPwmDisable(); else s2L.setPwmEnable();
            }
            if (circle && !lastCircle) {
                limpR = !limpR;
                if (limpR) s2R.setPwmDisable(); else s2R.setPwmEnable();
            }

            // send the positions (a limp servo gets none, so it stays limp)
            if (!limpL) s2L.setPosition(posL);
            if (!limpR) s2R.setPosition(posR);

            lastLB = lb; lastLT = lt; lastRB = rb; lastRT = rt;
            lastSquare = square; lastCircle = circle;
            lastUp = up; lastDown = down; lastRight = right; lastLeft = left;

            telemetry.addData("s2L", "%.2f%s", posL, limpL ? "  LIMP" : "");
            telemetry.addData("s2R", "%.2f%s", posR, limpR ? "  LIMP" : "");
            telemetry.addData("s2L - s2R", "%.2f", posL - posR);
            telemetry.addData("reversed", "s2L %b, s2R %b", S2L_REVERSED, S2R_REVERSED);
            telemetry.addLine("DPAD UP / DOWN = both + / - 0.01,  DPAD RIGHT / LEFT = both + / - 0.05");
            telemetry.addLine("LB / LT = s2L up / down,  RB / RT = s2R up / down");
            telemetry.addLine("SQUARE = s2L limp / on,  CIRCLE = s2R limp / on");
            telemetry.update();
        }
    }

    // rounds to 2 decimals (so 0.1 + 0.01 shows 0.11, not 0.10999)
    private static double round2(double p) {
        return Math.round(p * 100.0) / 100.0;
    }

    // keeps a position inside 0 .. 1, rounded to 2 decimals
    private static double clamp(double p) {
        return Math.max(0.0, Math.min(1.0, round2(p)));
    }
}
