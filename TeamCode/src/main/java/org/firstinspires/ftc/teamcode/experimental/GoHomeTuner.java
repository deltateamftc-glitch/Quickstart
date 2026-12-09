package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Final.MainTeleOp;
import org.firstinspires.ftc.teamcode.GoToPose;
import org.firstinspires.ftc.teamcode.PinpointReset;

import java.util.List;

// Go Home Tuner (2026-12-07): tunes the go-home controller (the PID numbers), not the odometry itself.
// It uses the SAME controller as Main TeleOp's SQUARE (the shared GoToPose class) and starts with Main's numbers
// (MainTeleOp.HOME_*). Change the numbers live with the D-pad, test, and when it drives well, copy the numbers
// it shows into Main's HOME_* constants (or tell Claude).
//
// Buttons:
//   SQUARE   = drive to HOME (where the robot was at INIT, or where CROSS set it)
//   CIRCLE   = drive to the TEST SPOT (test X / Y / heading in the list, measured from home)
//   TRIANGLE = back-and-forth: test spot, wait, home, wait, ... until any stick or button
//   CROSS    = HOME = here (stand still)
//   Sticks   = drive by hand (robot-centric). Moving a stick stops any automatic drive.
//   DPAD UP / DOWN = choose a number, DPAD LEFT / RIGHT = smaller / bigger, LB / RB = 10 steps at once
//   OPTIONS  = all numbers back to Main's
//
// How to tune (each time: CIRCLE and SQUARE a few times, watch "last drive"):
//   1) DRIVE KS: the least power that moves the robot. Too low = it stops short and crawls the last cm.
//   2) DRIVE KP: higher = faster, until it starts to overshoot (overshoot > 1-2 cm).
//   3) DRIVE KD: higher = brakes earlier, less overshoot. Too high = slow and jerky.
//   4) Same for TURN (put a test heading like 90 in the list).
//   5) DRIVE MAX / TURN MAX: top speed. DONE CM / DEG: how close counts as "arrived".
@TeleOp(name = "Go Home Tuner", group = "Test")
public class GoHomeTuner extends LinearOpMode {

    static final double WAIT_BETWEEN_S = 1.0;   // back-and-forth: rest this long at each end
    static final double TIMEOUT_S = 8.0;         // a drive that hasn't arrived by then counts as failed

    // The numbers you can change: name, value, step.
    static final String[] NAMES = {
            "DRIVE KP (power per cm)", "DRIVE KD (per cm/s)", "DRIVE KS (least power)", "DRIVE MAX",
            "TURN KP (power per deg)", "TURN KD (per deg/s)", "TURN KS (least power)", "TURN MAX",
            "DONE CM", "DONE DEG",
            "test X cm (forward)", "test Y cm (left)", "test heading deg"};
    static final double[] STEPS = {0.005, 0.0005, 0.01, 0.05, 0.002, 0.0002, 0.01, 0.05, 0.5, 0.5, 10, 10, 15};
    static final int TEST_X = 10, TEST_Y = 11, TEST_H = 12;

    double[] values = new double[NAMES.length];

    enum Mode { MANUAL, TO_HOME, TO_TEST, WAITING }

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, MainTeleOp.PINPOINT_NAME);
        if (pinpoint == null) {
            telemetry.addLine("Pinpoint NOT FOUND: add \"" + MainTeleOp.PINPOINT_NAME
                    + "\" (goBILDA Pinpoint) to the DS config, Expansion Hub I2C bus 1");
            telemetry.update();
            waitForStart();
            return;
        }
        // Exactly Main's odometry settings, full reset to 0 (waits until it really reads 0). Robot must stand still.
        telemetry.addLine("Resetting the odometry, don't touch the robot...");
        telemetry.update();
        boolean resetOk = PinpointReset.resetToZero(this, pinpoint,
                MainTeleOp.PINPOINT_X_POD_OFFSET_MM, MainTeleOp.PINPOINT_Y_POD_OFFSET_MM, MainTeleOp.PINPOINT_TICKS_PER_MM,
                MainTeleOp.PINPOINT_X_DIRECTION, MainTeleOp.PINPOINT_Y_DIRECTION);
        int badReadsInARow = 0;

        // Drive motors, set up like in Main.
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft   = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight  = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // No power ramp (removed from Main and here on 2026-12-08), so the tuned numbers behave the same as in Main.

        loadMainValues();
        GoToPose controller = new GoToPose();
        boolean driving = false;   // a drive (home / test spot) is running
        int selected = 0;

        // "Home" in the odometry frame (CROSS moves it). The test spot is measured from home, in home's direction.
        double homeX = 0, homeY = 0, homeH = 0;

        Mode mode = Mode.MANUAL;
        boolean backAndForth = false;
        Mode nextAfterWait = Mode.TO_HOME;
        ElapsedTime driveTimer = new ElapsedTime();
        ElapsedTime waitTimer = new ElapsedTime();
        String note = "SQUARE = home, CIRCLE = test spot, TRIANGLE = back and forth";

        // Results of the current / last drive.
        double startDistCm = 0, startHeadErrDeg = 0;
        double dirX = 0, dirY = 0;              // unit arrow from the start toward the target
        double overshootCm = 0, overshootDeg = 0;
        String lastResult = "none yet";

        // Loop speed counter.
        ElapsedTime rateTimer = new ElapsedTime();
        int loops = 0;
        double loopsPerSecond = 0;

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("Go Home Tuner. Press START. Nothing moves until you press a button after START.");
            telemetry.addData("odometry", "%s, reset to 0: %s", pinpoint.getDeviceStatus(),
                    resetOk ? "OK" : "FAILED (keep the robot still, STOP and INIT again)");
            telemetry.update();
            sleep(50);
        }
        rateTimer.reset();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            loops++;
            if (rateTimer.seconds() >= 1.0) {
                loopsPerSecond = loops / rateTimer.seconds();
                loops = 0;
                rateTimer.reset();
            }

            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.CM);
            double y = pose.getY(DistanceUnit.CM);
            double h = pose.getHeading(AngleUnit.DEGREES);
            double turnRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            badReadsInARow = status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ ? badReadsInARow + 1 : 0;
            // Usable: READY, or a few garbled reads (the driver keeps the last good numbers), and reset OK at INIT.
            boolean odometryOk = resetOk && (status == GoBildaPinpointDriver.DeviceStatus.READY
                    || (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ && badReadsInARow < 5));

            boolean square = gamepad1.squareWasPressed();
            boolean circle = gamepad1.circleWasPressed();
            boolean triangle = gamepad1.triangleWasPressed();
            boolean cross = gamepad1.crossWasPressed();
            boolean options = gamepad1.optionsWasPressed();
            boolean dUp = gamepad1.dpadUpWasPressed();
            boolean dDown = gamepad1.dpadDownWasPressed();
            boolean dLeft = gamepad1.dpadLeftWasPressed();
            boolean dRight = gamepad1.dpadRightWasPressed();
            boolean lb = gamepad1.leftBumperWasPressed();
            boolean rb = gamepad1.rightBumperWasPressed();
            boolean sticks = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.1
                    || Math.abs(gamepad1.right_stick_x) > 0.1;

            // ---- change the numbers (works any time, also while driving)
            if (dUp) selected = (selected + NAMES.length - 1) % NAMES.length;
            if (dDown) selected = (selected + 1) % NAMES.length;
            double change = (dRight ? 1 : 0) - (dLeft ? 1 : 0) + (rb ? 10 : 0) - (lb ? 10 : 0);
            if (change != 0) {
                values[selected] = round(values[selected] + change * STEPS[selected]);
                if (selected < TEST_X && values[selected] < 0) {
                    values[selected] = 0;   // gains and limits can't go below 0
                }
            }
            if (options) {
                loadMainValues();
                note = "numbers back to Main's";
            }

            // ---- what to do
            boolean anyCommand = square || circle || triangle || cross;
            if (mode != Mode.MANUAL && (sticks || anyCommand)) {
                mode = Mode.MANUAL;   // a stick or button stops any automatic drive
                backAndForth = false;
                note = sticks ? "stopped (stick)" : "stopped";
                if (!sticks) {
                    anyCommand = false;   // this press only stopped it
                }
            }
            if (mode == Mode.MANUAL && anyCommand) {
                if (cross) {
                    homeX = x;
                    homeY = y;
                    homeH = h;
                    note = "HOME = here";
                    gamepad1.rumble(200);
                } else if (!odometryOk) {
                    note = "can't: odometry " + status;
                    gamepad1.rumble(1000);
                } else {
                    mode = square ? Mode.TO_HOME : Mode.TO_TEST;
                    backAndForth = triangle;
                    note = "";
                }
            }
            if (mode != Mode.MANUAL && !odometryOk) {
                mode = Mode.MANUAL;   // never drive on odometry numbers we can't trust
                backAndForth = false;
                note = "stopped: odometry " + status;
                gamepad1.rumble(1000);
            }
            if (mode == Mode.WAITING && waitTimer.seconds() > WAIT_BETWEEN_S) {
                mode = nextAfterWait;
            }

            // Target of the current drive: home, or the test spot measured from home in home's direction.
            double hr = Math.toRadians(homeH);
            double testX = homeX + values[TEST_X] * Math.cos(hr) - values[TEST_Y] * Math.sin(hr);
            double testY = homeY + values[TEST_X] * Math.sin(hr) + values[TEST_Y] * Math.cos(hr);
            double testH = AngleUnit.normalizeDegrees(homeH + values[TEST_H]);
            boolean toTest = mode == Mode.TO_TEST;
            double tx = toTest ? testX : homeX;
            double ty = toTest ? testY : homeY;
            double th = toTest ? testH : homeH;

            // A drive just started: remember where from, for the overshoot numbers.
            if ((mode == Mode.TO_HOME || mode == Mode.TO_TEST) && !driving) {
                driving = true;
                controller.reset();
                driveTimer.reset();
                startDistCm = Math.hypot(tx - x, ty - y);
                startHeadErrDeg = AngleUnit.normalizeDegrees(th - h);
                dirX = startDistCm > 0.5 ? (tx - x) / startDistCm : 0;
                dirY = startDistCm > 0.5 ? (ty - y) / startDistCm : 0;
                overshootCm = 0;
                overshootDeg = 0;
            }

            double forward = 0, right = 0, turn = 0;
            if (mode == Mode.TO_HOME || mode == Mode.TO_TEST) {
                applyValues(controller);
                boolean arrived = controller.update(x, y, h, turnRate, tx, ty, th);
                // Overshoot = how far it went PAST the target, along the line it came from.
                overshootCm = Math.max(overshootCm, (x - tx) * dirX + (y - ty) * dirY);
                if (Math.abs(startHeadErrDeg) > controller.doneDeg) {
                    overshootDeg = Math.max(overshootDeg, -controller.headingErrorDeg * Math.signum(startHeadErrDeg));
                }
                if (arrived || driveTimer.seconds() > TIMEOUT_S) {
                    lastResult = String.format("%s %s in %.2f s (%.0f cm, %.0f deg). Overshoot %.1f cm, %.1f deg. Left over %.1f cm, %.1f deg",
                            toTest ? "TEST SPOT" : "HOME", arrived ? "arrived" : "NOT arrived (timeout)",
                            driveTimer.seconds(), startDistCm, Math.abs(startHeadErrDeg), overshootCm, overshootDeg,
                            controller.distanceCm, Math.abs(controller.headingErrorDeg));
                    driving = false;
                    if (backAndForth && arrived) {
                        mode = Mode.WAITING;
                        nextAfterWait = toTest ? Mode.TO_HOME : Mode.TO_TEST;
                        waitTimer.reset();
                    } else {
                        mode = Mode.MANUAL;
                        gamepad1.rumble(arrived ? 300 : 1000);
                    }
                } else {
                    forward = controller.forwardPower;
                    right = controller.rightPower;
                    turn = controller.clockwisePower;
                }
            } else {
                driving = false;
                if (mode == Mode.MANUAL) {
                    // Drive by hand, robot-centric (left stick drive / strafe, right stick turn).
                    forward = -gamepad1.left_stick_y;
                    right = gamepad1.left_stick_x;
                    turn = gamepad1.right_stick_x;
                }
            }

            // Mecanum: EXACTLY Main's sin/cos mix (robot-centric), so the tuned numbers behave the same in Main.
            double power = Math.hypot(right, forward);
            double theta = Math.atan2(forward, right);
            double sin = Math.sin(theta - Math.PI / 4);
            double cos = Math.cos(theta - Math.PI / 4);
            double maxSc = Math.max(Math.abs(sin), Math.abs(cos));
            double fl = power * cos / maxSc + turn;
            double fr = power * sin / maxSc - turn;
            double rl = power * sin / maxSc + turn;
            double rr = power * cos / maxSc - turn;
            double scale = power + Math.abs(turn);
            if (scale > 1) {
                fl /= scale;
                fr /= scale;
                rl /= scale;
                rr /= scale;
            }
            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            rearLeft.setPower(rl);
            rearRight.setPower(rr);

            // ---- telemetry
            telemetry.addData("loop", "%.0f per second", loopsPerSecond);
            telemetry.addData("mode", "%s %s", mode, backAndForth ? "(back and forth)" : "");
            if (!note.isEmpty()) {
                telemetry.addLine(note);
            }
            telemetry.addLine("LAST DRIVE: " + lastResult);
            if (mode == Mode.TO_HOME || mode == Mode.TO_TEST) {
                telemetry.addData("now", "%.1f cm to go, %.1f deg to turn, speed %.0f cm/s",
                        controller.distanceCm, controller.headingErrorDeg, controller.speedCmPerS);
            }
            telemetry.addLine("NUMBERS (DPAD up/down = choose, left/right = change, LB/RB = 10 steps):");
            for (int i = 0; i < NAMES.length; i++) {
                telemetry.addLine(String.format("%s %s = %s", i == selected ? ">>" : "   ", NAMES[i], fmt(values[i])));
            }
            telemetry.addLine(String.format("odometry: X %.1f  Y %.1f cm  heading %.1f deg  [%s]", x, y, h, status));
            telemetry.addLine("SQUARE home, CIRCLE test spot, TRIANGLE back+forth, CROSS home=here, OPTIONS = Main's numbers");
            telemetry.update();
        }
    }

    void loadMainValues() {
        values[0] = MainTeleOp.HOME_DRIVE_KP;
        values[1] = MainTeleOp.HOME_DRIVE_KD;
        values[2] = MainTeleOp.HOME_DRIVE_KS;
        values[3] = MainTeleOp.HOME_DRIVE_MAX;
        values[4] = MainTeleOp.HOME_TURN_KP;
        values[5] = MainTeleOp.HOME_TURN_KD;
        values[6] = MainTeleOp.HOME_TURN_KS;
        values[7] = MainTeleOp.HOME_TURN_MAX;
        values[8] = MainTeleOp.HOME_DONE_CM;
        values[9] = MainTeleOp.HOME_DONE_DEG;
        values[TEST_X] = 100;
        values[TEST_Y] = 0;
        values[TEST_H] = 0;
    }

    void applyValues(GoToPose c) {
        c.driveKp = values[0];
        c.driveKd = values[1];
        c.driveKs = values[2];
        c.driveMax = values[3];
        c.turnKp = values[4];
        c.turnKd = values[5];
        c.turnKs = values[6];
        c.turnMax = values[7];
        c.doneCm = values[8];
        c.doneDeg = values[9];
    }

    // Keeps the numbers tidy (0.1 + 0.2 = 0.30000000000000004 otherwise).
    static double round(double v) {
        return Math.round(v * 100000.0) / 100000.0;
    }

    static String fmt(double v) {
        String s = String.format("%.4f", v);
        s = s.replaceAll("0+$", "");
        return s.endsWith(".") ? s.substring(0, s.length() - 1) : s;
    }
}
