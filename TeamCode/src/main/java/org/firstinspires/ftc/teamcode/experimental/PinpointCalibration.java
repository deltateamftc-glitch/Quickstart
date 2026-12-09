package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
import org.firstinspires.ftc.teamcode.PinpointReset;

// Pinpoint Calibration (2026-12-07): checks and measures the goBILDA Pinpoint odometry settings that Main uses.
// It uses Main's ticks / mm and encoder directions (MainTeleOp.PINPOINT_*), so it tests exactly what Main runs.
// The pod offsets are set to 0 here on purpose: the spin test measures them.
//
// Do the steps in this order (each needs the one before it to be right):
//   1) DIRECTIONS: push the robot forward (intake first): X must go UP. Push it to the left (Control Hub side):
//      Y must go UP. Turn it to the left (counterclockwise): heading must go UP.
//      Wrong X / Y -> flip PINPOINT_X_DIRECTION / PINPOINT_Y_DIRECTION in Main.
//      Wrong heading -> the Pinpoint is mounted upside down (label must face up).
//   2) DISTANCE: put tape on the floor. CROSS = zero here. Push the robot EXACTLY 100 cm straight forward.
//      The telemetry shows the PINPOINT_TICKS_PER_MM to put into Main (same for a 100 cm push sideways).
//   3) OFFSETS: robot on open floor, at least 60 cm from anything. SQUARE = it spins 180 deg counterclockwise by
//      itself, CIRCLE = 180 deg clockwise. After each spin the telemetry shows PINPOINT_X_POD_OFFSET_MM /
//      PINPOINT_Y_POD_OFFSET_MM (and the average of both spins). Do both, maybe twice; numbers should agree within
//      a few mm. Any stick or button stops a spin.
//   4) GYRO (optional, usually not needed): CROSS, then turn the robot EXACTLY 10 full turns (drive it, or by hand)
//      and stop facing the same way. "total turned" should say 3600; the yaw scalar suggestion is shown.
//      goBILDA says a needed scalar outside 0.95-1.05 means a bad device.
// TRIANGLE = recalibrate the Pinpoint's gyro (robot must stand still) and zero everything.
//
// How the offset math works: with offsets 0, the Pinpoint tracks the point where the two pods' lines cross
// (Y pod's forward position, X pod's sideways position). When the robot spins in place, that point moves on a
// circle around the turning center, so from how far it moved and how much the robot turned we get where it is.
@TeleOp(name = "Pinpoint Calibration", group = "Test")
public class PinpointCalibration extends LinearOpMode {

    static final double SPIN_POWER = 0.3;        // turn power during the spin test (slow = less wheel slip)
    static final double SPIN_DEG = 180;          // how far the spin test turns
    static final double SPIN_TIMEOUT_S = 10;     // gives up if it didn't get there by then
    static final double SETTLE_S = 0.5;          // waits this long after stopping before reading the result
    static final double PUSH_TEST_CM = 100;      // the distance you push in step 2
    static final double YAW_TEST_DEG = 3600;     // 10 full turns in step 4

    enum Spin { IDLE, TURNING, SETTLING }

    double yawScalar = 1;   // the Pinpoint's current yaw scalar, read once at INIT
    int firmware = 0;       // the Pinpoint's firmware version, read once at INIT (each read costs an I2C read)

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, MainTeleOp.PINPOINT_NAME);
        if (pinpoint == null) {
            telemetry.addLine("Pinpoint NOT FOUND: add \"" + MainTeleOp.PINPOINT_NAME
                    + "\" (goBILDA Pinpoint) to the DS config, Expansion Hub I2C bus 1");
            telemetry.update();
            waitForStart();
            return;
        }
        // Main's ticks / mm and directions, offsets 0 on purpose (see the top of the file); full reset to 0.
        // The robot must stand still now.
        telemetry.addLine("Resetting the odometry, don't touch the robot...");
        telemetry.update();
        resetToZero(pinpoint);
        yawScalar = pinpoint.getYawScalar();
        firmware = pinpoint.getDeviceVersion();

        // Drive motors, set up like in Main (only used by the spin test).
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft   = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight  = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // "Zero here" (CROSS): kept in the code, the Pinpoint itself is not changed.
        double refXmm = 0, refYmm = 0, refHeadingDeg = 0;

        Spin spin = Spin.IDLE;
        int spinDir = 1;   // +1 = counterclockwise (SQUARE), -1 = clockwise (CIRCLE)
        double spinX0 = 0, spinY0 = 0, spinH0 = 0;
        ElapsedTime spinTimer = new ElapsedTime();
        String spinNote = "SQUARE = spin left, CIRCLE = spin right";
        boolean[] haveResult = new boolean[2];   // [0] = counterclockwise spin, [1] = clockwise spin
        double[] resultXOffset = new double[2];
        double[] resultYOffset = new double[2];

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("Press START. The robot only moves during the spin test (SQUARE / CIRCLE).");
            addLiveTelemetry(pinpoint, refXmm, refYmm, refHeadingDeg);
            telemetry.update();
            sleep(20);
        }

        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double xMm = pose.getX(DistanceUnit.MM);
            double yMm = pose.getY(DistanceUnit.MM);
            double totalHeadingDeg = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);   // keeps counting past 180

            boolean crossPressed = gamepad1.crossWasPressed();
            boolean trianglePressed = gamepad1.triangleWasPressed();
            boolean squarePressed = gamepad1.squareWasPressed();
            boolean circlePressed = gamepad1.circleWasPressed();
            boolean sticks = Math.abs(gamepad1.left_stick_x) > 0.2 || Math.abs(gamepad1.left_stick_y) > 0.2
                    || Math.abs(gamepad1.right_stick_x) > 0.2 || Math.abs(gamepad1.right_stick_y) > 0.2;

            if (spin != Spin.IDLE) {
                // ---------------------------------------- spin test running
                if (sticks || crossPressed || trianglePressed || squarePressed || circlePressed) {
                    spin = Spin.IDLE;
                    spinNote = "stopped";
                } else if (spin == Spin.TURNING) {
                    double turnedDeg = (totalHeadingDeg - spinH0) * spinDir;
                    if (turnedDeg >= SPIN_DEG) {
                        spin = Spin.SETTLING;   // stop, let it come to rest, then read
                        spinTimer.reset();
                    } else if (spinTimer.seconds() > SPIN_TIMEOUT_S) {
                        spin = Spin.IDLE;
                        spinNote = turnedDeg < -20
                                ? "FAILED: the heading went the WRONG WAY. Is the Pinpoint upside down?"
                                : "FAILED: didn't turn " + (int) SPIN_DEG + " deg in time (status READY? wheels slipping?)";
                    }
                } else if (spinTimer.seconds() > SETTLE_S) {
                    // ---------------------------------------- spin done: work out the offsets
                    spin = Spin.IDLE;
                    double h0 = Math.toRadians(spinH0);
                    double dx = xMm - spinX0;
                    double dy = yMm - spinY0;
                    // How the tracked point moved, seen from the robot as it stood at the start.
                    double fwd = dx * Math.cos(h0) + dy * Math.sin(h0);
                    double left = -dx * Math.sin(h0) + dy * Math.cos(h0);
                    // It moved by (R(turn) - I) * p, where p = where it sits on the robot. Solve for p.
                    double turn = Math.toRadians(totalHeadingDeg - spinH0);
                    double a = Math.cos(turn) - 1;
                    double b = Math.sin(turn);
                    double den = a * a + b * b;
                    if (den < 1) {
                        spinNote = "FAILED: turned too little to measure";
                    } else {
                        double pForwardMm = (a * fwd + b * left) / den;   // = the Y pod's forward offset
                        double pLeftMm = (-b * fwd + a * left) / den;     // = the X pod's sideways offset
                        int i = spinDir > 0 ? 0 : 1;
                        haveResult[i] = true;
                        resultXOffset[i] = pLeftMm;
                        resultYOffset[i] = pForwardMm;
                        spinNote = String.format("done, turned %.0f deg", Math.toDegrees(turn));
                        gamepad1.rumble(300);
                    }
                }
            } else if (squarePressed || circlePressed) {
                // ---------------------------------------- start a spin test
                spin = Spin.TURNING;
                spinDir = squarePressed ? 1 : -1;
                spinX0 = xMm;
                spinY0 = yMm;
                spinH0 = totalHeadingDeg;
                spinTimer.reset();
                spinNote = "spinning... (any stick / button = stop)";
            } else if (crossPressed) {
                refXmm = xMm;
                refYmm = yMm;
                refHeadingDeg = totalHeadingDeg;
                gamepad1.rumble(200);
            } else if (trianglePressed) {
                resetToZero(pinpoint);   // robot must stand still (takes about half a second)
                refXmm = 0;
                refYmm = 0;
                refHeadingDeg = 0;
                gamepad1.rumble(200);
            }

            // Positive turn = clockwise (like Main), so counterclockwise = negative.
            double turnPower = spin == Spin.TURNING ? -spinDir * SPIN_POWER : 0;
            frontLeft.setPower(turnPower);
            frontRight.setPower(-turnPower);
            rearLeft.setPower(turnPower);
            rearRight.setPower(-turnPower);

            // ---------------------------------------- telemetry
            addLiveTelemetry(pinpoint, refXmm, refYmm, refHeadingDeg);

            telemetry.addLine();
            telemetry.addLine("STEP 3, OFFSETS: " + spinNote);
            String[] names = {"left spin ", "right spin"};
            for (int i = 0; i < 2; i++) {
                if (haveResult[i]) {
                    telemetry.addLine(String.format("  %s: X_POD_OFFSET %.1f mm, Y_POD_OFFSET %.1f mm",
                            names[i], resultXOffset[i], resultYOffset[i]));
                }
            }
            if (haveResult[0] && haveResult[1]) {
                telemetry.addLine(String.format("  AVERAGE -> put in Main: PINPOINT_X_POD_OFFSET_MM = %.1f, PINPOINT_Y_POD_OFFSET_MM = %.1f",
                        (resultXOffset[0] + resultXOffset[1]) / 2, (resultYOffset[0] + resultYOffset[1]) / 2));
            }
            telemetry.addLine(String.format("  (Main now: X_POD %.2f, Y_POD %.2f; from the CAD)",
                    MainTeleOp.PINPOINT_X_POD_OFFSET_MM, MainTeleOp.PINPOINT_Y_POD_OFFSET_MM));
            telemetry.addLine("CROSS = zero here, TRIANGLE = recalibrate gyro + zero (stand still!)");
            telemetry.update();
        }
    }

    // Full reset with Main's ticks / mm and directions, but offsets 0 (this OpMode measures them).
    boolean resetOk = false;

    void resetToZero(GoBildaPinpointDriver pinpoint) {
        resetOk = PinpointReset.resetToZero(this, pinpoint, 0, 0, MainTeleOp.PINPOINT_TICKS_PER_MM,
                MainTeleOp.PINPOINT_X_DIRECTION, MainTeleOp.PINPOINT_Y_DIRECTION);
    }

    // Position / heading since the last "zero here" (CROSS), seen from the robot as it stood then,
    // and the suggestions for steps 2 and 4.
    void addLiveTelemetry(GoBildaPinpointDriver pinpoint, double refXmm, double refYmm, double refHeadingDeg) {
        Pose2D pose = pinpoint.getPosition();
        double dx = pose.getX(DistanceUnit.MM) - refXmm;
        double dy = pose.getY(DistanceUnit.MM) - refYmm;
        double h = Math.toRadians(refHeadingDeg);
        double fwdCm = (dx * Math.cos(h) + dy * Math.sin(h)) / 10;
        double leftCm = (-dx * Math.sin(h) + dy * Math.cos(h)) / 10;
        double turnedDeg = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES) - refHeadingDeg;

        telemetry.addData("status", "%s (firmware v%d), reset to 0: %s", pinpoint.getDeviceStatus(), firmware,
                resetOk ? "OK" : "FAILED (keep the robot still, TRIANGLE)");
        telemetry.addLine(String.format("STEP 1: X %.1f cm (forward)   Y %.1f cm (left)   heading %.1f deg (left = +)",
                fwdCm, leftCm, pose.getHeading(AngleUnit.DEGREES)));
        telemetry.addLine(String.format("        pods: X %d, Y %d (counts)", pinpoint.getEncoderX(), pinpoint.getEncoderY()));

        // Step 2: pushed PUSH_TEST_CM but it reads fwdCm -> the right ticks / mm scale by the same amount.
        double pushedCm = Math.max(Math.abs(fwdCm), Math.abs(leftCm));
        if (pushedCm > PUSH_TEST_CM / 2) {
            telemetry.addLine(String.format("STEP 2: if you pushed exactly %.0f cm: PINPOINT_TICKS_PER_MM = %.2f (Main now %.2f)",
                    PUSH_TEST_CM, MainTeleOp.PINPOINT_TICKS_PER_MM * pushedCm / PUSH_TEST_CM, MainTeleOp.PINPOINT_TICKS_PER_MM));
        } else {
            telemetry.addLine("STEP 2: CROSS, then push exactly " + (int) PUSH_TEST_CM + " cm straight");
        }

        // Step 4: turned exactly 10 times but it reads turnedDeg -> yaw scalar.
        if (Math.abs(turnedDeg) > YAW_TEST_DEG / 2) {
            telemetry.addLine(String.format("STEP 4: total turned %.0f deg. If it was exactly 10 turns: yaw scalar %.4f (now %.4f)",
                    turnedDeg, yawScalar * YAW_TEST_DEG / Math.abs(turnedDeg), yawScalar));
        } else {
            telemetry.addLine(String.format("STEP 4: total turned %.0f deg (CROSS, then 10 full turns = 3600)", turnedDeg));
        }
    }
}
