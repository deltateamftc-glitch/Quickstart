package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// Full reset of the goBILDA Pinpoint at the start of an OpMode (2026-12-07, improved 2026-12-08): settings written
// again, position and heading to 0, gyro recalibrated, and it WAITS until the Pinpoint really reports X 0 / Y 0 /
// heading 0. Used by every OpMode that uses the Pinpoint (Main, Secondary, Go Home Tuner, Pinpoint Calibration).
//
// Why the extra care:
//  1) The Pinpoint keeps its position between OpModes (it stays powered), and so does the SDK's Pinpoint driver object,
//     which remembers the last numbers it read. The driver throws away any new number that jumps more than 5 m (or
//     about 20 turns of heading) from the last one, calling it a "bad read", and keeps the OLD number instead. So the
//     jump back to 0 could be thrown away again and again. Here that check is switched off while resetting.
//  2) (2026-12-08) THE GYRO CALIBRATION NEEDS A STILL ROBOT. The Pinpoint measures the gyro's "zero" during the
//     ~0.25 s after a reset. If the robot moves then (somebody pushes it to try the odometry), that motion is taken
//     as the zero: afterwards the heading slowly creeps all the time, and heading hold follows it, so the robot
//     turns slowly by itself. The old version even made it worse: a pushed robot is not at X 0, so it reset (and
//     recalibrated) again and again WHILE being pushed. Now it watches the pod counts during the calibration and
//     only accepts a calibration during which the robot stood still. lastMessage says what happened.
public final class PinpointReset {

    private PinpointReset() {
    }

    static final double WAIT_FOR_CALIBRATION_S = 0.35;   // the gyro calibration takes about 0.25 s
    static final double GIVE_UP_S = 3.0;                 // try (and reset again) for this long at most
    static final double ZERO_MM = 5;                     // "at 0" = closer than this...
    static final double ZERO_DEG = 0.5;                  // ...and straighter than this
    static final int STILL_COUNTS = 20;                  // pods moved less than this (about 1 mm with our goBILDA 4-Bar pods, 19.9 counts / mm) = robot stood still

    // What the last reset did, for the telemetry ("OK", or why not).
    public static String lastMessage = "not reset yet";

    // Writes the settings, resets to 0, waits until it reads 0. THE ROBOT MUST STAND STILL (gyro calibration).
    // Returns true if the Pinpoint is READY and at 0 afterwards AND the robot stood still while the gyro calibrated.
    // Call it during INIT.
    public static boolean resetToZero(LinearOpMode opMode, GoBildaPinpointDriver pinpoint,
                                      double xPodOffsetMm, double yPodOffsetMm, double ticksPerMm,
                                      GoBildaPinpointDriver.EncoderDirection xDirection,
                                      GoBildaPinpointDriver.EncoderDirection yDirection) {
        // Accept any number while resetting (see 1 above), so the jump to 0 isn't thrown away.
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.NONE);

        pinpoint.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
        pinpoint.setEncoderResolution(ticksPerMm, DistanceUnit.MM);
        pinpoint.setEncoderDirections(xDirection, yDirection);
        opMode.sleep(20);   // give the Pinpoint a moment to take the settings

        boolean ok = false;
        boolean movedDuringCalibration = false;
        ElapsedTime total = new ElapsedTime();
        while (!ok && total.seconds() < GIVE_UP_S && !opMode.isStopRequested()) {
            // Pod counts before the calibration (the raw counts are not changed by a reset).
            pinpoint.update();
            int startX = pinpoint.getEncoderX();
            int startY = pinpoint.getEncoderY();

            pinpoint.resetPosAndIMU();
            ElapsedTime wait = new ElapsedTime();
            while (wait.seconds() < WAIT_FOR_CALIBRATION_S && !opMode.isStopRequested()) {
                opMode.sleep(20);
            }
            pinpoint.update();
            movedDuringCalibration = Math.abs(pinpoint.getEncoderX() - startX) > STILL_COUNTS
                    || Math.abs(pinpoint.getEncoderY() - startY) > STILL_COUNTS;
            if (movedDuringCalibration) {
                continue;   // calibrated while moving = a creeping heading: do it again
            }

            // Read a few times: is it READY and really at 0?
            for (int i = 0; i < 10 && !ok && !opMode.isStopRequested(); i++) {
                pinpoint.update();
                double x = pinpoint.getPosX(DistanceUnit.MM);
                double y = pinpoint.getPosY(DistanceUnit.MM);
                double h = pinpoint.getHeading(AngleUnit.DEGREES);
                ok = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                        && Math.abs(x) < ZERO_MM && Math.abs(y) < ZERO_MM && Math.abs(h) < ZERO_DEG;
                if (!ok) {
                    opMode.sleep(20);
                }
            }
        }

        // Normal checking again: a garbled read is thrown away and the last good number kept.
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.LOCAL_TEST);
        if (ok) {
            lastMessage = "OK (robot stood still, gyro calibrated)";
        } else if (movedDuringCalibration) {
            lastMessage = "FAILED: the robot MOVED while the gyro calibrated (heading would creep). Keep it still and recalibrate";
        } else {
            lastMessage = "FAILED: the Pinpoint did not read 0 (status " + pinpoint.getDeviceStatus() + ")";
        }
        return ok;
    }
}
