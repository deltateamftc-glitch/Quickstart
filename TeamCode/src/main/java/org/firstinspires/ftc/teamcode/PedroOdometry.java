package org.firstinspires.ftc.teamcode;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// Where the robot is on the field, by PEDRO PATHING's Pinpoint localizer (2026-12-08), plus the live field view on
// Panels (http://192.168.43.1:8001 in the browser, on the robot's Wi-Fi).
//
// Pedro does the odometry math (pods + gyro -> X, Y, heading) in INCHES / RADIANS. This class is the ONE place where
// that is turned into our cm / degrees, so no other code has to think about inches.
//
// FIELD COORDINATES (ours, also given to Pedro, in cm here), seen from the AUDIENCE:
//   (0, 0) = the corner of tile A1 (bottom left), X = toward column F (right), Y = toward row 6 (away from the audience),
//   heading 0 = facing +X (toward the blue wall), + = counterclockwise. One tile = 60.96 cm, the field = 365.76 cm.
// At INIT the Pinpoint is reset, then told "you are at the chosen start position" (setFieldPoseCm). From then on it
// counts in field coordinates by itself: X / Y / heading here ARE the field position. Since 2026-12-16 the AprilTags
// correct X / Y at the shooting spots (teamcode/TagPositionFix): the correction is added on top here (correct()), the
// Pinpoint itself is never reset in a match.
public class PedroOdometry {

    public static final double CM_PER_INCH = 2.54;
    // This many garbled Pinpoint reads IN A ROW = the odometry is stuck (one now and then is harmless).
    public static final int BAD_READS_IN_A_ROW_LIMIT = 5;
    // Gyro creep check (while the pods don't move, the heading must not change): more than this = warning.
    public static final double DRIFT_WARN_DEG_PER_S = 0.3;

    public final GoBildaPinpointDriver pinpoint;   // null = "pinpoint" is missing from the DS config
    private PinpointLocalizer localizer;            // Pedro's localizer (made after the first reset)

    public boolean resetOk = false;
    public int firmware = 0;

    // Results of the last update().
    public double xCm, yCm, headingDeg, turnRateDegPerS;
    // AprilTag correction so far (2026-12-16): already included in xCm / yCm.
    public double correctionXCm = 0, correctionYCm = 0;
    public GoBildaPinpointDriver.DeviceStatus status = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    public int badReads = 0;
    public int badReadsInARow = 0;

    // Gyro creep check.
    public double driftDegPerS = 0;     // the last measured creep while standing still (deg/s)
    public boolean driftMeasured = false;
    private long driftStartNanos = 0;
    private int driftStartX, driftStartY;
    private double driftStartHeading;

    public PedroOdometry(LinearOpMode opMode) {
        // tryGet: if "pinpoint" is missing from the DS config, the OpMode still runs (no position then).
        pinpoint = opMode.hardwareMap.tryGet(GoBildaPinpointDriver.class, Constants.PINPOINT_NAME);
    }

    public boolean found() {
        return pinpoint != null;
    }

    // Full reset to 0 + gyro calibration. THE ROBOT MUST STAND STILL. Call it in INIT (also again to recalibrate).
    public boolean reset(LinearOpMode opMode) {
        if (pinpoint == null) {
            return false;
        }
        resetOk = PinpointReset.resetToZero(opMode, pinpoint, Constants.X_POD_OFFSET_MM, Constants.Y_POD_OFFSET_MM,
                Constants.TICKS_PER_MM, Constants.X_POD_DIRECTION, Constants.Y_POD_DIRECTION);
        if (localizer == null) {
            // Pedro's localizer writes the same settings again (from pedro/Constants) and does NOT reset (resetMode NONE).
            localizer = Constants.createLocalizer(opMode.hardwareMap);
            firmware = pinpoint.getDeviceVersion();   // read once (not in the per-loop read, each call costs time)
        }
        driftMeasured = false;
        driftStartNanos = 0;
        update();
        podXAtReset = pinpoint.getEncoderX();
        podYAtReset = pinpoint.getEncoderY();
        return resetOk;
    }

    // CONTINUE WITHOUT A RESET (2026-12-12), for the teleop right after an auto: the Pinpoint stayed powered and kept
    // counting, and its gyro was calibrated at the auto's INIT, so we just keep reading it. Position AND heading stay
    // exactly where the auto left them (no zeroing, no new gyro calibration). Returns false if the Pinpoint isn't
    // READY: then use reset() + setFieldPoseCm() instead.
    // correctionX / Y = the AprilTag correction the auto ended with (the Pinpoint itself doesn't know about it).
    public boolean continueWithoutReset(LinearOpMode opMode, double correctionX, double correctionY) {
        if (pinpoint == null) {
            return false;
        }
        correctionXCm = correctionX;
        correctionYCm = correctionY;
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.LOCAL_TEST);
        if (localizer == null) {
            // resetMode NONE: making the localizer does not touch the position (it only writes the same settings).
            localizer = Constants.createLocalizer(opMode.hardwareMap);
            firmware = pinpoint.getDeviceVersion();
        }
        driftMeasured = false;
        driftStartNanos = 0;
        update();
        podXAtReset = pinpoint.getEncoderX();
        podYAtReset = pinpoint.getEncoderY();
        resetOk = status == GoBildaPinpointDriver.DeviceStatus.READY;
        PinpointReset.lastMessage = resetOk ? "not reset: continuing from the auto (gyro calibrated at the auto's INIT)"
                : "continuing from the auto FAILED (status " + status + ")";
        return resetOk;
    }

    // How far each pod wheel rolled since the last reset (straight from the counts, no heading math).
    // (2026-12-08) The Pinpoint's getEncoderX / Y are RAW counters: they count from when the robot was switched on,
    // a reset does NOT zero them, and the direction setting (X_POD_DIRECTION / Y_POD_DIRECTION) does NOT flip them
    // (it only flips them inside the Pinpoint's position math). So here we subtract the count at the reset AND apply
    // the direction ourselves, so these numbers go the same way as the real position: forward = X up, left = Y up.
    private int podXAtReset = 0, podYAtReset = 0;

    private static int sign(GoBildaPinpointDriver.EncoderDirection direction) {
        return direction == GoBildaPinpointDriver.EncoderDirection.REVERSED ? -1 : 1;
    }

    // Counts since the reset, with the direction applied (push forward 100 cm -> about +19,900 with our 4-Bar pods).
    public int podXCountsSinceReset() {
        return pinpoint == null ? 0 : sign(Constants.X_POD_DIRECTION) * (pinpoint.getEncoderX() - podXAtReset);
    }

    public int podYCountsSinceReset() {
        return pinpoint == null ? 0 : sign(Constants.Y_POD_DIRECTION) * (pinpoint.getEncoderY() - podYAtReset);
    }

    public double podXCm() {
        return podXCountsSinceReset() / Constants.TICKS_PER_MM / 10.0;
    }

    public double podYCm() {
        return podYCountsSinceReset() / Constants.TICKS_PER_MM / 10.0;
    }

    // "The robot is HERE on the field now" (cm, degrees). Used at INIT for the chosen start position.
    // The driver's bad-read check is off for a moment, so the jump to the new position isn't thrown away.
    public void setFieldPoseCm(LinearOpMode opMode, double xCmNew, double yCmNew, double headingDegNew) {
        if (localizer == null) {
            return;
        }
        correctionXCm = 0;   // a new position: the old AprilTag correction means nothing any more
        correctionYCm = 0;
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.NONE);
        localizer.setPose(new Pose(xCmNew / CM_PER_INCH, yCmNew / CM_PER_INCH, Math.toRadians(headingDegNew)));
        for (int i = 0; i < 10 && !opMode.isStopRequested(); i++) {
            opMode.sleep(10);
            update();
            if (Math.hypot(xCm - xCmNew, yCm - yCmNew) < 1 && Math.abs(AngleUnit.normalizeDegrees(headingDeg - headingDegNew)) < 1) {
                break;
            }
        }
        pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.LOCAL_TEST);
        driftStartNanos = 0;   // the heading jumped on purpose: start the creep check again
    }

    // Moves the position by this much from now on (AprilTag correction, field cm). The heading is not touched.
    public void correct(double dxCm, double dyCm) {
        correctionXCm += dxCm;
        correctionYCm += dyCm;
        xCm += dxCm;
        yCm += dyCm;
    }

    // Once per loop: Pedro reads the Pinpoint and works out the pose.
    public void update() {
        if (localizer == null) {
            return;
        }
        localizer.update();
        status = pinpoint.getDeviceStatus();
        // FAULT_BAD_READ = this read came through garbled; the driver then keeps the last good numbers.
        if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
            badReads++;
            badReadsInARow++;
        } else {
            badReadsInARow = 0;
        }
        Pose pose = localizer.pose();
        xCm = pose.x() * CM_PER_INCH + correctionXCm;
        yCm = pose.y() * CM_PER_INCH + correctionYCm;
        headingDeg = AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading()));
        turnRateDegPerS = Math.toDegrees(localizer.velocity().omega);
        updateDriftCheck();
    }

    // Can the automatic drives trust the position? (found, reset OK, not stuck on garbled reads)
    public boolean ok() {
        return localizer != null && resetOk && badReadsInARow < BAD_READS_IN_A_ROW_LIMIT
                && (status == GoBildaPinpointDriver.DeviceStatus.READY
                    || status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ);
    }

    // Gyro creep check: over each second in which the pods did not move (robot standing still), how much did the
    // heading change? A good calibration creeps less than ~0.05 deg/s. More than DRIFT_WARN_DEG_PER_S = recalibrate.
    private void updateDriftCheck() {
        long now = System.nanoTime();
        int px = pinpoint.getEncoderX();
        int py = pinpoint.getEncoderY();
        boolean podsMoved = Math.abs(px - driftStartX) > PinpointReset.STILL_COUNTS
                || Math.abs(py - driftStartY) > PinpointReset.STILL_COUNTS;
        if (driftStartNanos == 0 || podsMoved) {
            driftStartNanos = now;   // (re)start a still window
            driftStartX = px;
            driftStartY = py;
            driftStartHeading = headingDeg;
            return;
        }
        double seconds = (now - driftStartNanos) / 1e9;
        if (seconds >= 2.0) {
            driftDegPerS = AngleUnit.normalizeDegrees(headingDeg - driftStartHeading) / seconds;
            driftMeasured = true;
            driftStartNanos = now;
            driftStartHeading = headingDeg;
        }
    }

    public boolean drifting() {
        return driftMeasured && Math.abs(driftDegPerS) > DRIFT_WARN_DEG_PER_S;
    }

    // ------------------------------------------------------------ Panels field view
    // Draws the robot (circle + a line showing where its FRONT / intake points) and, if given, a target pose
    // (e.g. the shooting spot) on the Panels field. Call once per loop, after update(). Panels only sends it to the
    // browser a few times a second, so this is cheap. Field coordinates in INCHES with Pedro's field layout
    // (0..144, origin at the A1 corner). If the field picture looks turned / mirrored compared to the real field, change
    // FIELD_VIEW_ROTATED_180 (that only changes the picture, never the robot's driving).
    public static final double ROBOT_RADIUS_IN = 9;          // an 18 in robot
    public static final boolean FIELD_VIEW_ROTATED_180 = false;
    private boolean fieldSetUp = false;

    public void drawOnField(double targetXCm, double targetYCm, double targetHeadingDeg) {
        FieldManager field = PanelsField.INSTANCE.getField();
        if (!fieldSetUp) {
            field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
            try {
                field.setBackground(PanelsField.INSTANCE.getImages().getBIOBUZZ().getDARK());
            } catch (Exception e) {
                // no BIOBUZZ picture in this Panels version: keep the default background
            }
            fieldSetUp = true;
        }
        if (localizer != null) {
            drawPose(field, xCm, yCm, headingDeg, PanelsField.INSTANCE.getBLUE(), ROBOT_RADIUS_IN);
        }
        if (!Double.isNaN(targetXCm)) {
            drawPose(field, targetXCm, targetYCm, targetHeadingDeg, PanelsField.INSTANCE.getRED(), 3);
        }
        field.update();
    }

    private static void drawPose(FieldManager field, double xCm, double yCm, double headingDeg, String color, double radiusIn) {
        double x = xCm / CM_PER_INCH;
        double y = yCm / CM_PER_INCH;
        double h = Math.toRadians(headingDeg);
        if (FIELD_VIEW_ROTATED_180) {
            x = 144 - x;
            y = 144 - y;
            h += Math.PI;
        }
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 0.75);
        field.moveCursor(x, y);
        field.circle(radiusIn);
        field.moveCursor(x, y);
        field.line(x + radiusIn * Math.cos(h), y + radiusIn * Math.sin(h));   // the front (intake side)
    }
}
