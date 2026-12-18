package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// NOT USED SINCE 2026-12-08 (since 2026-12-16 teamcode/TagPositionFix does the camera correction). Main now gets its field position from Pedro (teamcode/PedroOdometry), with
// no AprilTag position fix until the odometry is proven right. This is the old "odometry + AprilTag fix" mix, for when
// the camera correction comes back.
//
// Where the robot is ON THE FIELD (2026-12-07), built from the Pinpoint odometry and, now and then, an AprilTag fix.
//
// FIELD COORDINATES (ours, in cm, as seen from the audience, like the tile letters / numbers in the game manual):
//   origin (0, 0) = the corner of tile A1 (bottom left, the red GARDEN corner),
//   X = toward column F (to the right, toward the blue wall), Y = toward row 6 (away from the audience),
//   heading 0 deg = facing +X (toward the blue wall), + = counterclockwise (seen from above), so 90 = away from the audience.
//   The field is 365.75 cm (144 in) square, one tile = 60.96 cm.
//
// How it works:
//   1) The Pinpoint measures from where the robot was at INIT (X forward, Y left of the INIT pose). We know where the
//      INIT pose is on the field (the start position chosen at INIT), so the field position = start + turned odometry.
//      The HEADING always comes from the Pinpoint's gyro (it hardly drifts, about 0.1 deg a match). The camera never
//      changes the heading.
//   2) The odometry wheels can slip (a bump, the robot lifted a bit), so the position slowly gets less sure. We keep a
//      number for "how unsure" (a variance, cm^2). It grows with every cm driven.
//   3) An AprilTag fix (the camera sees the HIVE cell's tags while the robot stands still) says where the robot is,
//      with its own "how unsure" (far away / few tags = less sure). The two are mixed by how sure each one is:
//         gain = odometryUnsure / (odometryUnsure + cameraUnsure)        (0 = ignore the camera, 1 = take it fully)
//         position = odometry + gain * (camera - odometry)
//      So a fresh odometry (just after START) changes little, an odometry after a long, bumpy match is mostly replaced.
//      This is a one-step "Kalman filter", the standard way to mix two measurements.
//   4) The fix is kept as a correction (corrX / corrY) added on top of the odometry, so the Pinpoint itself is never
//      reset in the middle of a match (that would also confuse its own bad-read check, see PinpointReset).
//   5) (2026-12-07k) A fix read during a shot is only SAVED, and applied when the next automatic drive starts, so the
//      robot never moves away from the spot it is shooting from (saveCameraFix / applySavedFix).
public class FieldLocalizer {

    // The start pose on the field (where the robot was at INIT).
    private double startX, startY, startHeading;
    // The correction from the AprilTag fixes (added to the odometry position).
    private double corrX, corrY;
    // How unsure the position is now (variance, cm^2). sqrt = "about this many cm off".
    private double varianceCm2;
    // Grows this much (cm^2) per cm driven.
    private final double variancePerCm;

    private boolean haveLast = false;
    private double lastRawX, lastRawY;

    // Result of the last update(): the robot's field pose.
    public double x, y, heading;
    // About the last AprilTag fix, for the telemetry.
    public double lastGain = 0, lastJumpCm = 0;
    public int fixCount = 0;

    public FieldLocalizer(double variancePerCm) {
        this.variancePerCm = variancePerCm;
    }

    // Sets where the robot was at INIT and how sure we are of it (startSigmaCm = about how many cm it may be off).
    public void setStart(double xCm, double yCm, double headingDeg, double startSigmaCm) {
        startX = xCm;
        startY = yCm;
        startHeading = headingDeg;
        corrX = 0;
        corrY = 0;
        varianceCm2 = startSigmaCm * startSigmaCm;
        haveLast = false;
        update(0, 0, 0);
    }

    public double startX() { return startX; }
    public double startY() { return startY; }
    public double startHeading() { return startHeading; }

    // How unsure the position is, about this many cm.
    public double sigmaCm() {
        return Math.sqrt(varianceCm2);
    }

    // Every loop: the Pinpoint's numbers (cm, deg; X forward / Y left of the INIT pose, heading + = counterclockwise).
    public void update(double odoXCm, double odoYCm, double odoHeadingDeg) {
        double h = Math.toRadians(startHeading);
        double rawX = startX + odoXCm * Math.cos(h) - odoYCm * Math.sin(h);
        double rawY = startY + odoXCm * Math.sin(h) + odoYCm * Math.cos(h);
        if (haveLast) {
            varianceCm2 += variancePerCm * Math.hypot(rawX - lastRawX, rawY - lastRawY);
        }
        haveLast = true;
        lastRawX = rawX;
        lastRawY = rawY;
        x = rawX + corrX;
        y = rawY + corrY;
        heading = AngleUnit.normalizeDegrees(startHeading + odoHeadingDeg);
    }

    // A camera fix: the robot is at (camX, camY) NOW, about camSigmaCm off. A fix farther than maxJumpCm from the
    // current position is thrown away (a wrong tag reading, or the HIVE tipped and the tags moved). Returns true if kept.
    // Since 2026-12-07k the fix is NOT used at once: it is SAVED and only applied with applySavedFix() when the next
    // automatic drive starts, so the robot never moves away from the spot it is shooting from right now.
    // That works because the fix is kept as a shift of the whole odometry (corrX / corrY): the shift that was right at
    // this moment is still right later (any new slipping since then is a separate, smaller error).
    public boolean saveCameraFix(double camX, double camY, double camSigmaCm, double maxJumpCm) {
        double dx = camX - x;
        double dy = camY - y;
        lastJumpCm = Math.hypot(dx, dy);
        if (lastJumpCm > maxJumpCm) {
            lastGain = 0;
            return false;
        }
        double camVariance = camSigmaCm * camSigmaCm;
        double gain = varianceCm2 / (varianceCm2 + camVariance);
        savedDx = gain * dx;
        savedDy = gain * dy;
        savedVarianceDrop = gain * varianceCm2;   // after the fix we are surer than before
        haveSaved = true;
        lastGain = gain;
        return true;
    }

    // Applies the saved camera fix (if there is one). Call when an automatic drive STARTS, never during one.
    // Returns true if a fix was applied.
    public boolean applySavedFix() {
        if (!haveSaved) {
            return false;
        }
        corrX += savedDx;
        corrY += savedDy;
        x += savedDx;
        y += savedDy;
        varianceCm2 = Math.max(0.25, varianceCm2 - savedVarianceDrop);
        haveSaved = false;
        fixCount++;
        return true;
    }

    // A saved fix waits for the next automatic drive.
    public boolean hasSavedFix() {
        return haveSaved;
    }

    // How far the saved fix will move the position, cm.
    public double savedFixCm() {
        return haveSaved ? Math.hypot(savedDx, savedDy) : 0;
    }

    private boolean haveSaved = false;
    private double savedDx, savedDy, savedVarianceDrop;
}
