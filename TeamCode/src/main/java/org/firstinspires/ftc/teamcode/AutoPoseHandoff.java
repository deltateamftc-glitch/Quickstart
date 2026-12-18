package org.firstinspires.ftc.teamcode;

// Hands the robot's field position from the AUTO to the TELEOP (2026-12-12).
//
// Why: in a match the teleop starts where the auto left the robot (at the shooting spot, in the loading zone...),
// NOT at the start position. Main TeleOp used to set its odometry to the chosen start position at INIT anyway, so
// after an auto it believed the robot faced the start direction: the field-centric driving was turned by the
// difference (e.g. 90 deg after a park facing 180) and the automatic shooting drove to the wrong place.
//
// The autos write their pose here every loop; Main TeleOp offers "continue from the auto" at INIT (and picks it by
// itself) if the pose is fresh. Static fields keep their value from one OpMode to the next while the robot app runs
// (a new deploy or an app restart clears them).
public final class AutoPoseHandoff {

    private AutoPoseHandoff() {
    }

    private static boolean saved = false;
    private static double xCm, yCm, headingDeg;
    private static double correctionXCm, correctionYCm;   // AprilTag correction included in xCm / yCm (2026-12-16)
    private static boolean isRed;
    private static boolean armDown;   // the ball arm was DOWN at the end (in the flower): Main keeps it DOWN (2026-12-12d)
    private static long savedNanos;

    // The auto: once per loop, with a good odometry pose (field cm / deg).
    public static void save(PedroOdometry odo, boolean red) {
        xCm = odo.xCm;
        yCm = odo.yCm;
        headingDeg = odo.headingDeg;
        correctionXCm = odo.correctionXCm;
        correctionYCm = odo.correctionYCm;
        isRed = red;
        savedNanos = System.nanoTime();
        saved = true;
    }

    // The auto: whenever it moves the ball arm (true = DOWN).
    public static void saveArm(boolean down) {
        armDown = down;
    }

    // Forget it (a new auto starts, or the teleop has used it).
    public static void clear() {
        saved = false;
        armDown = false;
    }

    // Is there a pose from an auto that ended at most maxAgeSeconds ago?
    public static boolean available(double maxAgeSeconds) {
        return saved && ageSeconds() <= maxAgeSeconds;
    }

    public static double ageSeconds() {
        return saved ? (System.nanoTime() - savedNanos) / 1e9 : Double.MAX_VALUE;
    }

    public static double xCm() {
        return xCm;
    }

    public static double yCm() {
        return yCm;
    }

    public static double headingDeg() {
        return headingDeg;
    }

    public static double correctionXCm() {
        return correctionXCm;
    }

    public static double correctionYCm() {
        return correctionYCm;
    }

    public static boolean isRed() {
        return isRed;
    }

    public static boolean armDown() {
        return armDown;
    }
}
