package org.firstinspires.ftc.teamcode;

// WAY AROUND THE HIVE (2026-12-16). Since 2026-12-16 the shooting spots are in line with the HIVE's outer legs (X 119 cm
// on the red side), so a straight line to a spot could run into a leg: from beside the HIVE, or from one spot to the
// other. This gives the point to drive toward right now: first the free lane between the HIVE and our side wall, along
// it past the HIVE's end, then the spot itself. Ask it again in every loop (it only looks at where the robot is now).
// Used by Main TeleOp (RIGHT TRIGGER) and by both autos (drive to a shooting spot).
// It only knows the HIVE, NOT other robots, and only our own side: a robot under the HIVE or on the far side of it gets
// the straight line, like before. Don't press RIGHT TRIGGER there.
public class HiveRoute {

    // Measured on the official field picture (Panels, 2026-12-16), red side; blue = turned 180 deg.
    static final double LEG_X_CM = 119;        // outer face of the red-side legs
    static final double LEG_LOW_Y_CM = 131.7;  // the HIVE's audience end; the far end = FIELD - this
    static final double CLEAR_CM = 36;         // robot center to leg: half the diagonal of an 18 in robot (32.3) + a bit
    static final double LANE_X_CM = 72;        // drive along here beside the HIVE

    // Robot at (x, y) going to (targetX, targetY), field cm -> {x, y} to drive toward now.
    public static double[] next(boolean isRed, double x, double y, double targetX, double targetY) {
        double f = TagPositionFix.FIELD_CM;
        if (!isRed) {
            double[] p = next(true, f - x, f - y, f - targetX, f - targetY);
            return new double[]{f - p[0], f - p[1]};
        }
        double low = LEG_LOW_Y_CM - CLEAR_CM;   // below this / above high the robot is past the HIVE's end
        double high = f - low;
        boolean targetLow = targetY < f / 2;
        boolean past = targetLow ? y <= low : y >= high;
        boolean beside = y > low && y < high;
        if (past || targetX <= LEG_X_CM - CLEAR_CM || (beside && x > LEG_X_CM)) {
            return new double[]{targetX, targetY};
        }
        if (!beside && x > LEG_X_CM - CLEAR_CM) {
            return new double[]{LANE_X_CM, targetLow ? high : low};   // at the other end: first out to the lane
        }
        return new double[]{LANE_X_CM, targetY};                      // along the lane, until past the HIVE's end
    }
}
