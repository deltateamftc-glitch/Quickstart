package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

// ODOMETRY CORRECTION FROM THE APRILTAGS (2026-12-16). The odometry slowly drifts during a match. So every time the robot
// arrives at a shooting spot, BEFORE it feeds the balls, it stands still for about half a second, looks at the tags of
// the cell it shoots into, works out from them where it really is, and moves the odometry's position there.
// Used by Main TeleOp (RIGHT TRIGGER) and by "Auto kamerával". (It replaces the old FieldLocalizer idea of 2026-12-07.)
//
// How: the camera says where the tag group is from the ROBOT (tagFromRobot), we know where that group is on the FIELD
// (tagFieldX / Y, measured once with the "Kamera kalibráció" OpMode), so we know where the robot is. The HEADING always
// comes from the Pinpoint's gyro, the camera never changes it.
//
// Safety: only with the cell's own tags in view (a cell that tipped away shows none = no correction), the middle (median)
// of several pictures, nothing if the pictures disagree, and never a jump bigger than MAX_JUMP_CM.
//
// Calibrated on 2026-12-16 (see below). RED_NEAR_TAG_X_CM = Double.NaN switches the correction off.
public class TagPositionFix {

    public static final boolean ENABLED = true;   // false = odometry only, like before 2026-12-16

    // ---------------------------------------------------------------- CALIBRATION: copy from "Kamera kalibráció"
    // Where the tag group of the red audience-side cell (C3, tags 34-37) is on the field while that cell is UP.
    // The other three groups are its mirror images (tagFieldX / Y), so red and blue can never differ.
    // All from the team's measurement of 2026-12-16 16:52 (CAMERA_UP 0.41). The old two-picture formula gave 139.6 / 110.9 /
    // 67.8 deg / 283 from it: so steep, 1 cm of error makes 10 deg. Worked out again with the HIVE's size (the cell can't be
    // at Y 111), everything fits within 1 cm.
    public static final double RED_NEAR_TAG_X_CM = 149.4;
    public static final double RED_NEAR_TAG_Y_CM = 136.4;
    // How far the camera looks up from level when it is UP (Main's CAMERA_UP). Changes whenever CAMERA_UP changes!
    public static final double CAMERA_PITCH_UP_DEG = 58.5;
    // The lens' focal length in pixels at 320x240 (BRIO 105; 290 was a guess for the old webcam). Only a new camera changes it.
    public static final double TAG_LENS_FX = 380;
    public static final double TAG_LENS_FY = TAG_LENS_FX;
    // Where the lens is from the robot's turning center (the same point C the odometry pods are measured from), from the
    // team's CAD (camera mount v21 = v22, given 2026-12-16): level, the lens is 23.37 cm toward the intake, 0.86 cm to the
    // RIGHT (it is not in the middle of the camera), 30.9 cm above the floor (the height isn't needed). The mount tilts
    // around an axis 3.0 cm behind the lens, so looking up moves the lens back a little: lensForwardCm().
    public static final double CAMERA_AXIS_FORWARD_CM = 20.37;   // the tilt axis: + = toward the intake
    public static final double LENS_FROM_AXIS_CM = 3.0;          // the lens in front of that axis
    public static final double CAMERA_LEFT_CM = -0.86;           // + = left, so minus = right
    // Only for the calibration (the camera's tilt is worked out from how high the tags are):
    public static final double LENS_HEIGHT_LEVEL_CM = 30.9;      // the lens above the floor when level (CAD)
    public static final double TAG_HEIGHT_CM = 134.6;            // the tag group's middle above the floor, cell UP

    // ---------------------------------------------------------------- how it corrects
    public static final double SETTLE_S = 0.25;        // standing still this long first (no blurry picture)
    public static final int WANTED_PICTURES = 6;       // enough: correct and go on
    public static final double NO_TAG_GIVE_UP_S = 0.7; // not one picture with the tags in this time: shoot without it
    public static final double MAX_LOOK_S = 1.2;       // never longer than this
    public static final int MIN_PICTURES = 3;
    public static final int MIN_PERCENT_OF_TAGS = 50;  // at least 2 of the group's 4 tags
    public static final double STILL_CM_PER_S = 3;
    public static final double STILL_DEG_PER_S = 3;
    public static final double CAMERA_WEIGHT = 0.7;    // 1 = believe the camera fully, 0 = ignore it
    public static final double IGNORE_BELOW_CM = 1.0;  // smaller than the camera's own noise: leave it
    public static final double MAX_JUMP_CM = 30;       // farther off than this = a wrong reading, thrown away
    public static final double MAX_SPREAD_CM = 4;      // the pictures disagree more than this = thrown away

    public static final double FIELD_CM = 365.76;
    // Tag group of each shooting spot, same order as Main's SPOT_*: red near, red far, blue audience, blue far.
    private static final String[] SPOT_TAG_GROUP = {"RED AUDIENCE", "RED SCORING", "BLUE AUDIENCE", "BLUE SCORING"};

    private final List<double[]> offsets = new ArrayList<>();   // {x, y}: camera position - odometry position, per picture
    public String note = isCalibrated() ? "no correction yet" : "OFF: not calibrated (run \"Kamera kalibráció\")";
    public int fixCount = 0;

    public static boolean isCalibrated() {
        return ENABLED && !Double.isNaN(RED_NEAR_TAG_X_CM) && !Double.isNaN(RED_NEAR_TAG_Y_CM);
    }

    public static String tagGroup(int spot) {
        return SPOT_TAG_GROUP[spot];
    }

    // Where a spot's tag group is on the field, from the one measured group: blue (spots 2, 3) is on the other side in X,
    // the far cells (spots 1, 3) on the other side in Y.
    public static double tagFieldX(int spot) {
        return spot < 2 ? RED_NEAR_TAG_X_CM : FIELD_CM - RED_NEAR_TAG_X_CM;
    }

    public static double tagFieldY(int spot) {
        return spot == 0 || spot == 2 ? RED_NEAR_TAG_Y_CM : FIELD_CM - RED_NEAR_TAG_Y_CM;
    }

    // The lens' distance in front of the turning center when the camera looks up by pitchDeg (level: 23.37, 40 deg: 22.67).
    public static double lensForwardCm(double pitchDeg) {
        return CAMERA_AXIS_FORWARD_CM + LENS_FROM_AXIS_CM * Math.cos(Math.toRadians(pitchDeg));
    }

    // The camera's tilt from ONE picture of the tags: we know how much higher than the lens they are. x / y / z = ftcPose.
    // 1 cm of error makes about 1 deg. NaN = impossible (the tags would be farther up than they are away).
    public static double pitchFromTagDeg(double y, double z) {
        double pitch = Math.toRadians(45);
        for (int i = 0; i < 10; i++) {   // looking up lifts the lens a little, so a few rounds
            double up = TAG_HEIGHT_CM - LENS_HEIGHT_LEVEL_CM - LENS_FROM_AXIS_CM * Math.sin(pitch);
            pitch = Math.asin(up / Math.hypot(y, z)) - Math.atan2(z, y);
        }
        return Math.toDegrees(pitch);
    }

    // Where the tag group is from the robot's turning center, along the floor, robot frame: {forward, left} in cm.
    // x / y / z = the SDK's ftcPose: right, ahead along the lens, up in the picture. The camera looks up by pitchDeg.
    public static double[] tagFromRobot(double x, double y, double z, double pitchDeg) {
        double pitch = Math.toRadians(pitchDeg);
        double ahead = y * Math.cos(pitch) - z * Math.sin(pitch);
        return new double[]{lensForwardCm(pitchDeg) + ahead, CAMERA_LEFT_CM - x};
    }

    // Robot frame {forward, left} -> field {x, y} for a robot that faces headingDeg.
    public static double[] toField(double[] forwardLeft, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        return new double[]{forwardLeft[0] * Math.cos(h) - forwardLeft[1] * Math.sin(h),
                forwardLeft[0] * Math.sin(h) + forwardLeft[1] * Math.cos(h)};
    }

    // This group in these detections with enough of its tags, or null.
    public static AprilTagClusterDetection find(List<AprilTagDetection> detections, String group) {
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagClusterDetection && d.ftcPose != null && d.ftcPose.y > 0) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                if (group.equals(c.metadata.name) && c.percentClusterFound >= MIN_PERCENT_OF_TAGS) {
                    return c;
                }
            }
        }
        return null;
    }

    // Start looking (the robot has just arrived).
    public void start() {
        offsets.clear();
    }

    // One NEW picture (getFreshDetections), taken while the robot stands still at this spot.
    public void addPicture(List<AprilTagDetection> fresh, int spot, PedroOdometry odo) {
        AprilTagClusterDetection d = find(fresh, tagGroup(spot));
        if (d == null) {
            return;
        }
        double[] tag = toField(tagFromRobot(d.ftcPose.x, d.ftcPose.y, d.ftcPose.z, CAMERA_PITCH_UP_DEG), odo.headingDeg);
        offsets.add(new double[]{tagFieldX(spot) - tag[0] - odo.xCm, tagFieldY(spot) - tag[1] - odo.yCm});
    }

    public int pictures() {
        return offsets.size();
    }

    public boolean enough() {
        return offsets.size() >= WANTED_PICTURES;
    }

    // Done looking: corrects the odometry if the pictures are good. Returns true if the position was moved (then reset()
    // the GoToPose controller, or it takes the jump for a very high speed). note says what happened.
    public boolean finish(PedroOdometry odo) {
        int n = offsets.size();
        if (n < MIN_PICTURES) {
            note = "no correction: tags seen in only " + n + " pictures";
            return false;
        }
        double dx = median(offsets, 0);
        double dy = median(offsets, 1);
        List<double[]> away = new ArrayList<>();
        for (double[] o : offsets) {
            away.add(new double[]{Math.hypot(o[0] - dx, o[1] - dy)});
        }
        double off = Math.hypot(dx, dy);
        double spread = median(away, 0);
        if (spread > MAX_SPREAD_CM) {
            note = String.format("no correction: the pictures disagree (+-%.1f cm)", spread);
            return false;
        }
        if (off > MAX_JUMP_CM) {
            note = String.format("no correction: %.0f cm off is too much, wrong reading?", off);
            return false;
        }
        if (off < IGNORE_BELOW_CM) {
            note = String.format("odometry is right (%.1f cm off), total correction X %+.1f Y %+.1f cm", off,
                    odo.correctionXCm, odo.correctionYCm);
            return false;
        }
        odo.correct(CAMERA_WEIGHT * dx, CAMERA_WEIGHT * dy);
        fixCount++;
        // The total should stay about the same during a match. If it jumps around, the calibration or a reading is wrong.
        note = String.format("#%d: was %.1f cm off, total correction X %+.1f Y %+.1f cm (%d pictures)", fixCount, off,
                odo.correctionXCm, odo.correctionYCm, n);
        return true;
    }

    public static double median(List<double[]> rows, int column) {
        double[] v = new double[rows.size()];
        for (int i = 0; i < v.length; i++) {
            v[i] = rows.get(i)[column];
        }
        Arrays.sort(v);
        int mid = v.length / 2;
        return v.length % 2 == 1 ? v[mid] : (v[mid - 1] + v[mid]) / 2;
    }
}
