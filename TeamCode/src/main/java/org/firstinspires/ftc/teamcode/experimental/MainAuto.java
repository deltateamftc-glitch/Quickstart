package org.firstinspires.ftc.teamcode.experimental;

import android.util.Size;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Final.MainTeleOp;
import org.firstinspires.ftc.teamcode.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.WheelHold;
import org.firstinspires.ftc.teamcode.CameraAutoExposure;
import org.firstinspires.ftc.teamcode.GoToPose;
import org.firstinspires.ftc.teamcode.PedroOdometry;
import org.firstinspires.ftc.teamcode.HiveRoute;
import org.firstinspires.ftc.teamcode.PinpointReset;
import org.firstinspires.ftc.teamcode.TagPositionFix;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

// MAIN AUTO (2026-12-10): our first autonomous (30 s). In experimental/ while we build and test it; once it works on
// the robot it moves to Final/.
//
// TWO VERSIONS (2026-12-10h, the camera is not reliable):
//   "Auto kamerával"     = this class (MainAuto), uses the camera for the tip check.
//   "Auto kamera nélkül" = MainAutoNoCamera (the same code with useCamera() = false): the camera is not opened at all,
//                          only the odometry is used.
//
// WHAT "Auto kamerával" DOES (the team's drawing of 2026-12-10, red side, start PIROS POZ 1 = B1):
//   1) Drives to the first shooting spot (Main's SPOT_*; red: (102, 74), since 2026-12-16) and shoots into the
//      HIVE cell that starts tipped UP (FIRST_CELL: red C3, blue D4).
//      Before feeding it LOOKS at that cell for up to BASELINE_LOOK_S with the intake (m0) stopped: the cell is
//      surely UP now, so this proves the camera can see its tags from here ("baseline"). It mostly overlaps the
//      shooter's spin-up wait, so it costs almost no time.
//   2) Picks up the 4 pollen of our GARDEN. Game manual 10.3.1: they stand in a LINE along the audience wall, starting
//      in the A1 corner (the red GARDEN tape, 58 cm long). So the robot does NOT go into the corner at 45 deg any more:
//      it lines up with the row (intake toward the red wall, its side along the audience wall), drives slowly along
//      the row into the corner, waits, and backs out the same way. Only m0 (the front intake stage) spins; arm UP.
//   3) TIP CHECK (2026-12-11b, the team's new plan): NOT right after the shot any more (the HIVE needs ~3 s to tip and
//      we can't stand there; also the later we look, the more likely an alliance partner has tipped it too). After the
//      pickup it drives to the check spot (TIP_CHECK_*, = the near shooting spot, on the way to both spots), stands
//      still, STOPS THE INTAKE (m0 shakes the camera), waits TIP_SETTLE_S, then looks for TIP_LOOK_S:
//        tags of the near cell seen (TIP_SEEN_FRAMES pictures) = the near cell is still UP = shoots right here;
//        not seen (and the camera worked + saw them at the baseline) = TIPPED = goes to the far spot;
//        camera not working / never saw the tags at the baseline = CAN'T TELL = TIP_CANT_TELL_SHOOTS_NEAR.
//   4) Shoots again: TIPPED = drives up along the red wall (the drawn line) to the far shooting spot and shoots into the
//      far cell (C4), which is up now. NOT tipped = it is already at the near spot: shoots into the same cell again.
//
// WHAT "Auto kamera nélkül" DOES: 1) shoot, 3) garden pollen, then PARK: drives into our LOADING ZONE (game manual
// 10.5.4: at least partly in it at the end of AUTO = 5 points, and LEAVE + PARK points count toward the SWARM ranking
// point). Not touching the wall, so LEAVE (3 points) still counts. No second shot: without the camera we can't know
// whether the HIVE has tipped. If time runs short (PARK_LATEST_START_S), it skips the rest and goes to park.
//
// BLUE: the field is POINT-symmetric (turned 180 deg around the middle, game manual Figure 10-2 / the Panels field):
// the blue GARDEN is in the F6 corner along the rear wall, the blue LOADING ZONE on the blue wall near the audience,
// and the blue cell that starts UP is D4 (far). So for a blue start everything is turned 180 deg (reflectForBlue),
// not just mirrored left <-> right.
//
// It uses the same pieces as Main TeleOp:
//   - INIT: the Pinpoint is reset + the gyro calibrated (ROBOT STILL!), LEFT / RIGHT BUMPER choose the start position
//     (Main's list: KÉK POZ 1, KÉK POZ 2, PIROS POZ 1, PIROS POZ 2), TRIANGLE = recalibrate. Nothing moves during INIT.
//   - START: shooter spins up (same soft start + speed controller as Main), ball arm UP, camera UP, intake (m0) on.
//   - Driving: the shared GoToPose controller with Main's tuned HOME_* gains, on Pedro's field position (cm, deg).
//     (Pedro's own path follower is not tuned yet, so we don't use it.)
//   - Shooting: all three intake stages feed the balls to the shooter (Main's powers), while the robot holds its spot.
//
// Safety (same idea as Main): a drive step that can't reach its target in time, a "RUNAWAY" (getting 30 cm farther from
// the target than it has been) or lost odometry stops the whole auto, and the robot stands still.
@Autonomous(name = "Auto kamerával", group = "Auto", preselectTeleOp = "Main TeleOp")
public class MainAuto extends LinearOpMode {

    static final String CODE_VERSION = "MAIN AUTO 2026-12-18g: m1 (3rd intake stage) holds its place with its encoder when not shooting (no more turning backwards)";

    // true = "Auto kamerával" (tip check with the camera, second shot); MainAutoNoCamera returns false.
    protected boolean useCamera() {
        return true;
    }

    // ---------------------------------------------------------------- the auto's own numbers (tune these)
    // Cells are counted in the RED view: 0 = the cell on our GARDEN's side (red C3 audience / blue D4 far), 1 = the
    // other one (red C4 / blue D3). Cell 0 starts tipped UP for both alliances (point-symmetric field).
    static final int FIRST_CELL = 0;
    static final double SHOOT_SECONDS = 2.0;        // feeding time per shot (4 s until 2026-12-11; Main: 2 s too)
    static final double SHOOTER_SPEED_WAIT_S = 3.0; // a shot waits at most this long for "AT SPEED" (the soft start
                                                    // takes 1.75 s since 2026-12-12, the first shot comes ~2 s after START)
    static final double PICKUP_WAIT_S = 1.0;        // stand in the corner this long (intake running)

    // GARDEN pickup (red, written for the A1 corner), cm / deg (2026-12-10h). The 4 pollen (7.1 cm balls) stand in a
    // row touching the audience wall (Y = 0), from the A1 corner to ~X 58 cm (the GARDEN tape). The robot faces 180 deg
    // (intake toward the red wall), its right side along the audience wall, and drives along the row into the corner.
    // An 18 in (45.7 cm) robot: half = 22.9 cm, so GARDEN_ROW_Y 24 = its side ~1 cm from the audience wall.
    // If the intake does not reach the balls next to the wall, lower GARDEN_ROW_Y a little (it may slide on the wall).
    static final double GARDEN_HEADING = 180;
    static final double GARDEN_APPROACH_X = 100, GARDEN_APPROACH_Y = 50;  // 1) turn here, above / past the row
    static final double GARDEN_ROW_Y = 24;                                  // 2) down next to the wall, still past the row
    static final double GARDEN_END_X = 20;           // 3) along the row: front at the red wall when X = 22.9 (pushes gently)
    static final double GARDEN_SWEEP_POWER = 0.3;    // slow along the row, so m0 can pull each ball in
    static final double GARDEN_SWEEP_S = 3.5;        // at most this long along the row (then go on, no error)
    static final double GARDEN_BACK_X = 80, GARDEN_BACK_Y = 30;           // 4) back out the same way (pass-through)
    // On the way to park (to the FAR spot: HiveRoute since 2026-12-16): pass through this point (the drawn line along the red wall, away from the
    // flower at the wall at ~Y 121 cm and the loading zone at the wall at ~Y 243-302 cm).
    static final double WALL_VIA_X = 52, WALL_VIA_Y = 166;
    // PARK (no-camera version, 2026-12-10h): the red LOADING ZONE = 58.4 x 28 cm on the red wall, Y ~243-302 cm
    // (game manual 9.3). At least partly inside at the end of AUTO = 5 points. Robot center 35 cm from the wall =
    // 16 cm of the robot inside the zone, but its side 12 cm from the wall (touching the wall would lose LEAVE).
    static final double PARK_X = 35, PARK_Y = 273, PARK_HEADING = 180;
    static final double PARK_LATEST_START_S = 22.0;  // auto time: if still busy by then, skip the rest and go park

    // ---------------------------------------------------------------- copies of Main TeleOp's numbers
    // (Main's constants are not public, so they are copied here. If you change one in Main, change it here too.)
    static final double ARM_SL_OFFSET = 0.14;
    static final double ARM_UP = 0.59;
    static final double ARM_DOWN = 0.13;   // Main: 0.14 until 2026-12-12d (1-2 deg lower for the flower)
    static final double CAMERA_S2L_OFFSET = 0.03;
    static final double CAMERA_UP = MainTeleOp.CAMERA_UP;   // Main's (new camera mount 2026-12-16)

    static final double INTAKE_POWER = 0.7;     // m0 while collecting
    // BALL COUNTER (teamcode/BallCounter, new method 2026-12-18, the same as Main's): the auto starts ASSUMING the 4
    // preloaded balls (they sit deep in the robot, the current can't see them, so no check), every shot = 0 balls.
    // While m0 picks up after a shot it counts the balls from how much m0's current rises, m3 pulls in the first two; at 4
    // m0 stops (FULL), and the pickup steps that are left (Step.pickup) are skipped: on to the next part.
    static final boolean BALL_COUNT_ON = true;
    static final double INTAKE_CURRENT_READ_S = 0.1;   // same as Main: m0's current is read 10x a second
    static final double M0_SHOOT_POWER = 0.7;   // feeding the shooter: all three stages
    // m3: Main's m3FeedPower (pulses). m1: M1_SHOOT_POWER while feeding, else it holds its place (WheelHold, 2026-12-18g).
    static final DcMotorSimple.Direction M0_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M3_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M1_DIRECTION = DcMotorSimple.Direction.REVERSE;

    static final double SHOOTER_RPM = MainTeleOp.SHOOTER_RPM;
    static final double SHOOTER_GEAR_RATIO = 1.0;
    static final double MOTOR_ENCODER_TICKS_PER_REV = 28;
    static final double MOTOR_MAX_RPM = 6000;
    // Faster spin-up (2026-12-12): taken straight from Main (ramp 1.75 s, was 3.5 s; soft P 0.0015, was 0.0005), so
    // the wheel is at speed about when the robot reaches the first spot. See Main's SHOOTER_SPINUP_S.
    static final double SHOOTER_SPINUP_S = MainTeleOp.SHOOTER_SPINUP_S;
    static final double SHOOTER_KF = 1.0 / MOTOR_MAX_RPM;
    static final double SHOOTER_SOFT_KP = MainTeleOp.SHOOTER_SOFT_KP;
    static final double SHOOTER_SOFT_KI = MainTeleOp.SHOOTER_SOFT_KI;
    static final double SHOOTER_HOLD_KP = 0.0015;   // between shots (2026-12-11); aggressive only while feeding
    static final double SHOOTER_HOLD_KI = 0.001;
    static final double SHOOTER_HARD_KP = 0.003;
    static final double SHOOTER_HARD_KI = 0.002;
    static final double SHOOTER_FULL_POWER_BELOW_RPM = 100;
    static final double SHOOTER_I_LIMIT = 0.3;
    static final double SHOOTER_VOLTAGE_READ_S = 0.5;
    static final DcMotorSimple.Direction M2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final String SHOOTER_ENCODER_MOTOR = "mec0";   // the shooter's encoder is in mec0's port (see Main)
    // Encoder check: Main's FIXED one (2026-12-12; Main has it since 2026-12-11). Plain power only after the speed reads
    // under 10 % of the goal for SHOOTER_NO_SPEED_SECONDS IN A ROW, and back to speed control as soon as it reads
    // SHOOTER_ENCODER_BACK_SHARE of the goal again. (Before: ONE low reading after 1.5 s, e.g. one failed hub read or a
    // ball jammed for a moment, switched the rest of the auto to plain power = short shots.)
    static final double SHOOTER_ENCODER_CHECK_SECONDS = MainTeleOp.SHOOTER_ENCODER_CHECK_SECONDS;
    static final double SHOOTER_NO_SPEED_SECONDS = MainTeleOp.SHOOTER_NO_SPEED_SECONDS;
    static final double SHOOTER_ENCODER_BACK_SHARE = MainTeleOp.SHOOTER_ENCODER_BACK_SHARE;
    static final double SHOOTER_READY_TOLERANCE = 0.03;

    // Start positions: they ARE Main's since 2026-12-16 (change them only there).
    static final String[] START_NAMES = MainTeleOp.START_NAMES;
    static final boolean[] START_IS_RED = MainTeleOp.START_IS_RED;
    static final double[] START_X_CM = MainTeleOp.START_X_CM;
    static final double[] START_Y_CM = MainTeleOp.START_Y_CM;
    static final double[] START_HEADING_DEG = MainTeleOp.START_HEADING_DEG;
    static final int START_DEFAULT_INDEX = MainTeleOp.START_DEFAULT_INDEX;

    // Shooting spots: the SAME as Main's SPOT_* (index = alliance * 2 + cell: 0 red audience, 1 red far, 2 blue
    // audience, 3 blue far). aim = the direction the balls must fly (field heading, deg).
    static final String[] SPOT_NAMES = {"red, audience cell (C3)", "red, far cell (C4)",
            "blue, audience cell (D3)", "blue, far cell (D4)"};
    // Since 2026-12-16 they ARE Main's (change them only there).
    static final double[] SPOT_X_CM = MainTeleOp.SPOT_X_CM;
    static final double[] SPOT_Y_CM = MainTeleOp.SPOT_Y_CM;
    static final double[] SPOT_AIM_DEG = MainTeleOp.SPOT_AIM_DEG;
    // The AprilTag group under each cell (same index): the tip check watches these.
    static final String[] SPOT_TAG_GROUP = {"RED AUDIENCE", "RED SCORING", "BLUE AUDIENCE", "BLUE SCORING"};
    // Which way the balls leave the robot, from its FRONT (0 = over the front, 180 = over the back).
    // Same as Main's SHOOTER_DIRECTION_DEG (still unchecked there).
    static final double SHOOTER_DIRECTION_DEG = 0;
    // AIM TRIM: Main's aimTrimDeg(spot) since 2026-12-12d (the far spot has its own, mirrored-side trim; see Main).

    // ---------------------------------------------------------------- tip check (camera version, 2026-12-11b)
    // UNCALIBRATED first guesses: measure them with "Billenés kamera teszt" (experimental/TipCheckTest).
    // Where the robot stands while it looks (red; blue is turned 180 deg). = the near shooting spot (C3), facing the
    // shooting direction. If the camera can't see the C3 tags from there, change these (e.g. the heading).
    static final double TIP_CHECK_X = SPOT_X_CM[0];
    static final double TIP_CHECK_Y = SPOT_Y_CM[0];
    static final double TIP_CHECK_HEADING = SPOT_AIM_DEG[0] - SHOOTER_DIRECTION_DEG + MainTeleOp.aimTrimDeg(0);
    static final double TIP_SETTLE_S = 0.3;      // intake stopped + standing: wait this long for the shaking to stop
    static final double TIP_LOOK_S = 1.0;        // then look this long (it stops early as soon as the tags are seen)
    static final int TIP_SEEN_FRAMES = 2;        // "seen" = the tags were found in at least this many pictures
    static final int TIP_MIN_FRAMES = 5;         // fewer new pictures than this while looking = camera stuck = CAN'T TELL
    // false = only the near cell's own tag group counts (RED AUDIENCE for red, BLUE SCORING for blue).
    // true  = ANY AprilTag group counts. Risky: from the near spot the camera may also see the far cell (C4, up after
    //         the tip) or a blue cell, and then it would say "not tipped" although it is. Check with the test OpMode.
    static final boolean TIP_ANY_GROUP_COUNTS = false;
    // true = "not seen" only means TIPPED if the camera saw the tags at the first shot (proves it CAN see them from
    // there). false = trust "not seen" anyway.
    static final boolean TIP_NEED_BASELINE = true;
    // CAN'T TELL (camera not working / never saw the tags): true = shoot at the near spot, false = go to the far spot.
    static final boolean TIP_CANT_TELL_SHOOTS_NEAR = true;
    static final double BASELINE_LOOK_S = 1.0;   // at the first shot: look at most this long (intake stopped)

    // Camera / AprilTags (copies of Main's).
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_WIDTH = 320;
    static final int CAMERA_HEIGHT = 240;
    static final double TAG_LENS_FX = TagPositionFix.TAG_LENS_FX;
    static final double TAG_LENS_FY = TagPositionFix.TAG_LENS_FY;
    static final float TAG_DECIMATION = 1;

    // ---------------------------------------------------------------- driving
    static final double FIELD_CM = 365.76;            // the field is 12 ft = 365.76 cm wide
    static final double ARRIVE_CM = 2.0;              // a STOP point: arrived when closer than this...
    static final double ARRIVE_DEG = 1.5;             // ...within this angle, and standing still
    static final double PASS_CM = 10.0;               // a PASS-THROUGH point: closer than this = go on to the next step
    static final double RUNAWAY_CM = 30;              // see Main's RUNAWAY_CM

    // ---------------------------------------------------------------- FLOWER (camera version, 2026-12-12)
    // After the SECOND shot (order since 2026-12-12c, team): (1) the arm goes DOWN at once and the intake runs,
    // (2) the robot drives to the LINE-UP point straight in front of the FLOWER nearest to it (only our alliance's two),
    // FLOWER_LINEUP_EXTRA_CM farther out than the final point, FACING it (front = intake + arm toward the flower's wall),
    // (3) then it moves in SLOWLY (FLOWER_APPROACH_POWER), straight toward the flower, and stops FLOWER_GAP_CM short.
    // (Before 12-12c it drove straight to the final point and only then lowered the arm.)
    // The arm sticks out ARM_REACH_CM ahead of the robot and pushes into the flower's bottom opening, so the pollen rolls
    // into the robot. TOO HARD A PUSH CAN BREAK IT: FLOWER_GAP_CM started at 30 cm, the team lowers it step by step
    // (5 cm on 2026-12-12, still too far: ARM_REACH_CM was 20, the team thinks it is ~10 cm, so 10 since 12-12c).
    // The 4 flowers are fixed to the field wall at tile seams (game manual 9.7, the team's field picture): red wall A2/A3,
    // rear wall B6/C6 (red side), audience wall D1/E1 and blue wall F4/F5 (blue side) = point-symmetric.
    static final String[] FLOWER_NAMES = {"red wall A2/A3", "rear wall B6/C6", "audience wall D1/E1", "blue wall F4/F5"};
    static final boolean[] FLOWER_IS_RED = {true, true, false, false};
    static final double[] FLOWER_X_CM = {0, 121.92, 243.84, FIELD_CM};   // where the flower touches the wall
    static final double[] FLOWER_Y_CM = {121.92, FIELD_CM, 0, 243.84};
    static final double[] FLOWER_FACE_DEG = {180, 90, -90, 0};          // robot heading that faces that wall / flower
    static final double FLOWER_FRONT_FROM_WALL_CM = 15;  // GUESS: how far the flower's front sticks out from the wall. MEASURE
    static final double ROBOT_FRONT_CM = 22.9;           // robot turning center -> its front edge (18 in robot). MEASURE
    static final double ARM_REACH_CM = 10;               // the arm reaches this far ahead of the robot's front (team: ~10; was 20)
    // Gap between the arm's tip and the flower. MINUS = the target is INSIDE the flower: the robot can't get there, it
    // presses against the flower at FLOWER_APPROACH_POWER (the wheels may slip a little, the team's wish) until
    // FLOWER_APPROACH_TIMEOUT_S, then goes on. Team: 30 -> 5 -> 0 cm, 2026-12-12d: 10 cm more = -10.
    static final double FLOWER_GAP_CM = -10;
    static final double FLOWER_TIMEOUT_S = 5.0;          // drive to the line-up point: give up after this long
    static final double FLOWER_LINEUP_EXTRA_CM = 25;     // line-up point: this much farther out than the final point
    static final double FLOWER_APPROACH_POWER = 0.25;    // the last bit toward the flower: slow (drive power, max 1)
    static final double FLOWER_APPROACH_TIMEOUT_S = 3.0; // the slow approach + pressing (pollen rolls in): this long
    // PARK after the flower (2026-12-12d, team): back straight out to the line-up point (arm still DOWN, slowly, so it
    // doesn't pull the flower), arm UP, then into our LOADING ZONE like the no-camera auto (PARK_*). If the auto time
    // passes PARK_LATEST_START_CAMERA_S first, it skips what is left (also the flower) and goes to park.
    static final double FLOWER_BACK_OUT_POWER = 0.4;
    static final double PARK_LATEST_START_CAMERA_S = 25.0;

    // ---------------------------------------------------------------- the steps of the path
    // LOOK = the baseline look at the first shot; TIP_CHECK = the real decision after the pickup.
    enum Kind { DRIVE, DRIVE_TO_SHOT, DRIVE_TO_FLOWER, SHOOT, LOOK, TIP_CHECK, WAIT, ARM, INTAKE }

    static class Step {
        Kind kind;
        String name;
        double x, y, heading;   // DRIVE: target in field cm / deg (written for RED, mirrored for blue)
        boolean pass;           // DRIVE: true = pass through (don't stop there)
        boolean push;           // DRIVE: true = it may not get there (pushing into a wall): time up = just go on
        double maxPower;        // DRIVE: top drive power (0 = Main's HOME_DRIVE_MAX)
        double seconds;         // DRIVE: time limit; SHOOT: feeding time; WAIT: time
        boolean on;             // ARM: true = DOWN; INTAKE: true = on; DRIVE_TO_SHOT: true = the NEXT shot (after the tip check)
        boolean backOut;        // DRIVE_TO_FLOWER: back out to the line-up point (skipped if no flower was picked)
        boolean onlyFromBelow;  // DRIVE: skipped if the robot is already past it (red-view Y >= the step's red-view Y)
        boolean pickup;         // part of a pickup: skipped once the ball counter says FULL (2026-12-15g)
    }

    private final List<Step> path = new ArrayList<>();
    private int parkStepIndex = -1;   // the first PARK step (no-camera version), -1 = none

    private Step add(Kind kind, String name) {
        Step s = new Step();
        s.kind = kind;
        s.name = name;
        path.add(s);
        return s;
    }

    // A stop point: drive there, turn to heading, stop. timeoutS = give up after this long (stops the auto).
    Step driveTo(String name, double x, double y, double heading, double timeoutS) {
        Step s = add(Kind.DRIVE, name);
        s.x = x; s.y = y; s.heading = heading; s.seconds = timeoutS;
        return s;
    }

    // The FIRST shot's spot (FIRST_CELL), or the NEXT shot's spot: the other cell if the tip check saw the HIVE tip,
    // else the same cell again. It goes around the HIVE's legs along our side wall (teamcode/HiveRoute).
    Step driveToShot(boolean next, double timeoutS) {
        Step s = add(Kind.DRIVE_TO_SHOT, next ? "to the next shooting spot" : "to the first shooting spot");
        s.on = next;
        s.seconds = timeoutS;
        return s;
    }

    void shoot(double seconds) {
        add(Kind.SHOOT, "shoot").seconds = seconds;
    }

    // The flower of our alliance nearest to the robot (see FLOWER_*).
    // approach false = LINE-UP: picks the flower, drives to FLOWER_LINEUP_EXTRA_CM in front of the final point, facing it.
    // approach true  = the slow last bit (FLOWER_APPROACH_POWER) straight in to the final point, same flower.
    void driveToFlower(boolean approach, double timeoutS) {
        Step s = add(Kind.DRIVE_TO_FLOWER, approach ? "flower: slowly in" : "flower: line up in front of it");
        s.on = approach;
        s.seconds = timeoutS;
        if (approach) {
            s.maxPower = FLOWER_APPROACH_POWER;
            s.push = true;   // time up (e.g. the arm already touches): just stop there, never keep pushing (no error)
        }
    }

    // Back straight out from the flower to its line-up point (same flower, still facing it), slowly. Does nothing if
    // the robot never picked a flower (the park time guard jumped here before the flower).
    void backOutOfFlower(double timeoutS) {
        Step s = add(Kind.DRIVE_TO_FLOWER, "flower: back out");
        s.backOut = true;
        s.seconds = timeoutS;
        s.maxPower = FLOWER_BACK_OUT_POWER;
        s.push = true;       // time up: go on anyway (it is only a few cm), no error
    }

    // The PARK steps (both autos): via the red wall only when coming from below it, then into the loading zone.
    void park() {
        Step via = driveTo("park: along the red wall", WALL_VIA_X, WALL_VIA_Y, PARK_HEADING, 4.0);
        via.pass = true;
        via.onlyFromBelow = true;   // from the far flower (above it) it goes straight to the zone
        driveTo("park: in the loading zone", PARK_X, PARK_Y, PARK_HEADING, 4.0);
    }

    // FLOWER_* index of our alliance's flower nearest to (x, y).
    static int nearestFlower(boolean isRed, double x, double y) {
        int best = -1;
        double bestCm = Double.MAX_VALUE;
        for (int f = 0; f < FLOWER_NAMES.length; f++) {
            double d = Math.hypot(FLOWER_X_CM[f] - x, FLOWER_Y_CM[f] - y);
            if (FLOWER_IS_RED[f] == isRed && d < bestCm) {
                bestCm = d;
                best = f;
            }
        }
        return best;
    }

    // Robot center distance from the flower's wall when it stops in front of the flower.
    static double flowerStandoffCm() {
        return FLOWER_FRONT_FROM_WALL_CM + FLOWER_GAP_CM + ARM_REACH_CM + ROBOT_FRONT_CM;
    }

    void tipCheck() {
        add(Kind.TIP_CHECK, "tip check (camera, intake paused)");
    }

    void baselineLook() {
        add(Kind.LOOK, "look at the cell (camera baseline, intake paused)").seconds = BASELINE_LOOK_S;
    }

    Step waitFor(double seconds) {
        Step s = add(Kind.WAIT, "wait");
        s.seconds = seconds;
        return s;
    }

    // Arm DOWN / UP. Only needed for pollen from the FLOWER (from the floor the intake alone picks it up).
    void arm(boolean down) {
        add(Kind.ARM, down ? "arm DOWN" : "arm UP").on = down;
    }

    void intake(boolean on) {
        add(Kind.INTAKE, on ? "intake ON" : "intake OFF").on = on;
    }

    // ================================================================ THE PATH (the team's drawing, 2026-12-10)
    // Field coordinates like Main's (cm, seen from the AUDIENCE): (0, 0) = corner of A1, X -> column F, Y -> row 6,
    // heading 0 = facing +X (toward the blue wall), 90 = away from the audience, + = counterclockwise. One tile = 60.96 cm.
    // Written for RED; blue start positions get it turned 180 deg around the field's middle (reflectForBlue).
    // The shooting spots / cells are worked out while it runs (DRIVE_TO_SHOT), from SPOT_* and the tip check.
    void buildPath(boolean camera) {
        path.clear();
        parkStepIndex = -1;
        // 1) first shooting spot, (camera) look at the cell once (baseline), shoot into the cell that starts UP.
        //    No tip check here any more: the HIVE needs ~3 s to tip, we check after the pickup instead.
        driveToShot(false, 7.0);   // 7 s: plenty (KÉK 1 = PIROS 1 turned, the same short way since 2026-12-12d)
        if (camera) {
            baselineLook();
            // The look also corrected the odometry from the AprilTags (2026-12-16, TagPositionFix): drive the last few cm.
            // Done at once if nothing was corrected; not there in 1.5 s = shoot anyway.
            driveToShot(false, 1.5).push = true;
        }
        shoot(SHOOT_SECONDS);
        // 2) the 4 pollen of our GARDEN, in a row along the audience wall from the A1 corner. Line up with the row
        //    (intake toward the red wall), drive slowly along it into the corner, wait, back out the same way.
        //    Only m0 (the front, outermost intake stage) spins inward; the arm stays UP (only needed at the flower).
        //    PICKUP steps (2026-12-15g): once the ball counter says 4 balls (FULL), the rest of them is skipped and the
        //    auto goes on with "back out" (a ball rolling in after the 4th could make it 5).
        intake(true);
        driveTo("garden: line up with the row", GARDEN_APPROACH_X, GARDEN_APPROACH_Y, GARDEN_HEADING, 3.0).pickup = true;
        driveTo("garden: down next to the wall", GARDEN_APPROACH_X, GARDEN_ROW_Y, GARDEN_HEADING, 2.0).pickup = true;
        Step sweep = driveTo("garden: along the row (pickup)", GARDEN_END_X, GARDEN_ROW_Y, GARDEN_HEADING, GARDEN_SWEEP_S);
        sweep.push = true;
        sweep.maxPower = GARDEN_SWEEP_POWER;
        sweep.pickup = true;
        waitFor(PICKUP_WAIT_S).pickup = true;
        Step back = driveTo("garden: back out", GARDEN_BACK_X, GARDEN_BACK_Y, GARDEN_HEADING, 3.0);
        back.pass = true;
        if (camera) {
            // 3) tip check at the near spot (on the way to both spots), standing still, intake paused
            driveTo("to the tip check spot", TIP_CHECK_X, TIP_CHECK_Y, TIP_CHECK_HEADING, 5.0);
            tipCheck();
            // 4) the next shot: the far spot (up along the red wall) if the HIVE tipped, else the near spot (already
            //    there if TIP_CHECK_* = the near spot, so it shoots at once)
            driveToShot(true, 7.0);
            shoot(SHOOT_SECONDS);
            // 5) (2026-12-12, order changed 12-12c) the flower: arm DOWN + intake on right after the shot, line up in
            //    front of our nearest flower facing it, then slowly in and press (FLOWER_GAP_CM is minus) for
            //    FLOWER_APPROACH_TIMEOUT_S while the pollen rolls in.
            arm(true);
            intake(true);
            driveToFlower(false, FLOWER_TIMEOUT_S);
            driveToFlower(true, FLOWER_APPROACH_TIMEOUT_S);
            // 6) (2026-12-12d) PARK: back straight out (arm still DOWN), arm UP, into our loading zone. The time guard
            //    (PARK_LATEST_START_CAMERA_S) jumps here, so the back-out comes first even then.
            parkStepIndex = path.size();
            backOutOfFlower(2.0);
            arm(false);
            park();
        } else {
            // 3) no camera = we can't know whether the HIVE tipped: PARK in our loading zone instead (5 points)
            parkStepIndex = path.size();
            park();
        }
    }

    // Blue = the red path turned 180 deg around the field's middle (X -> FIELD_CM - X, Y -> FIELD_CM - Y,
    // heading + 180): the field is point-symmetric (GARDEN, LOADING ZONE, the cell that starts UP).
    // (DRIVE_TO_SHOT does the same while it runs: it picks the blue spots, see spotIndex.)
    void reflectForBlue() {
        for (Step s : path) {
            if (s.kind == Kind.DRIVE) {
                s.x = FIELD_CM - s.x;
                s.y = FIELD_CM - s.y;
                s.heading = AngleUnit.normalizeDegrees(s.heading + 180);
            }
        }
    }

    // SPOT_* index of a cell (counted in the red view, see FIRST_CELL): red 0 = C3 (index 0), red 1 = C4 (1);
    // blue 0 = D4 (index 3), blue 1 = D3 (index 2).
    static int spotIndex(boolean isRed, int cell) {
        return isRed ? cell : 2 + (1 - cell);
    }

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // ---- drive motors (same as Main)
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft   = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight  = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // mec0's encoder port = the shooter's encoder

        // ---- intake motors
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "m0");   // "Ex" = can read its current (ball counter)
        DcMotor intake2 = hardwareMap.get(DcMotor.class, "m3");
        DcMotor intake3 = hardwareMap.get(DcMotor.class, "m1");
        intake.setDirection(M0_DIRECTION);
        intake2.setDirection(M3_DIRECTION);
        intake3.setDirection(M1_DIRECTION);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stops at once between its pushes (same as Main)
        intake3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // a ball pushing on it must not turn it (same as Main)

        // ---- shooter (m2), speed read on mec0's encoder port
        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "m2");
        DcMotorEx shooterEncoder = hardwareMap.get(DcMotorEx.class, SHOOTER_ENCODER_MOTOR);
        shooter.setDirection(M2_DIRECTION);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        double shooterTicksPerRev = MOTOR_ENCODER_TICKS_PER_REV * SHOOTER_GEAR_RATIO;
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        // ---- servos (no position until START: nothing moves during INIT)
        Servo armL = hardwareMap.get(Servo.class, "sL");
        Servo armR = hardwareMap.get(Servo.class, "sR");
        armL.setDirection(Servo.Direction.REVERSE);
        armR.setDirection(Servo.Direction.FORWARD);
        Servo cameraL = hardwareMap.get(Servo.class, "s2L");
        Servo cameraR = hardwareMap.get(Servo.class, "s2R");
        cameraL.setDirection(Servo.Direction.REVERSE);
        cameraR.setDirection(Servo.Direction.FORWARD);

        // ---- camera: AprilTag finder for the tip check (on from START, when the camera goes UP).
        // "Auto kamera nélkül": the camera is not opened at all (all three stay null, every use checks for that).
        final boolean camera = useCamera();
        AprilTagProcessor tagFinder = null;
        CameraAutoExposure cameraExposure = null;
        VisionPortal visionPortal = null;
        if (camera) {
            tagFinder = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                    .setLensIntrinsics(TAG_LENS_FX, TAG_LENS_FY, CAMERA_WIDTH / 2.0, CAMERA_HEIGHT / 2.0)
                    .setDrawTagOutline(true)
                    .setDrawTagID(true)
                    .setDrawAxes(false)
                    .setSuppressCalibrationWarnings(true)
                    .build();
            tagFinder.setDecimation(TAG_DECIMATION);
            // Our own automatic exposure + white balance (teamcode/CameraAutoExposure): the webcam's own one made the
            // picture far too dark, so the tip check never saw the tags. Measures only (added FIRST), corrects in update().
            cameraExposure = new CameraAutoExposure();
            visionPortal = new VisionPortal.Builder()
                    .addProcessor(cameraExposure)
                    .addProcessor(tagFinder)
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                    .enableLiveView(false)
                    .build();
            visionPortal.setProcessorEnabled(tagFinder, false);
        }

        // ---- odometry (Pedro's Pinpoint localizer), full reset at INIT. THE ROBOT MUST STAND STILL.
        PedroOdometry odo = new PedroOdometry(this);
        AutoPoseHandoff.clear();   // a new auto: forget the last one's end position (saved again every loop below)
        int startIndex = START_DEFAULT_INDEX;
        if (odo.found()) {
            telemetry.addLine("Resetting the odometry and calibrating the gyro, DON'T TOUCH THE ROBOT...");
            telemetry.update();
            odo.reset(this);
            odo.setFieldPoseCm(this, START_X_CM[startIndex], START_Y_CM[startIndex], START_HEADING_DEG[startIndex]);
        }

        // ---- INIT loop: choose the start position (LB / RB), TRIANGLE = recalibrate. Nothing moves.
        while (opModeInInit()) {
            boolean startChanged = false;
            if (gamepad1.rightBumperWasPressed()) {
                startIndex = (startIndex + 1) % START_NAMES.length;
                startChanged = true;
            }
            if (gamepad1.leftBumperWasPressed()) {
                startIndex = (startIndex + START_NAMES.length - 1) % START_NAMES.length;
                startChanged = true;
            }
            if (gamepad1.triangleWasPressed() && odo.found()) {
                telemetry.addLine("Recalibrating, DON'T TOUCH THE ROBOT...");
                telemetry.update();
                odo.reset(this);
                startChanged = true;
            }
            if (startChanged && odo.found()) {
                odo.setFieldPoseCm(this, START_X_CM[startIndex], START_Y_CM[startIndex], START_HEADING_DEG[startIndex]);
            }
            odo.update();
            String cameraProblem = camera ? cameraExposure.problemText() : null;   // camera not working: what to do
            if (cameraProblem != null) {
                telemetry.addLine(cameraProblem);
            }
            telemetry.addLine(CODE_VERSION);
            telemetry.addLine(camera ? "AUTO KAMERÁVAL (tip check + second shot)"
                    : "AUTO KAMERA NÉLKÜL (shot, garden pollen, park; camera not used)");
            telemetry.addLine("START POSITION (LB / RB = change):");
            telemetry.addLine(">> " + START_NAMES[startIndex] + " <<");
            telemetry.addLine("   Put the robot THERE, keep it still, TRIANGLE = recalibrate + reset to it.");
            telemetry.addData("field pos (Pedro)", String.format("X %.1f cm  Y %.1f cm  heading %.1f deg  [%s]",
                    odo.xCm, odo.yCm, odo.headingDeg, odo.status));
            telemetry.addData("gyro calibration", PinpointReset.lastMessage);
            if (!odo.found()) {
                telemetry.addLine("!! NO PINPOINT in the DS config: the auto will not drive.");
            }
            if (camera) {
                cameraExposure.update(visionPortal);   // already in INIT, so the picture is good by START
                telemetry.addData("camera", cameraExposure.statusText());
            }
            telemetry.update();
            odo.drawOnField(Double.NaN, 0, 0);
            sleep(50);
        }
        if (isStopRequested()) {
            if (camera) {
                cameraExposure.restoreCameraAuto(visionPortal);
                visionPortal.close();
            }
            return;
        }

        // ---- START
        boolean isRed = START_IS_RED[startIndex];
        buildPath(camera);
        if (!isRed) {
            reflectForBlue();
        }
        ElapsedTime autoTimer = new ElapsedTime();
        ElapsedTime shooterTimer = new ElapsedTime();
        ElapsedTime voltageTimer = new ElapsedTime();
        ElapsedTime stepTimer = new ElapsedTime();
        long lastShooterNanos = System.nanoTime();
        double batteryVolts = battery != null ? battery.getVoltage() : 12.0;
        double shooterI = 0;
        boolean shooterSpunUp = false;    // soft start over: HOLD gains between shots
        double shooterSpunUpSeconds = 0;  // when it got there (seconds after START), for the telemetry (2026-12-12)
        boolean shooterShooting = false;  // the balls were fed in the last loop: AGGRESSIVE gains (2026-12-11)
        boolean shooterNoEncoder = false;
        double shooterLowSeconds = 0;     // how long the speed has read (almost) 0 in a row
        int shooterEncoderSwitches = 0;   // how often it switched to plain power and back (telemetry)

        setServoPair(armL, armR, ARM_UP, ARM_SL_OFFSET);
        AutoPoseHandoff.saveArm(false);
        if (camera) {
            setServoPair(cameraL, cameraR, CAMERA_UP, CAMERA_S2L_OFFSET);   // camera UP: the tip check needs the tags
            visionPortal.setProcessorEnabled(tagFinder, true);
        }
        boolean intakeOn = true;

        GoToPose controller = MainTeleOp.makeHomeController();   // Main's tuned go-home gains
        int stepIndex = 0;
        boolean stepStarted = false;
        double closestCm = Double.MAX_VALUE;
        // The current drive target (set when a drive step starts).
        double targetX = 0, targetY = 0, targetHeading = 0;
        double goalX = Double.NaN, goalY = Double.NaN;   // DRIVE_TO_SHOT: the point it drives toward now (HiveRoute)
        boolean viaPhase = false;            // DRIVE_TO_SHOT: that point is not the spot yet
        int flowerIndex = -1;                // DRIVE_TO_FLOWER: the chosen flower (FLOWER_* index)
        // The spot the robot holds while shooting / waiting (the last drive target it reached).
        double holdX = 0, holdY = 0, holdHeading = 0;
        boolean holdActive = false;
        double shootFed = 0;
        boolean shootFeeding = false;
        long lastFeedNanos = System.nanoTime();
        // Shooting cell + tip check.
        int shotCell = FIRST_CELL;           // in the red view: 0 = the cell on our garden's side, 1 = the other (spotIndex)
        boolean tipped = false;
        boolean baselineSeen = false;        // the near cell's tags were seen at the first shot (camera CAN see them)
        int lookFrames = 0, lookHits = 0;    // LOOK / TIP_CHECK: new pictures looked at, and how many showed the tags
        Set<String> groupsSeen = new HashSet<>();   // the tag groups in the newest picture
        String tipNote = "not checked yet";
        // AprilTag odometry correction (2026-12-16): the same pictures as the LOOK / TIP_CHECK steps.
        TagPositionFix tagFix = new TagPositionFix();
        final boolean fixWanted = camera && TagPositionFix.isCalibrated();
        String status = "running";
        boolean finished = false;
        // Ball counter (2026-12-15g): starts ASSUMING the 4 preloaded balls.
        BallCounter ballCounter = new BallCounter();
        ballCounter.assume(4, getRuntime());
        WheelHold m1Hold = new WheelHold();   // keeps the 3rd stage still when it isn't feeding (same as Main)
        ElapsedTime intakeCurrentTimer = new ElapsedTime();
        double intakeAmps = 0;
        String ballNote = "";

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            odo.update();
            boolean odometryOk = odo.ok();
            // Hand the position to Main TeleOp (2026-12-12): it continues from here instead of from the start position.
            if (odometryOk) {
                AutoPoseHandoff.save(odo, isRed);
            }
            // Only NEW pictures count (getFreshDetections = null if the camera sent nothing new since the last loop),
            // so the tip check knows how many pictures it really looked at.
            List<AprilTagDetection> fresh = camera ? tagFinder.getFreshDetections() : null;
            boolean newPicture = fresh != null;
            if (newPicture) {
                groupsSeen = tagGroupsIn(fresh);
            }

            // ------------------------------------------------ shooter speed controller (Main's: soft start, HOLD between
            // shots, AGGRESSIVE only while feeding; 2026-12-11)
            long shooterNow = System.nanoTime();
            double shooterDt = Math.min(0.1, (shooterNow - lastShooterNanos) / 1e9);
            lastShooterNanos = shooterNow;
            if (battery != null && voltageTimer.seconds() > SHOOTER_VOLTAGE_READ_S) {
                batteryVolts = battery.getVoltage();
                voltageTimer.reset();
            }
            double voltageFix = 12.0 / Math.max(batteryVolts, 8.0);
            double spinupShare = Math.min(1.0, shooterTimer.seconds() / SHOOTER_SPINUP_S);
            double shooterGoalRpm = SHOOTER_RPM * spinupShare;
            double shooterRpm = Math.abs(shooterEncoder.getVelocity()) / shooterTicksPerRev * 60.0;
            // Encoder check (Main's fixed one, see SHOOTER_NO_SPEED_SECONDS): only a LASTING "no speed" counts, and a
            // real speed reading brings the speed control back.
            if (shooterTimer.seconds() > SHOOTER_ENCODER_CHECK_SECONDS) {
                if (shooterRpm < 0.1 * shooterGoalRpm) {
                    shooterLowSeconds += shooterDt;
                } else {
                    shooterLowSeconds = 0;
                }
                if (!shooterNoEncoder && shooterLowSeconds >= SHOOTER_NO_SPEED_SECONDS) {
                    shooterNoEncoder = true;
                    shooterEncoderSwitches++;
                    RobotLog.ww("MainAuto", "shooter: NO SPEED READING for %.1f s (reads %.0f rpm, goal %.0f) -> plain power. Battery %.1f V",
                            shooterLowSeconds, shooterRpm, shooterGoalRpm, batteryVolts);
                } else if (shooterNoEncoder && shooterRpm > SHOOTER_ENCODER_BACK_SHARE * shooterGoalRpm) {
                    shooterNoEncoder = false;
                    shooterI = 0;
                    shooterEncoderSwitches++;
                    RobotLog.ww("MainAuto", "shooter: speed reading is back (%.0f rpm) -> speed control again", shooterRpm);
                }
            }
            double feedforward = SHOOTER_KF * shooterGoalRpm * SHOOTER_GEAR_RATIO * voltageFix;
            double shooterPower;
            if (shooterNoEncoder) {
                shooterPower = feedforward;
            } else {
                double errorRpm = shooterGoalRpm - shooterRpm;
                if (shooterShooting && errorRpm > SHOOTER_FULL_POWER_BELOW_RPM) {
                    shooterPower = 1.0;
                } else {
                    double kp = shooterShooting ? SHOOTER_HARD_KP : shooterSpunUp ? SHOOTER_HOLD_KP : SHOOTER_SOFT_KP;
                    double ki = shooterShooting ? SHOOTER_HARD_KI : shooterSpunUp ? SHOOTER_HOLD_KI : SHOOTER_SOFT_KI;
                    shooterI = Range.clip(shooterI + ki * errorRpm * shooterDt, -SHOOTER_I_LIMIT, SHOOTER_I_LIMIT);
                    shooterPower = feedforward + kp * errorRpm + shooterI;
                }
            }
            shooter.setPower(Range.clip(shooterPower, 0.0, 1.0));
            boolean shooterAtSpeed = !shooterNoEncoder
                    && Math.abs(shooterRpm - SHOOTER_RPM) <= SHOOTER_READY_TOLERANCE * SHOOTER_RPM;
            if (!shooterSpunUp && spinupShare >= 1.0
                    && (shooterAtSpeed || shooterTimer.seconds() > SHOOTER_SPINUP_S + 3.0)) {
                shooterSpunUp = true;
                shooterSpunUpSeconds = shooterTimer.seconds();   // how long the spin-up really took (2026-12-12)
                RobotLog.ii("MainAuto", "shooter %s after %.2f s (ramp %.2f s)",
                        shooterAtSpeed ? "AT SPEED" : "NOT at speed, gave up waiting", shooterSpunUpSeconds, SHOOTER_SPINUP_S);
            }

            // ------------------------------------------------ the path, step by step
            int spot = spotIndex(isRed, shotCell);   // the current shooting spot / cell (SPOT_* index)
            double forward = 0, right = 0, clockwise = 0;
            boolean feeding = false;
            boolean drivingNow = false;
            boolean pauseIntake = false;   // LOOK / TIP_CHECK: m0 stopped, its shaking blurs the camera
            // Running out of time: skip what is left and go park, so the 5 points are not lost.
            if (!finished && parkStepIndex >= 0 && stepIndex < parkStepIndex
                    && autoTimer.seconds() > (camera ? PARK_LATEST_START_CAMERA_S : PARK_LATEST_START_S)) {
                RobotLog.ii("MainAuto", "time %.1f s: skipping to park (was at step %d)", autoTimer.seconds(), stepIndex + 1);
                stepIndex = parkStepIndex;
                stepStarted = false;
                holdActive = false;
            }
            Step step = (!finished && stepIndex < path.size()) ? path.get(stepIndex) : null;
            if (step == null && !finished) {
                finished = true;
                status = "DONE";
            }
            if (step != null) {
                boolean skipStep = false;   // this step has nothing to do (see Step.backOut / onlyFromBelow)
                if (!stepStarted) {
                    stepStarted = true;
                    stepTimer.reset();
                    controller.reset();
                    closestCm = Double.MAX_VALUE;
                    shootFed = 0;
                    shootFeeding = false;
                    lookFrames = 0;
                    lookHits = 0;
                    tagFix.start();
                    if (step.kind == Kind.DRIVE) {
                        targetX = step.x;
                        targetY = step.y;
                        targetHeading = step.heading;
                        // Already past a "from below only" point (red-view Y; step.y is already turned for blue).
                        double redViewYNow = isRed ? odo.yCm : FIELD_CM - odo.yCm;
                        double redViewYStep = isRed ? step.y : FIELD_CM - step.y;
                        skipStep = step.onlyFromBelow && redViewYNow >= redViewYStep;
                    } else if (step.kind == Kind.DRIVE_TO_FLOWER && step.backOut) {
                        // Back out to the line-up point of the flower it went to (none picked = nothing to do).
                        skipStep = flowerIndex < 0;
                        if (!skipStep) {
                            double face = Math.toRadians(FLOWER_FACE_DEG[flowerIndex]);
                            double standoff = flowerStandoffCm() + FLOWER_LINEUP_EXTRA_CM;
                            targetX = FLOWER_X_CM[flowerIndex] - standoff * Math.cos(face);
                            targetY = FLOWER_Y_CM[flowerIndex] - standoff * Math.sin(face);
                            targetHeading = FLOWER_FACE_DEG[flowerIndex];
                        }
                    } else if (step.kind == Kind.DRIVE_TO_SHOT) {
                        // Which cell: the first shot = FIRST_CELL; the next = the other one if the HIVE tipped.
                        if (step.on && tipped) {
                            shotCell = 1 - shotCell;
                        }
                        tipped = false;
                        spot = spotIndex(isRed, shotCell);
                        targetX = SPOT_X_CM[spot];
                        targetY = SPOT_Y_CM[spot];
                        targetHeading = AngleUnit.normalizeDegrees(
                                SPOT_AIM_DEG[spot] - SHOOTER_DIRECTION_DEG + MainTeleOp.aimTrimDeg(spot));
                    } else if (step.kind == Kind.DRIVE_TO_FLOWER) {
                        // LINE-UP (step.on false): our flower nearest to the robot NOW (= the spot it just shot from).
                        // APPROACH (step.on true): the same flower. Stop point: straight out from the flower's wall by
                        // flowerStandoffCm() (+ FLOWER_LINEUP_EXTRA_CM for the line-up), facing the wall.
                        if (!step.on || flowerIndex < 0) {
                            flowerIndex = nearestFlower(isRed, odo.xCm, odo.yCm);
                        }
                        double face = Math.toRadians(FLOWER_FACE_DEG[flowerIndex]);
                        double standoff = flowerStandoffCm() + (step.on ? 0 : FLOWER_LINEUP_EXTRA_CM);
                        targetX = FLOWER_X_CM[flowerIndex] - standoff * Math.cos(face);
                        targetY = FLOWER_Y_CM[flowerIndex] - standoff * Math.sin(face);
                        targetHeading = FLOWER_FACE_DEG[flowerIndex];
                        RobotLog.ii("MainAuto", "flower %s: %s, to (%.0f, %.0f) facing %.0f, gap %.0f cm",
                                step.on ? "approach" : "line-up", FLOWER_NAMES[flowerIndex], targetX, targetY,
                                targetHeading, FLOWER_GAP_CM + (step.on ? 0 : FLOWER_LINEUP_EXTRA_CM));
                    }
                }
                boolean stepDone = skipStep;
                String fail = null;
                if (!skipStep) switch (step.kind) {
                    case DRIVE:
                    case DRIVE_TO_SHOT:
                    case DRIVE_TO_FLOWER: {
                        if (!odometryOk) {
                            fail = "odometry lost";
                            break;
                        }
                        drivingNow = true;
                        double gx = targetX, gy = targetY, gh = targetHeading;
                        viaPhase = false;
                        if (step.kind == Kind.DRIVE_TO_SHOT) {
                            // Beside the HIVE: around the leg first, then to the spot.
                            double[] goal = HiveRoute.next(isRed, odo.xCm, odo.yCm, targetX, targetY);
                            gx = goal[0];
                            gy = goal[1];
                            viaPhase = gx != targetX || gy != targetY;
                        }
                        if (gx != goalX || gy != goalY) {
                            goalX = gx;
                            goalY = gy;
                            closestCm = Double.MAX_VALUE;   // another point: the runaway check starts again
                        }
                        controller.driveMax = step.maxPower > 0 ? step.maxPower : MainTeleOp.HOME_DRIVE_MAX;
                        controller.doneCm = ARRIVE_CM;
                        controller.doneDeg = ARRIVE_DEG;
                        boolean arrived = controller.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                                gx, gy, gh);
                        closestCm = Math.min(closestCm, controller.distanceCm);
                        if (step.pass) {
                            arrived = controller.distanceCm < PASS_CM;
                        } else if (viaPhase) {
                            arrived = false;   // HiveRoute gives the next point by itself
                        }
                        if (step.kind == Kind.DRIVE_TO_SHOT && newPicture && cellSeen(groupsSeen, spot)) {
                            baselineSeen = true;
                        }
                        if (arrived) {
                            stepDone = true;
                            holdX = gx;
                            holdY = gy;
                            holdHeading = gh;
                            holdActive = true;
                        } else if (controller.distanceCm > closestCm + RUNAWAY_CM) {
                            fail = "RUNAWAY (odometry doesn't match the motion)";
                        } else if (stepTimer.seconds() > step.seconds) {
                            if (step.push) {
                                stepDone = true;       // pushed into the wall as far as it goes: fine, go on
                                holdActive = step.kind == Kind.DRIVE_TO_SHOT;   // and don't keep pushing (a spot: hold it)
                                holdX = gx;
                                holdY = gy;
                                holdHeading = gh;
                            } else {
                                fail = "couldn't reach it in " + step.seconds + " s";
                            }
                        } else {
                            forward = controller.forwardPower;
                            right = controller.rightPower;
                            clockwise = controller.clockwisePower;
                        }
                        break;
                    }
                    case SHOOT: {
                        if (newPicture && cellSeen(groupsSeen, spot)) {
                            baselineSeen = true;
                        }
                        // Wait for AT SPEED (at most SHOOTER_SPEED_WAIT_S), then feed for step.seconds.
                        if (!shootFeeding && (shooterAtSpeed || stepTimer.seconds() > SHOOTER_SPEED_WAIT_S)) {
                            shootFeeding = true;
                            lastFeedNanos = System.nanoTime();
                        }
                        if (shootFeeding) {
                            long now = System.nanoTime();
                            shootFed += (now - lastFeedNanos) / 1e9;
                            lastFeedNanos = now;
                            feeding = shootFed < step.seconds;
                            stepDone = !feeding;
                        }
                        break;
                    }
                    case LOOK: {
                        // Baseline at the first shot: the cell is surely UP now. Intake stopped, wait TIP_SETTLE_S,
                        // then look until the tags are seen (or step.seconds). Already seen on the way = done at once.
                        pauseIntake = true;
                        double t = stepTimer.seconds();
                        if (t >= TIP_SETTLE_S && newPicture) {
                            lookFrames++;
                            if (cellSeen(groupsSeen, spot)) {
                                lookHits++;
                            }
                        }
                        if (lookHits > 0) {
                            baselineSeen = true;
                        }
                        if (fixWanted && t >= TIP_SETTLE_S && newPicture) {
                            tagFix.addPicture(fresh, spot, odo);
                        }
                        if ((baselineSeen && (!fixWanted || tagFix.enough())) || t >= TIP_SETTLE_S + step.seconds) {
                            if (fixWanted) {
                                correctOdometry(tagFix, odo, controller, autoTimer.seconds());
                            }
                            tipNote = baselineSeen ? "baseline OK (" + cellGroupText(spot) + " seen at the first shot)"
                                    : "baseline: " + cellGroupText(spot) + " NOT seen at the first shot (" + lookFrames
                                    + " pictures)";
                            RobotLog.ii("MainAuto", "tip baseline: seen=%b, %d/%d pictures, groups %s, t=%.1f s",
                                    baselineSeen, lookHits, lookFrames, groupsSeen, autoTimer.seconds());
                            stepDone = true;
                        }
                        break;
                    }
                    case TIP_CHECK: {
                        // After the pickup, standing at the check spot: intake stopped, wait TIP_SETTLE_S (shaking stops),
                        // then look for TIP_LOOK_S. Seen in TIP_SEEN_FRAMES pictures = the near cell is UP = not tipped
                        // (it stops early then). Not seen = TIPPED, unless we can't trust the camera (CAN'T TELL).
                        pauseIntake = true;
                        double t = stepTimer.seconds();
                        if (t >= TIP_SETTLE_S && newPicture) {
                            lookFrames++;
                            if (cellSeen(groupsSeen, spot)) {
                                lookHits++;
                            }
                        }
                        if (fixWanted && t >= TIP_SETTLE_S && newPicture) {
                            tagFix.addPicture(fresh, spot, odo);
                        }
                        boolean seen = lookHits >= TIP_SEEN_FRAMES;
                        if ((seen && (!fixWanted || tagFix.enough())) || t >= TIP_SETTLE_S + TIP_LOOK_S) {
                            if (fixWanted && seen) {
                                correctOdometry(tagFix, odo, controller, autoTimer.seconds());
                            }
                            String counts = lookHits + " / " + lookFrames + " pictures";
                            String cantTell = null;
                            if (seen) {
                                tipped = false;
                                tipNote = "NOT tipped (" + cellGroupText(spot) + " seen, " + counts + ") -> shoot here";
                            } else if (cameraExposure.problemText() != null || lookFrames < TIP_MIN_FRAMES) {
                                cantTell = "camera not sending pictures (" + counts + ")";
                            } else if (TIP_NEED_BASELINE && !baselineSeen) {
                                cantTell = "tags never seen, not even at the first shot (" + counts + ")";
                            } else {
                                tipped = true;
                                tipNote = "TIPPED (" + cellGroupText(spot) + " gone, " + counts + ") -> far spot";
                            }
                            if (cantTell != null) {
                                tipped = !TIP_CANT_TELL_SHOOTS_NEAR;
                                tipNote = "CAN'T TELL: " + cantTell + " -> " + (tipped ? "far spot" : "shoot here");
                            }
                            RobotLog.ii("MainAuto", "tip check: %s | groups in the last picture %s, baseline %b, t=%.1f s",
                                    tipNote, groupsSeen, baselineSeen, autoTimer.seconds());
                            stepDone = true;
                        }
                        break;
                    }
                    case WAIT:
                        stepDone = stepTimer.seconds() >= step.seconds;
                        break;
                    case ARM:
                        setServoPair(armL, armR, step.on ? ARM_DOWN : ARM_UP, ARM_SL_OFFSET);
                        AutoPoseHandoff.saveArm(step.on);   // DOWN at the end = Main starts with it DOWN (2026-12-12d)
                        stepDone = true;
                        break;
                    case INTAKE:
                        intakeOn = step.on;
                        stepDone = true;
                        break;
                }
                if (fail != null) {
                    finished = true;
                    status = "STOPPED at step " + (stepIndex + 1) + " (" + step.name + "): " + fail;
                    forward = right = clockwise = 0;
                    feeding = false;
                    holdActive = false;
                    drivingNow = false;
                } else if (stepDone) {
                    stepIndex++;
                    stepStarted = false;
                }
            }

            // Not driving this loop: hold the last spot (shooting / tip check / done), so a bump is resisted.
            if (!drivingNow && holdActive && odometryOk) {
                controller.driveMax = MainTeleOp.HOME_DRIVE_MAX;
                controller.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS, holdX, holdY, holdHeading);
                if (controller.distanceCm > ARRIVE_CM || Math.abs(controller.headingErrorDeg) > ARRIVE_DEG) {
                    forward = controller.forwardPower;
                    right = controller.rightPower;
                    clockwise = controller.clockwisePower;
                }
            }

            // ------------------------------------------------ intake / feeding + ball counter (2026-12-15g)
            double m0Power = feeding ? M0_SHOOT_POWER : (intakeOn && !pauseIntake) ? INTAKE_POWER : 0;
            double m3Power = feeding ? MainTeleOp.m3FeedPower(shootFed) : 0;
            shooterShooting = feeding;   // the shooter controller uses it in the next loop (aggressive only while feeding)
            double nowS = getRuntime();
            if (BALL_COUNT_ON) {
                BallCounter.State ballStateBefore = ballCounter.state();
                int ballCountBefore = ballCounter.count();
                if (feeding) {
                    ballCounter.assume(0, nowS);   // a shot empties the robot: 0 balls, no measuring while feeding
                } else if (m0Power > 0) {
                    BallCounter.State bs = ballCounter.state();
                    if (bs == BallCounter.State.ASSUMED && ballCounter.count() == 0) {
                        ballCounter.startCounting(nowS, 0);   // first pickup after a shot: measure from 0
                    }
                    if (ballCounter.state() != BallCounter.State.ASSUMED) {   // the 4 preloaded are never measured
                        boolean freshAmps = false;
                        if (intakeCurrentTimer.seconds() >= INTAKE_CURRENT_READ_S) {
                            intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
                            intakeCurrentTimer.reset();
                            freshAmps = true;
                        }
                        ballCounter.update(nowS, freshAmps, intakeAmps);
                        m0Power = ballCounter.m0Power(m0Power);
                        m3Power = ballCounter.m3Power();
                    }
                } else if (ballCounter.state() != BallCounter.State.ASSUMED
                        && ballCounter.state() != BallCounter.State.FULL) {
                    // m0 paused (tip check) or off: when it spins again, its start-up current is not counted.
                    ballCounter.startCounting(nowS, ballCounter.count());
                }
                boolean ballChanged = ballCounter.state() != ballStateBefore || ballCounter.count() != ballCountBefore;
                if (ballChanged && ballCounter.state() != BallCounter.State.SETTLING) {
                    RobotLog.ii("MainAuto", "ball counter: %s, count %d, baseline %.2f A, decided on %.2f A, now %.2f A, t=%.1f s",
                            ballCounter.state(), ballCounter.count(), ballCounter.baselineAmps(), ballCounter.decidedAmps(), intakeAmps,
                            autoTimer.seconds());
                }
                // FULL: skip the pickup steps that are left, on to the next part ("back out"). Checked every loop, so a
                // pickup step that starts while already FULL is skipped too.
                if (ballCounter.state() == BallCounter.State.FULL && !finished
                        && stepIndex < path.size() && path.get(stepIndex).pickup) {
                    int next = stepIndex;
                    while (next < path.size() && path.get(next).pickup) {
                        next++;
                    }
                    ballNote = String.format("FULL at %.1f s: skipped %d pickup step(s)", autoTimer.seconds(),
                            next - stepIndex);
                    RobotLog.ii("MainAuto", "ball counter FULL during '%s': skipping to step %d", path.get(stepIndex).name,
                            next + 1);
                    stepIndex = next;
                    stepStarted = false;
                    holdActive = false;
                }
            }
            intake.setPower(m0Power);
            intake2.setPower(m3Power);
            int m1Position = intake3.getCurrentPosition();
            if (feeding) {
                if (m1Hold.holding()) {
                    RobotLog.ii("MainAuto", "m1 hold: %s", m1Hold.statusText());
                }
                intake3.setPower(m1Hold.drive(MainTeleOp.M1_SHOOT_POWER, m1Position, getRuntime()));
            } else {
                intake3.setPower(m1Hold.hold(m1Position, getRuntime()));
            }

            // ------------------------------------------------ mecanum drive (robot frame, same mix as Main)
            drive(frontLeft, frontRight, rearLeft, rearRight, forward, right, clockwise);

            // ------------------------------------------------ telemetry
            String cameraProblem = camera ? cameraExposure.problemText() : null;   // camera not working: what to do
            if (cameraProblem != null) {
                telemetry.addLine(cameraProblem);
            }
            telemetry.addLine(CODE_VERSION);
            telemetry.addLine(camera ? "AUTO KAMERÁVAL" : "AUTO KAMERA NÉLKÜL");
            telemetry.addData("time", String.format("%.1f s", autoTimer.seconds()));
            telemetry.addData("start", START_NAMES[startIndex]);
            if (step != null && !finished) {
                telemetry.addData("step", String.format("%d / %d: %s%s", stepIndex + 1, path.size(), step.name,
                        step.kind == Kind.DRIVE_TO_SHOT ? " (" + SPOT_NAMES[spot] + (viaPhase ? ", around the HIVE" : "") + ")"
                        : step.kind == Kind.DRIVE_TO_FLOWER && flowerIndex >= 0
                                ? String.format(" (%s, gap %.0f cm)", FLOWER_NAMES[flowerIndex], FLOWER_GAP_CM) : ""));
                if (drivingNow) {
                    telemetry.addData("   to go", String.format("%.0f cm, %.1f deg", controller.distanceCm, controller.headingErrorDeg));
                } else if (step.kind == Kind.LOOK || step.kind == Kind.TIP_CHECK) {
                    telemetry.addData("   looking", stepTimer.seconds() < TIP_SETTLE_S ? "intake stopped, settling..."
                            : String.format("%s seen in %d / %d pictures", cellGroupText(spot), lookHits, lookFrames));
                } else if (step.kind == Kind.SHOOT) {
                    telemetry.addData("   fed", shootFeeding ? String.format("%.1f / %.1f s", shootFed, step.seconds)
                            : "waiting for the shooter (AT SPEED)");
                }
            } else {
                telemetry.addData("auto", status);
            }
            if (camera) {
                telemetry.addData("tip check", tipNote);
                telemetry.addData("AprilTag correction", tagFix.note);
                telemetry.addData("tags seen", groupsSeen.isEmpty() ? "none" : String.join(", ", groupsSeen));
                cameraExposure.update(visionPortal);
                telemetry.addData("camera", cameraExposure.statusText());
            }
            telemetry.addData("shooter", String.format("%.0f rpm (target %.0f) %s%s%s%s", shooterRpm, SHOOTER_RPM,
                    shooterAtSpeed ? "AT SPEED" : "spinning up",
                    shooterNoEncoder ? " (NO SPEED READING! plain power, comes back by itself)" : "",
                    shooterEncoderSwitches > 0 ? String.format(" [encoder dropped out / came back %d x]", shooterEncoderSwitches) : "",
                    shooterSpunUp ? String.format("  [at speed after %.1f s]", shooterSpunUpSeconds) : ""));
            if (BALL_COUNT_ON) {
                telemetry.addData("balls", ballCounter.statusText(nowS) + String.format("  [m0 %.2f A]", intakeAmps)
                        + (ballNote.isEmpty() ? "" : "  " + ballNote));
            }
            telemetry.addData("3rd intake (m1)", m1Hold.statusText());

            telemetry.addData("field pos (Pedro)", String.format("X %.1f cm  Y %.1f cm  heading %.1f deg  [%s]",
                    odo.xCm, odo.yCm, odo.headingDeg, odo.status));
            telemetry.update();
            if (drivingNow) {
                odo.drawOnField(targetX, targetY, targetHeading);
            } else {
                odo.drawOnField(Double.NaN, 0, 0);
            }
        }

        if (camera) {
            cameraExposure.restoreCameraAuto(visionPortal);   // the next OpMode gets the camera's own automatic back
            visionPortal.close();
        }
    }

    // The look is over: move the odometry to where the AprilTags say the robot is (if the pictures are good).
    static void correctOdometry(TagPositionFix tagFix, PedroOdometry odo, GoToPose controller, double autoSeconds) {
        if (tagFix.finish(odo)) {
            controller.reset();   // the position jumped: that is not a speed
        }
        RobotLog.ii("MainAuto", "AprilTag correction: %s, t=%.1f s", tagFix.note, autoSeconds);
    }

    // Does this picture show the cell's tags? (TIP_ANY_GROUP_COUNTS: any tag group counts.)
    static boolean cellSeen(Set<String> groups, int spot) {
        return TIP_ANY_GROUP_COUNTS ? !groups.isEmpty() : groups.contains(SPOT_TAG_GROUP[spot]);
    }

    static String cellGroupText(int spot) {
        return TIP_ANY_GROUP_COUNTS ? "any tag" : SPOT_TAG_GROUP[spot] + " tags";
    }

    // The names of the AprilTag groups in these detections ("RED AUDIENCE", ...). With the BioBuzz library the SDK
    // reports tags 30-45 only as whole groups (clusters), see Main's findTagTarget.
    static Set<String> tagGroupsIn(List<AprilTagDetection> detections) {
        Set<String> seen = new HashSet<>();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                seen.add(((AprilTagClusterDetection) detection).metadata.name);
            }
        }
        return seen;
    }

    // Mecanum mix in the robot's own frame (forward + = forward, right + = right, clockwise + = turns clockwise).
    // Same sin/cos formula as Main with driveHeading = 0.
    static void drive(DcMotor fl, DcMotor fr, DcMotor rl, DcMotor rr, double forward, double right, double clockwise) {
        double angle = Math.atan2(forward, right);
        double power = Math.hypot(right, forward);
        double sin = Math.sin(angle - Math.PI / 4);
        double cos = Math.cos(angle - Math.PI / 4);
        double max = Math.max(Math.abs(sin), Math.abs(cos));
        double pfl = power * cos / max + clockwise;
        double pfr = power * sin / max - clockwise;
        double prl = power * sin / max + clockwise;
        double prr = power * cos / max - clockwise;
        double scale = power + Math.abs(clockwise);
        if (scale > 1) {
            pfl /= scale;
            pfr /= scale;
            prl /= scale;
            prr /= scale;
        }
        fl.setPower(pfl);
        fr.setPower(pfr);
        rl.setPower(prl);
        rr.setPower(prr);
    }

    // Two servos on the same part: the right one gets pos, the left one pos + leftOffset.
    static void setServoPair(Servo left, Servo right, double pos, double leftOffset) {
        right.setPosition(Range.clip(pos, 0.0, 1.0));
        left.setPosition(Range.clip(pos + leftOffset, 0.0, 1.0));
    }
}
