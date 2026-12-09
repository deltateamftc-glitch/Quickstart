package org.firstinspires.ftc.teamcode.experimental;

import android.graphics.Color;
import android.util.Size;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev9AxisImuOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PIDController;
import org.firstinspires.ftc.teamcode.PinpointReset;
import org.firstinspires.ftc.teamcode.ColorSampler;
import org.firstinspires.ftc.teamcode.WhiteBalanceProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Point;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.List;

// SECONDARY TELEOP = a copy of Main TeleOp as it was on 2026-12-07 (before Main was slimmed down), with everything:
// ball grab, color tools, full telemetry (the startup check was removed on 2026-12-07: nothing may move in INIT). Kept so nothing is lost; Main is the competition OpMode.
// Only change from that Main: the odometry Y direction is flipped (it read backwards).
//   1) Driving: left stick = drive / strafe, right stick = turn. Always field-centric (headless) with heading hold.
//      TRIANGLE switches the right stick between NORMAL turning (left / right = turn) and POINT turning
//      (the robot turns to face the way the right stick points, seen from the driver).
//   2) Ball grab: HOME (PS) = search for yellow balls, lock onto the biggest group, drive at it and push through it,
//      then search again, over and over. HOME again stops it. A software white balance
//      (color fix for tinted light) is always on, so yellow light doesn't fool the color detection.
//   3) Intake / shooting sequence on the D-pad (three stages: m0 = 1st, m3 = 2nd, m1 = 3rd).
//   4) Shooter (one motor, m2) holds a constant speed from START until the end of the match.
//   5) Ball arm (two servos, sL + sR, on the same arm): CROSS switches it between UP and DOWN.
//   6) Camera pitch (two servos, s2L + s2R): CIRCLE tilts the webcam between DOWN and UP.
//   7) AprilTag aim: with the camera UP, HOME turns the robot to face the BioBuzz AprilTags (it only turns,
//      it never drives toward them; the left stick still drives). HOME again stops it.
//      So HOME = ball grab when the camera is DOWN, AprilTag aim when it is UP.
//      With the camera UP the telemetry shows each tag group's distance / bearing / yaw (to find the best shooting spot).
//   8) Odometry (goBILDA Pinpoint, 2026-12-07): the robot's X / Y / heading from the INIT spot, in the telemetry.
//      SQUARE (temporary) = drive back home (the INIT spot) by itself.
// New or untested ideas go to experimental/TestTeleOp first.
@TeleOp(name = "Secondary TeleOp", group = "Test")
public class SecondaryTeleOp extends LinearOpMode {

    // Shown at the top of the Driver Station telemetry, so you can see which version is really on the robot.
    // Change it whenever you change this file (date + a few words about what is new).
    static final String CODE_VERSION = "SECONDARY TELEOP (copy of Main 2026-12-07d, odometry Y flipped, no startup check)";

    // ---------------------------------------------------------------- driving
    static final Rev9AxisImuOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            Rev9AxisImuOrientationOnRobot.LogoFacingDirection.UP;
    static final Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection I2C_PORT_DIRECTION =
            Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection.FORWARD;

    // Heading hold: when nobody is turning the robot on purpose, keep it pointing the same way
    // (uneven wheel drag or a bump would otherwise rotate it).
    static final boolean HEADING_HOLD_ENABLED = true;
    static final double HOLD_DEADBAND_DEG = 1;           // errors smaller than this get no angle correction
    static final double HOLD_KP = 0.02;                  // turn power per degree beyond the deadband (grows smoothly from 0)
    static final double HOLD_KD = 0.001;                 // turn power per deg/s of rotation, resists any drift right away
    static final double MAX_HOLD_TURN_POWER = 0.3;
    static final double HOLD_CAPTURE_DEG_PER_SEC = 20;   // after turning stops, start holding once slower than this

    // Turning modes. TRIANGLE switches between them (short buzz = POINT, long buzz = NORMAL).
    // NORMAL: right stick left / right = turn right / left.
    // POINT:  the robot turns until it faces the way the right stick points, seen from the driver:
    //         stick up = away from you, right = to your right, down = toward you, and every angle in between.
    //         It doesn't matter which way the robot faces now. When you let go of the stick, the robot finishes
    //         the turn and keeps facing that way. "Away from you" is the same direction as for the left stick:
    //         if it is wrong, point the robot away from you and press OPTIONS.
    static final boolean POINT_TURN_AT_START = false;   // true = the match starts in POINT mode
    static final double POINT_STICK_MIN = 0.5;          // push the stick at least this far to choose a direction
                                                        // (near the middle the stick's angle jumps around)
    // Starting values = our auto-turn to 0 deg in TestTeleOp, which stopped without swinging past.
    // Turns too slowly: raise POINT_KP a little. Swings past the direction and back: lower POINT_KP or raise POINT_KD.
    static final double POINT_KP = 0.005;               // turn power per degree still to go
    static final double POINT_KI = 0.02;                // pushes the last few degrees (only within POINT_I_ZONE_DEG)
    static final double POINT_KD = 0.002;               // brakes the turn so it doesn't swing past
    static final double POINT_I_ZONE_DEG = 5;
    static final double MAX_POINT_TURN_POWER = 0.6;
    static final double POINT_TOLERANCE_DEG = 1;        // closer than this...
    static final double POINT_SETTLED_DEG_PER_SEC = 10; // ...and turning slower than this = arrived (heading hold takes over)

    // ---------------------------------------------------------------- ball arm (servos sL + sR)
    // The front arm that rolls the balls out. Two servos hold the SAME arm, facing each other
    // (DS config type "Servo"): "sL" = Expansion Hub servo port 0 (left), "sR" = Control Hub servo port 0 (right).
    // They face each other, so sL is reversed in software. They are not mounted at exactly the same angle,
    // so sL needs ARM_SL_OFFSET more than sR to be in sync (found with experimental/ServoTest: first sR 0 = sL 0.09,
    // then on 2026-11-30 sR 0.07 = sL 0.10). Never give them different angles: they would fight through the arm and get hot.
    // CROSS switches the arm between UP (the rest position) and DOWN. It goes UP at START
    static final String ARM_SL_NAME = "sL";
    static final String ARM_SR_NAME = "sR";
    static final boolean ARM_SL_REVERSED = true;
    static final boolean ARM_SR_REVERSED = false;
    static final double ARM_SL_OFFSET = 0.03;   // sL position = sR position + this (sR 0.07 + 0.03 = sL 0.10)
    static final double ARM_UP = 0.4;          // rest position (sR's number; sL gets + ARM_SL_OFFSET)
    static final double ARM_DOWN = 0.08;     // leaned down (sR's number; sL gets + ARM_SL_OFFSET)

    // ---------------------------------------------------------------- camera pitch (servos s2L + s2R)
    // Two servos tilt the webcam up and down (balls now, AprilTags later). Like the ball arm they hold the same
    // mount and face each other: s2L is reversed, and s2L needs CAMERA_S2L_OFFSET more than s2R to be in sync
    // (found with experimental/CameraServoTest on 2026-12-01: s2R 0.10 = s2L 0.13).
    // CIRCLE switches the camera between DOWN (the rest position) and UP. It goes DOWN at START
    static final String CAMERA_S2L_NAME = "s2L";
    static final String CAMERA_S2R_NAME = "s2R";
    static final boolean CAMERA_S2L_REVERSED = true;
    static final boolean CAMERA_S2R_REVERSED = false;
    static final double CAMERA_S2L_OFFSET = 0.03;   // s2L position = s2R position + this
    static final double CAMERA_DOWN = 0.0;          // rest position (s2R's number; s2L gets + CAMERA_S2L_OFFSET)
    // tilted up (s2R's number; s2L gets + CAMERA_S2L_OFFSET). 0.4 tilted too far up: since 2026-12-07 it is 3/5 of the
    // way from DOWN (0) to the old UP (0.4) = 0.24.
    static final double CAMERA_UP = 0.24;

    // ---------------------------------------------------------------- intake and shooting sequence
    // Three intake stages since 2026-11-23, in the order a ball travels:
    //   1st = m0 (Expansion Hub motor port 3), the main intake
    //   2nd = m3 (Expansion Hub motor port 1), the NEW stage that was added in between
    //   3rd = m1 (Control Hub motor port 0), the old "second intake wheel", now last before the shooter
    // DPAD DOWN = pickup: only the 1st stage (m0) spins until DPAD DOWN is pressed again (2nd m3 and 3rd m1 stay still;
    //             since 2026-11-30; on 2026-12-07 m3 spun too for a while, the team did not like it).
    // DPAD UP   = shooting sequence: all three (m0, m3, m1) spin inward at a steady power the whole time
    //             (m0 at M0_SHOOT_POWER, m3 at M3_SHOOT_POWER, m1 at M1_SHOOT_POWER), feeding
    //             the balls to the shooter. The sequence is over when DPAD UP is pressed again (that stops all three).
    // m3 and m1 share their hub port with an odometry pod's ENCODER, so they never use their encoder here.
    static final double INTAKE_POWER = 0.7;              // m0 only during pickup, forward (+) = pulling balls in
    static final double M0_SHOOT_POWER = 0.7;            // m0 (1st stage) during shooting (steady, inward; since 2026-12-07)
    static final double M3_SHOOT_POWER = 0.7;            // m3 (2nd stage) during shooting (since 2026-12-07)
    static final double M1_SHOOT_POWER = 0.5;            // m1 (3rd stage) during shooting
    // If a wheel spins the wrong way, flip its direction here (FORWARD <-> REVERSE). Nothing else needs to change.
    static final DcMotorSimple.Direction M0_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M3_DIRECTION = DcMotorSimple.Direction.REVERSE;   // new, a guess: check it
    static final DcMotorSimple.Direction M1_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---------------------------------------------------------------- shooter (one motor: m2)
    // One-shooter design since 2026-11-16 (there used to be two motors, m2 and m3).
    // REV UltraPlanetary motor with encoder. The hub's own velocity controller (PIDF) holds the speed.
    // true = the shooter wheels just run at full power (1.0) from START, no speed control.
    // false = they hold SHOOTER_RPM with the PID below.
    static final boolean SHOOTER_FULL_POWER = false;
    static final double SHOOTER_RPM = 2550;         // wheel speed, constantly from START (found with the bumpers, 2026-12-07)
    // RPM_ADJUST: COMMENTED OUT (2026-12-07), the right speed (2550) was found. To use it again, remove the "//" in
    // front of every line marked "RPM_ADJUST" (Ctrl+Shift+F "RPM_ADJUST"): RIGHT BUMPER = rpm + 50, LEFT BUMPER = rpm - 50.
    // static final boolean RPM_ADJUST_ENABLED = true;   // RPM_ADJUST
    // static final double RPM_ADJUST_STEP = 50;          // RPM_ADJUST
    // static final double RPM_ADJUST_MIN = 500;          // RPM_ADJUST
    // static final double RPM_ADJUST_MAX = 6000;         // RPM_ADJUST (the motor's free speed, it can't go faster)
    // Gear ratio = motor turns per shooter wheel turn. 1.0 = no gearbox cartridge (the team went back to 1:1).
    // REV UltraPlanetary cartridges: 3:1 = 2.89 (84/29), 4:1 = 3.61, 5:1 = 5.23.
    static final double SHOOTER_GEAR_RATIO = 1.0;
    static final double MOTOR_ENCODER_TICKS_PER_REV = 28;  // REV UltraPlanetary HD Hex motor encoder, at the motor shaft
    static final double MOTOR_MAX_RPM = 6000;              // free speed of that motor, used for the feedforward (F)
    // Aggressive on purpose: every ball slows the wheels down and they must get back to speed fast.
    // Starting values, tune them while watching the rpm on the Driver Station (P/I up = faster recovery, too high = shaking).
    static final double SHOOTER_P = 150;
    static final double SHOOTER_I = 5;
    static final double SHOOTER_D = 0;
    // If the shooter spins the wrong way, flip this (FORWARD <-> REVERSE). REVERSE was right for the old two-motor
    // shooter; the new one is built differently, so check it on the first test.
    static final DcMotorSimple.Direction M2_DIRECTION = DcMotorSimple.Direction.REVERSE;
    // Safety: if a shooter motor reports (almost) no speed this long after START, its encoder cable is probably
    // missing. Then it runs on plain power instead (the speed controller would otherwise go to full power).
    static final double SHOOTER_ENCODER_CHECK_SECONDS = 1.0;
    static final double SHOOTER_READY_TOLERANCE = 0.03;  // within 3% of the target counts as "at speed"

    // ---------------------------------------------------------------- ball grab (camera)
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_WIDTH = 320;
    static final int CAMERA_HEIGHT = 240;
    // New season: the game pieces are lime-yellow (greenish yellow) balls. The SDK's ColorRange.YELLOW did NOT work:
    // it wants orange-ish yellow (Cr 128 and up), so it caught our gray floor in the yellow light and missed the ball.
    // Our own range, in YCrCb: Y = brightness, Cr = how red (128 = neutral), Cb = how blue (128 = neutral).
    // The ball has very little blue (low Cb), the floor and walls are near neutral (Cb ~120), wood is too red (Cr ~150+).
    // TUNE IT: put the ball in the white box in the middle of the camera stream, read "color in the white box" on the
    // telemetry, and keep that ball's Y / Cr / Cb comfortably inside these limits.
    static final double BALL_MIN_Y = 80;
    static final double BALL_MAX_Y = 255;
    static final double BALL_MIN_CR = 105;
    static final double BALL_MAX_CR = 145;
    static final double BALL_MIN_CB = 0;
    static final double BALL_MAX_CB = 95;
    static final ColorRange BALL_COLOR = new ColorRange(ColorSpace.YCrCb,
            new Scalar(BALL_MIN_Y, BALL_MIN_CR, BALL_MIN_CB),
            new Scalar(BALL_MAX_Y, BALL_MAX_CR, BALL_MAX_CB));
    // Blob size limits in pixels (the whole 320x240 picture is 76800 pixels). A close ball looks big.
    static final double BALL_MIN_AREA = 30;
    static final double BALL_MAX_AREA = 30000;   // anything bigger (a wall, the floor, a lamp) is not a ball
    // 1 = perfect circle. Lower this if a real ball is missed (shadows make it less round).
    static final double BALL_MIN_CIRCULARITY = 0.6;
    // White balance (always on). The full correction turned the picture blue in our yellow room, so the yellow balls
    // were not yellow anymore. Now it only measures the light on grayish things (yellow balls are left out) and only
    // applies part of the correction. Picture still too blue: lower the strength. Still too yellow: raise it.
    static final double WHITE_BALANCE_STRENGTH = 0.5;   // 0 = no correction, 1 = full
    static final double WHITE_BALANCE_MAX_GAIN = 1.6;   // the most one color may be boosted
    // A ball must stay in view this long (robot standing still) before the robot locks onto it and drives.
    // Stops one flickering blob from sending the robot off.
    static final double LOCK_CONFIRM_SECONDS = 0.2;
    // With several balls in view the robot drives toward the biggest group: balls whose centers are
    // closer than this (pixels) count as one group. The group with the most ball area wins.
    static final double CLUSTER_DISTANCE_PX = 100;
    // After a hit (or after losing the ball) the robot searches again, until HOME is pressed.
    static final boolean SEARCH_AGAIN_AFTER_HIT = true;
    // The intake (m0) runs by itself while the ball grab is active (searching, driving, pushing).
    static final boolean AUTO_INTAKE_DURING_GRAB = true;

    // Aiming. Error = how many pixels the ball is right (+) or left (-) of the picture's center.
    static final double AIM_KP = 0.001;
    static final double AIM_KI = 0;
    static final double AIM_KD = 0;
    static final double AIM_I_ZONE_PX = 40;
    static final double AIM_TOLERANCE_PX = 10;   // close enough to center: stop turning
    static final double AIM_MIN_POWER = 0.08;    // smallest turn power that still moves the robot
    static final double MAX_AIM_TURN_POWER = 0.4;

    // Distance estimate: a ball looks half as big when it is twice as far away.
    // CALIBRATE: put a ball exactly CALIBRATION_DISTANCE_CM in front of the camera lens,
    // read its radius in pixels, and write it into CALIBRATION_RADIUS_PX.
    static final double CALIBRATION_DISTANCE_CM = 30;
    static final double CALIBRATION_RADIUS_PX = 48;   // rough guess, never measured

    // Drive at the ball and push through it, then stop.
    static final double HIT_APPROACH_POWER = 0.35;     // forward power while steering toward the ball
    static final double HIT_PUSH_START_CM = 20;        // closer than this: stop steering and push straight
    static final double HIT_LOST_NEAR_CM = 40;         // ball vanished closer than this = it went under the camera, push
    static final double HIT_LOST_GRACE_SECONDS = 0.3;  // keep driving if the ball flickers out of view this briefly
    static final double HIT_PUSH_POWER = 0.6;
    // How long the straight push lasts (longer = drives further). 1.0 s drove ~40 cm past the pickup, so it is
    // much shorter now. Still too far: lower it. Ball not picked up any more: raise it a little (0.05 s steps).
    static final double HIT_PUSH_SECONDS = 0.45;
    // The push holds the heading it started with.
    static final double PUSH_HEADING_KP = 0.02;
    static final double PUSH_HEADING_KI = 0.02;
    static final double PUSH_HEADING_KD = 0.002;
    static final double PUSH_HEADING_I_ZONE_DEG = 5;
    static final double MAX_PUSH_TURN_POWER = 0.6;

    // Lost-ball chase ("overshoot search"): the ball left the picture while it was still far away, e.g. it rolled out
    // faster than we turned. Keep turning the way it left, so it comes back into view.
    static final double LOST_SECONDS = 1.5;            // give up after this long without seeing the ball
    static final double LOST_MAX_TURN_DEG = 120;       // ...or after turning this far
    static final double LOST_TURN_POWER = 0.15;        // slow, so the picture isn't blurry
    static final double LOST_EDGE_PX = 40;             // vanished closer than this to the center = don't turn, just wait

    // Search (HOME with no ball in view): turn back and forth until a ball is seen.
    static final double SEARCH_TURN_POWER = 0.25;      // slow, so the camera picture isn't blurry
    static final int SEARCH_DIRECTION = 1;             // the robot spins in full circles: +1 = clockwise, -1 = counterclockwise

    // ---------------------------------------------------------------- AprilTag aim (camera UP + HOME)
    // The BioBuzz field has four groups of 4 AprilTags (numbers from the SDK's AprilTagGameDatabase, SDK 12.0.0):
    //   30-33 = RED SCORING, 34-37 = RED AUDIENCE, 38-41 = BLUE AUDIENCE, 42-45 = BLUE SCORING.
    // With the camera UP, HOME turns the robot until the best group in view is in the middle of the picture
    // (best = the closest group). It only TURNS, it never drives toward the tags. The left stick
    // still drives (field-centric) while it aims; using the right stick (turning) or HOME again stops it.
    // No tag in view: the robot doesn't turn by itself (heading hold keeps it still) and waits for a tag.
    // The turning uses the ball grab's aim settings (AIM_KP, AIM_TOLERANCE_PX, AIM_MIN_POWER, MAX_AIM_TURN_POWER).
    static final int TAG_FIRST_ID = 30;
    static final String[] TAG_GROUP_NAMES = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
    // Which groups the robot may aim at (same order as the names above). E.g. only our scoring tags when we are
    // red: {true, false, false, false}.
    static final boolean[] TAG_AIM_GROUP_ON = {true, true, true, true};
    // 1 = finds smaller / farther tags (our picture is only 320x240), 2 or 3 = faster but shorter range.
    static final float TAG_DECIMATION = 1;
    // The SDK reports each group of 4 tags as ONE "cluster" (the whole basket), with its distance and angles worked out
    // from every tag of the group it sees. Those numbers are shown in the telemetry ("tag RED SCORING: ...").
    // For that the SDK needs to know our webcam's lens. We don't have a measured calibration for 320x240, so these are
    // estimates (a typical webcam). Distances may be off by some %, but they are always off the SAME way, so a number
    // we read off the telemetry today can be used as a target later. If you change these, read the target numbers again.
    static final double TAG_LENS_FX = 290;   // focal length in pixels (bigger = the SDK thinks things are farther away)
    static final double TAG_LENS_FY = 290;
    static final double TAG_LENS_CX = CAMERA_WIDTH / 2.0;    // middle of the picture
    static final double TAG_LENS_CY = CAMERA_HEIGHT / 2.0;

    // ---------------------------------------------------------------- odometry: goBILDA Pinpoint (2026-12-07)
    // The Pinpoint odometry computer is on the Expansion Hub, I2C bus 1. DS config: Expansion Hub > I2C Bus 1 >
    // "goBILDA® Pinpoint Odometry Computer", name "pinpoint". It lies flat. Both odometry pods plug into it
    // (X pod = measures forward, into its X port; Y pod = measures sideways, into its Y port).
    // It reports X (forward) and Y (left) from where the robot was at INIT, and its own heading (+ = counterclockwise).
    static final String PINPOINT_NAME = "pinpoint";
    // Pod offsets from the turning center, from the CAD top view "odometria_felulnezet_v10" (turning center
    // X 348.95 / Y -13.7 mm in that drawing):
    //   X pod (forward) wheel at X 292 = 56.95 mm to the RIGHT of the center -> -56.95 (left would be +)
    //   Y pod (sideways) wheel at Y -94.5 = 80.8 mm BEHIND the center      -> -80.8  (forward would be +)
    static final double PINPOINT_X_POD_OFFSET_MM = -56.95;
    static final double PINPOINT_Y_POD_OFFSET_MM = -80.8;
    // Encoder counts per mm of wheel travel. Our pods are goBILDA 4-Bar odometry pods (32 mm wheel, 2026-12-08):
    // goBILDA's number is 19.89436789 (was 51.33, a wrong REV Through Bore guess). Same as pedro/Constants.TICKS_PER_MM.
    static final double PINPOINT_TICKS_PER_MM = org.firstinspires.ftc.teamcode.pedro.Constants.TICKS_PER_MM;
    // Push the robot forward: X must go UP. Push it to the left: Y must go UP. If one goes down, flip it here.
    static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;   // Y read backwards with FORWARD (2026-12-07)

    // ---------------------------------------------------------------- GO_HOME (TEMPORARY, 2026-12-07): SQUARE
    // SQUARE = the robot drives back by itself to where it was at INIT ("home": X 0, Y 0, facing the INIT way),
    // using the Pinpoint position. SQUARE again or touching a stick stops it. Simple and slow on purpose (no Pedro yet).
    static final double HOME_MAX_POWER = 0.5;        // top drive power on the way home
    static final double HOME_MIN_POWER = 0.12;       // least drive power (less = the robot doesn't move at all)
    static final double HOME_SLOW_DOWN_CM = 40;      // starts slowing down this close to home
    static final double HOME_TURN_KP = 0.015;        // turn power per degree of heading error
    static final double HOME_MAX_TURN_POWER = 0.4;
    static final double HOME_MIN_TURN_POWER = 0.08;  // least turn power (less = the robot doesn't turn at all)
    static final double HOME_DONE_CM = 2.0;          // arrived when closer than this...
    static final double HOME_DONE_DEG = 2.0;         // ...and facing within this many degrees

    enum IntakeState {
        OFF,
        COLLECTING,   // m0 (1st stage only) pulling in
        SHOOTING      // m0 + m3 + m1 (all three stages) feeding the shooter
    }

    enum HitState {
        IDLE,       // not doing anything, the driver drives
        SEARCH,     // turning back and forth looking for a ball
        APPROACH,   // steering toward the ball
        LOST,       // the ball left the picture while far away: turning to find it again
        PUSH        // close: driving straight through the ball
    }

    // These live outside runOpMode so aimTurn() can use them.
    PIDController aimPid = new PIDController(AIM_KP, AIM_KI, AIM_KD, AIM_I_ZONE_PX);
    int loopCount = 0;
    int lastAimLoop = -10;
    // What the camera saw this loop, for the telemetry (set by findTarget).
    int rawBlobCount = 0;
    double rawBiggestArea = 0;
    double rawBiggestCircularity = 0;
    // Distance / angles of every AprilTag group the camera sees this loop (set by findTagTarget).
    List<String> tagReadouts = new ArrayList<>();

    @Override
    public void runOpMode() {
        // Read all hub values (encoders, velocities) in one go per loop: faster loops.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // ---- drive motors
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft   = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight  = hardwareMap.get(DcMotor.class, "mec3");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---- intake motors
        DcMotor intake = hardwareMap.get(DcMotor.class, "m0");    // 1st stage, main intake
        DcMotor intake2 = hardwareMap.get(DcMotor.class, "m3");   // 2nd stage (new, Expansion Hub port 1)
        DcMotor intake3 = hardwareMap.get(DcMotor.class, "m1");   // 3rd stage (the old second wheel)
        intake.setDirection(M0_DIRECTION);
        intake2.setDirection(M3_DIRECTION);
        intake3.setDirection(M1_DIRECTION);
        // m3 and m1 sit on the same ports as the odometry pods' encoders: plain power only, never use or reset
        // the encoder (that would read or zero the pods). RUN_WITHOUT_ENCODER does not reset the count.
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ---- shooter motors
        // A list, so a second shooter motor could be added back later with one more entry.
        DcMotorEx[] shooters = {hardwareMap.get(DcMotorEx.class, "m2")};
        String[] shooterNames = {"m2"};
        shooters[0].setDirection(M2_DIRECTION);
        double shooterTicksPerRev = MOTOR_ENCODER_TICKS_PER_REV * SHOOTER_GEAR_RATIO;   // per wheel turn
        double shooterTargetRpm = SHOOTER_RPM;   // the bumpers could change it while driving (RPM_ADJUST, commented out)
        double shooterTargetTps = shooterTargetRpm / 60.0 * shooterTicksPerRev;         // ticks per second
        // F = how much "push" a given speed needs by itself, so the controller only has to fix the small difference.
        double shooterF = 32767.0 / (MOTOR_MAX_RPM / 60.0 * MOTOR_ENCODER_TICKS_PER_REV);
        boolean[] shooterNoEncoder = new boolean[shooters.length];   // all false at the start
        for (DcMotorEx shooter : shooters) {
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, shooterF);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // ---- ball arm servos (they get no position until START)
        Servo armL = hardwareMap.get(Servo.class, ARM_SL_NAME);
        Servo armR = hardwareMap.get(Servo.class, ARM_SR_NAME);
        armL.setDirection(ARM_SL_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        armR.setDirection(ARM_SR_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // ---- camera pitch servos (they get no position until START)
        Servo cameraL = hardwareMap.get(Servo.class, CAMERA_S2L_NAME);
        Servo cameraR = hardwareMap.get(Servo.class, CAMERA_S2R_NAME);
        cameraL.setDirection(CAMERA_S2L_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        cameraR.setDirection(CAMERA_S2R_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // ---- IMU
        IMU imu = hardwareMap.get(IMU.class, "imu");
        boolean imuOk = imu.initialize(new IMU.Parameters(
                new Rev9AxisImuOrientationOnRobot(LOGO_DIRECTION, I2C_PORT_DIRECTION)));
        imu.resetYaw();

        // ---- odometry computer (goBILDA Pinpoint). tryGet: if it is missing from the DS config, Main still runs
        // (no position then, telemetry says so) instead of crashing.
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, PINPOINT_NAME);
        if (pinpoint != null) {
            // Full reset to 0 (2026-12-07, see PinpointReset): the robot must stand still.
            PinpointReset.resetToZero(this, pinpoint, PINPOINT_X_POD_OFFSET_MM, PINPOINT_Y_POD_OFFSET_MM,
                    PINPOINT_TICKS_PER_MM, PINPOINT_X_DIRECTION, PINPOINT_Y_DIRECTION);
        }

        // ---- camera
        ColorBlobLocatorProcessor ballLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(BALL_COLOR)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setDrawContours(true)                 // outline matching color areas on the camera stream
                .setBoxFitColor(0)                     // no rectangles
                .setCircleFitColor(Color.rgb(255, 0, 0))   // red circle around each ball
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
        // Measures the color in the white box in the middle of the stream (for tuning BALL_COLOR).
        ColorSampler colorProbe = new ColorSampler();
        WhiteBalanceProcessor colorFix = new WhiteBalanceProcessor();
        colorFix.setEnabled(true);   // always on
        colorFix.setIgnoreColorfulPixels(true);
        colorFix.setStrength(WHITE_BALANCE_STRENGTH);
        colorFix.setMaxGain(WHITE_BALANCE_MAX_GAIN);
        // AprilTag finder (camera UP): the aim and the distance / angle readout. The BioBuzz library groups the tags
        // into 4 clusters (one per basket / wall), and the SDK reports each cluster with its distance and angles.
        AprilTagProcessor tagFinder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setLensIntrinsics(TAG_LENS_FX, TAG_LENS_FY, TAG_LENS_CX, TAG_LENS_CY)   // estimates, see TAG_LENS_FX
                .setDrawTagOutline(true)   // outline + number on each tag in the camera stream
                .setDrawTagID(true)
                .setDrawAxes(false)
                .setSuppressCalibrationWarnings(true)
                .build();
        tagFinder.setDecimation(TAG_DECIMATION);
        VisionPortal visionPortal = new VisionPortal.Builder()
                // The color fix must come first: processors run in this order on the same picture.
                .addProcessors(colorFix, colorProbe, ballLocator, tagFinder)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                // Our webcam only offers 320x240 in MJPEG, not in the default YUY2 format.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .build();
        // Camera DOWN looks for balls, camera UP for AprilTags (setCamera switches them). Starts DOWN.
        visionPortal.setProcessorEnabled(tagFinder, false);

        // ---- state
        PIDController pushPid = new PIDController(PUSH_HEADING_KP, PUSH_HEADING_KI, PUSH_HEADING_KD, PUSH_HEADING_I_ZONE_DEG);
        boolean holding = false;     // heading hold is active
        double holdHeadingDeg = 0;   // the heading heading hold keeps

        boolean pointTurnMode = POINT_TURN_AT_START;   // TRIANGLE: false = NORMAL turning, true = POINT turning
        boolean pointTurning = false;                  // POINT mode is turning the robot to pointTargetDeg right now
        double pointTargetDeg = 0;                     // the direction the right stick chose
        PIDController pointPid = new PIDController(POINT_KP, POINT_KI, POINT_KD, POINT_I_ZONE_DEG);

        boolean armDown = false;   // CROSS switches the ball arm between UP and DOWN
        boolean cameraUp = false;  // CIRCLE switches the camera between DOWN and UP
        boolean tagAim = false;    // AprilTag aim is on (camera UP + HOME)
        String tagNote = "";
        boolean goingHome = false; // GO_HOME (temporary): SQUARE drives back to the INIT spot
        String homeNote = "";

        IntakeState intakeState = IntakeState.OFF;

        HitState hitState = HitState.IDLE;
        String hitNote = "";
        ElapsedTime ballLostTimer = new ElapsedTime();   // time since the ball was last seen
        double lastBallDistanceCm = 0;
        double lastBallErrorPx = 0;      // where the ball was in the picture when last seen
        double lastSeenHeadingDeg = 0;   // robot heading when the ball was last seen
        ElapsedTime pushTimer = new ElapsedTime();
        double pushHeadingDeg = 0;
        ElapsedTime seenTimer = new ElapsedTime();   // how long the ball has been in view without a gap
        int hitsDone = 0;


        // INIT loop instead of a plain waitForStart(), so the camera numbers update live while you look at the stream.
        // Nothing moves here.
        while (opModeInInit()) {
            telemetry.addLine(CODE_VERSION);
            telemetry.addData("IMU initialized", imuOk);
            telemetry.addLine("Left stick = drive / strafe, right stick = turn (field-centric + heading hold)");
            telemetry.addLine("TRIANGLE = turning mode: NORMAL (right stick left / right) or POINT (robot faces where the right stick points)."
                    + " Starts in " + (POINT_TURN_AT_START ? "POINT" : "NORMAL"));
            telemetry.addLine("OPTIONS = reset heading (point the robot away from you first)");
            telemetry.addLine("CROSS = ball arm UP / DOWN (it goes UP at START)");
            telemetry.addLine("CIRCLE = camera DOWN / UP (it goes DOWN at START)");
            telemetry.addLine("HOME (PS), camera DOWN = search for yellow balls, hit them one after another / HOME again = stop. Moving a stick cancels it");
            telemetry.addLine("HOME (PS), camera UP = AprilTag aim: turns to face the tags, never drives to them / HOME again or right stick = stop");
            telemetry.addLine("DPAD DOWN = intake on / off.  DPAD UP = shooting sequence start / end");
            telemetry.addLine("Shooter m2 starts at "
                    + (SHOOTER_FULL_POWER ? "FULL POWER" : (int) SHOOTER_RPM + " rpm") + " when you press START"
                    // + (RPM_ADJUST_ENABLED && !SHOOTER_FULL_POWER ? ". LEFT / RIGHT BUMPER = shooter -/+ " + (int) RPM_ADJUST_STEP + " rpm" : "")   // RPM_ADJUST
                    );
            telemetry.addLine("SQUARE = drive back home (where the robot is now) by odometry / SQUARE again or a stick = stop");
            telemetry.addLine("Camera stream: DS menu (3 dots) > Camera Stream, during INIT (tap the picture to refresh)");
            telemetry.addLine();
            // The odometry already works now: push the robot by hand to check the directions.
            if (pinpoint != null) {
                pinpoint.update();
            }
            addOdometryTelemetry(pinpoint);
            Target initTarget = findTarget(ballLocator);
            telemetry.addData("camera sees", String.format("%d yellow blob(s), biggest %.0f px, roundness %.2f -> %s",
                    rawBlobCount, rawBiggestArea, rawBiggestCircularity,
                    initTarget == null ? "no ball" : initTarget.count + " ball(s) in the best group"));
            addColorProbeTelemetry(colorProbe);
            telemetry.update();
            sleep(50);
        }
        ElapsedTime shooterTimer = new ElapsedTime();
        for (DcMotorEx shooter : shooters) {
            if (SHOOTER_FULL_POWER) {
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // no speed control, just full power
                shooter.setPower(1.0);
            } else {
                shooter.setVelocity(shooterTargetTps);   // the hub keeps this speed from now on
            }
        }
        setArm(armL, armR, false);           // ball arm UP
        setCamera(cameraL, cameraR, false);  // camera DOWN

        while (opModeIsActive()) {
            loopCount++;

            boolean homePressed = gamepad1.psWasPressed();   // HOME / PS button. Read each button once per loop
            boolean downTapped = gamepad1.dpadDownWasPressed();
            boolean upTapped = gamepad1.dpadUpWasPressed();
            boolean trianglePressed = gamepad1.triangleWasPressed();
            boolean crossPressed = gamepad1.crossWasPressed();
            boolean circlePressed = gamepad1.circleWasPressed();
            // boolean leftBumperPressed = gamepad1.leftBumperWasPressed();    // RPM_ADJUST (temporary): shooter - 50 rpm
            // boolean rightBumperPressed = gamepad1.rightBumperWasPressed();  // RPM_ADJUST (temporary): shooter + 50 rpm
            boolean squarePressed = gamepad1.squareWasPressed();   // GO_HOME (temporary): drive back to the INIT spot

            if (gamepad1.options) {
                imu.resetYaw();
                holding = false;        // the old held heading means nothing after a reset
                pointTurning = false;   // ...and neither does an old POINT direction
            }

            // ------------------------------------------------ turning mode (TRIANGLE)
            if (trianglePressed) {
                pointTurnMode = !pointTurnMode;
                pointTurning = false;
                gamepad1.rumble(pointTurnMode ? 300 : 1000);   // short buzz = POINT, long buzz = NORMAL
            }

            // ------------------------------------------------ ball arm (CROSS)
            if (crossPressed) {
                armDown = !armDown;
                setArm(armL, armR, armDown);
            }

            // ------------------------------------------------ camera pitch (CIRCLE)
            if (circlePressed) {
                cameraUp = !cameraUp;
                setCamera(cameraL, cameraR, cameraUp);
                // Up = look for AprilTags, down = only balls. A tilted camera can't do the other job,
                // so whatever was running automatically stops.
                visionPortal.setProcessorEnabled(tagFinder, cameraUp);
                if (hitState != HitState.IDLE) {
                    hitState = HitState.IDLE;
                    hitNote = "stopped (camera moved)";
                }
                if (tagAim) {
                    tagAim = false;
                    tagNote = "stopped (camera moved)";
                }
            }

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double headingDeg = Math.toDegrees(heading);
            double turnRateDeg = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

            // ------------------------------------------------ odometry (Pinpoint): where the robot is
            // X = forward, Y = left, measured from the INIT spot; heading + = counterclockwise (its own gyro).
            boolean odometryOk = false;
            double odoXCm = 0;
            double odoYCm = 0;
            double odoHeadingDeg = 0;
            if (pinpoint != null) {
                pinpoint.update();
                odometryOk = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
                Pose2D pose = pinpoint.getPosition();
                odoXCm = pose.getX(DistanceUnit.CM);
                odoYCm = pose.getY(DistanceUnit.CM);
                odoHeadingDeg = pose.getHeading(AngleUnit.DEGREES);
            }

            // ------------------------------------------------ intake / shooting sequence
            if (upTapped) {
                if (intakeState == IntakeState.SHOOTING) {
                    intakeState = IntakeState.OFF;          // shooting sequence over
                } else {
                    intakeState = IntakeState.SHOOTING;     // (also works while collecting: switches over)
                }
            } else if (downTapped) {
                if (intakeState == IntakeState.COLLECTING) {
                    intakeState = IntakeState.OFF;
                } else if (intakeState == IntakeState.OFF) {
                    intakeState = IntakeState.COLLECTING;
                }
                // While shooting, DPAD DOWN does nothing: end the sequence with DPAD UP first.
            }

            double m0Power = 0;   // 1st stage
            double m3Power = 0;   // 2nd stage
            double m1Power = 0;   // 3rd stage
            // The ball grab (HOME) runs the pickup by itself the whole time it is active, unless we are shooting.
            // When the grab ends, the intake goes back to what DPAD DOWN had set.
            boolean grabIntake = AUTO_INTAKE_DURING_GRAB && hitState != HitState.IDLE;
            if (intakeState == IntakeState.COLLECTING || (grabIntake && intakeState == IntakeState.OFF)) {
                m0Power = INTAKE_POWER;     // pickup: only the 1st stage, the 2nd and 3rd stay still
            } else if (intakeState == IntakeState.SHOOTING) {
                m0Power = M0_SHOOT_POWER;   // shooting: all three stages
                m3Power = M3_SHOOT_POWER;
                m1Power = M1_SHOOT_POWER;
            }
            intake.setPower(m0Power);
            intake2.setPower(m3Power);
            intake3.setPower(m1Power);

            // ------------------------------------------------ shooter wheels
            // RPM_ADJUST (temporary, commented out 2026-12-07): the bumpers change the target speed by RPM_ADJUST_STEP.
            // if (RPM_ADJUST_ENABLED && !SHOOTER_FULL_POWER) {                                          // RPM_ADJUST
            //     double newRpm = shooterTargetRpm;                                                       // RPM_ADJUST
            //     if (rightBumperPressed) newRpm += RPM_ADJUST_STEP;                                      // RPM_ADJUST
            //     if (leftBumperPressed) newRpm -= RPM_ADJUST_STEP;                                       // RPM_ADJUST
            //     newRpm = Range.clip(newRpm, RPM_ADJUST_MIN, RPM_ADJUST_MAX);                            // RPM_ADJUST
            //     if (newRpm != shooterTargetRpm) {                                                       // RPM_ADJUST
            //         shooterTargetRpm = newRpm;                                                          // RPM_ADJUST
            //         shooterTargetTps = shooterTargetRpm / 60.0 * shooterTicksPerRev;                    // RPM_ADJUST
            //         for (int i = 0; i < shooters.length; i++) {                                         // RPM_ADJUST
            //             if (shooterNoEncoder[i]) {   // no encoder: plain power for the new speed         // RPM_ADJUST
            //                 double maxTps = MOTOR_MAX_RPM / 60.0 * MOTOR_ENCODER_TICKS_PER_REV;         // RPM_ADJUST
            //                 shooters[i].setPower(Range.clip(shooterTargetTps / maxTps, 0, 1));          // RPM_ADJUST
            //             } else {                                                                        // RPM_ADJUST
            //                 shooters[i].setVelocity(shooterTargetTps);                                  // RPM_ADJUST
            //             }                                                                               // RPM_ADJUST
            //         }                                                                                   // RPM_ADJUST
            //     } else if (rightBumperPressed || leftBumperPressed) {                                   // RPM_ADJUST
            //         gamepad1.rumble(200);   // already at the lowest / highest allowed speed            // RPM_ADJUST
            //     }                                                                                       // RPM_ADJUST
            // }                                                                                           // RPM_ADJUST
            double[] shooterRpm = new double[shooters.length];
            boolean shooterAtSpeed = true;
            for (int i = 0; i < shooters.length; i++) {
                double tps = shooters[i].getVelocity();
                shooterRpm[i] = tps / shooterTicksPerRev * 60.0;
                if (!SHOOTER_FULL_POWER && !shooterNoEncoder[i] && shooterTimer.seconds() > SHOOTER_ENCODER_CHECK_SECONDS
                        && Math.abs(tps) < 0.1 * shooterTargetTps) {
                    // No speed reading: no encoder. Run on plain power instead of letting the controller floor it.
                    shooterNoEncoder[i] = true;
                    shooters[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    double maxTps = MOTOR_MAX_RPM / 60.0 * MOTOR_ENCODER_TICKS_PER_REV;
                    shooters[i].setPower(Range.clip(shooterTargetTps / maxTps, 0, 1));
                }
                if (shooterNoEncoder[i]
                        || Math.abs(shooterRpm[i] - shooterTargetRpm) > SHOOTER_READY_TOLERANCE * shooterTargetRpm) {
                    shooterAtSpeed = false;
                }
            }

            // ------------------------------------------------ ball detection: the biggest (= closest) round blob
            Target target = findTarget(ballLocator);
            if (target == null) {
                seenTimer.reset();   // the ball must be in view without a gap to count as "seen"
            }

            double rightX = gamepad1.right_stick_x;
            double rightY = -gamepad1.right_stick_y;   // the gamepad says "up" is negative, so flip it: up = +
            // NORMAL mode: the driver turns with the right stick's left / right.
            boolean driverTurning = !pointTurnMode && Math.abs(rightX) > 0.1;
            // POINT mode: the right stick is pushed far enough to choose a direction.
            boolean driverPointing = pointTurnMode && Math.hypot(rightX, rightY) > POINT_STICK_MIN;
            boolean driverUsingSticks = driverTurning || driverPointing
                    || Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.1;

            // Aim at the middle of the chosen group; the distance is the one of the nearest ball in it.
            double aimErrorPx = target == null ? 0 : target.aimX - CAMERA_WIDTH / 2.0;
            double distanceCm = target == null ? 0 : target.closest.distanceCm();
            boolean tooCloseToMeasure = target != null && target.closest.touchesTopOrBottom();
            // 1 when the ball is centered, 0 at the picture's edge. Used to slow down until the robot faces the ball.
            double centeredFactor = Math.max(0, 1 - Math.abs(aimErrorPx) / (CAMERA_WIDTH / 2.0));

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double turn = pointTurnMode ? 0 : rightX;   // POINT mode works out its turn power further down
            double driveHeading = heading;   // field-centric while the driver is in control
            boolean autoTurning = false;     // the ball grab decides the turn power this loop

            // ------------------------------------------------ ball grab (HOME)
            if (driverUsingSticks && hitState != HitState.IDLE) {
                hitState = HitState.IDLE;   // touching the sticks cancels the automatic driving
                hitNote = "cancelled by driver";
            }
            if (homePressed) {
                if (hitState != HitState.IDLE) {
                    hitState = HitState.IDLE;
                    hitNote = "stopped";
                } else if (tagAim) {
                    tagAim = false;
                    tagNote = "stopped";
                } else if (cameraUp) {
                    // Camera UP: HOME = AprilTag aim (the AprilTag aim block below).
                    if (!driverTurning && !driverPointing) {
                        tagAim = true;
                        tagNote = "";
                    }
                } else if (!driverUsingSticks) {
                    hitState = HitState.SEARCH;   // goes straight to the ball if one is already in view
                    hitNote = "";
                }
            }

            // ------------------------------------------------ AprilTag aim (camera UP + HOME)
            // Only turns the robot toward the tags; the left stick still drives (x, y stay the driver's).
            TagTarget tagTarget = cameraUp ? findTagTarget(tagFinder) : null;
            if (tagAim && (driverTurning || driverPointing)) {
                tagAim = false;   // the driver turns by hand: hand the turning back
                tagNote = "cancelled by driver";
            }
            if (tagAim) {
                pointTurning = false;   // forget an old POINT direction, so the robot doesn't swing back to it later
                if (tagTarget != null) {
                    turn = aimTurn(tagTarget.aimX - CAMERA_WIDTH / 2.0);   // aims at the middle of the whole group
                    autoTurning = true;   // heading hold stays out of the way while aiming
                }
                // No tag in view: no turn here, heading hold keeps the robot still until a tag shows up.
            }

            if (hitState != HitState.IDLE) {
                // Everything below drives in the robot's own frame (where the camera looks) and starts from "stand still".
                driveHeading = 0;
                x = 0;
                y = 0;
                turn = 0;
                // Forget the old POINT direction, so the robot doesn't swing back to it when the ball grab ends.
                pointTurning = false;

                if (hitState == HitState.LOST && target != null) {
                    hitState = HitState.APPROACH;   // found it again
                    ballLostTimer.reset();
                }
                // While searching, a ball must stay in view for LOCK_CONFIRM_SECONDS (robot standing still)
                // before the robot locks onto it. One flickering blob must not send the robot off.
                boolean confirming = false;
                if (hitState == HitState.SEARCH && target != null) {
                    if (seenTimer.seconds() >= LOCK_CONFIRM_SECONDS) {
                        hitState = HitState.APPROACH;
                        ballLostTimer.reset();
                    } else {
                        confirming = true;
                    }
                }

                if (hitState == HitState.APPROACH) {
                    boolean startPush = false;
                    if (target != null) {
                        ballLostTimer.reset();
                        lastBallDistanceCm = distanceCm;
                        lastBallErrorPx = aimErrorPx;
                        lastSeenHeadingDeg = headingDeg;
                        if (tooCloseToMeasure || distanceCm < HIT_PUSH_START_CM) {
                            startPush = true;
                        } else {
                            turn = aimTurn(aimErrorPx);
                            y = HIT_APPROACH_POWER * centeredFactor;
                        }
                    } else if (ballLostTimer.seconds() < HIT_LOST_GRACE_SECONDS) {
                        y = HIT_APPROACH_POWER;   // the ball flickered out of view, keep going straight
                    } else if (lastBallDistanceCm < HIT_LOST_NEAR_CM) {
                        startPush = true;         // it was close, so it is probably just below the camera now
                    } else {
                        hitState = HitState.LOST; // it was far: go looking for it
                    }
                    if (startPush) {
                        hitState = HitState.PUSH;
                        pushHeadingDeg = headingDeg;
                        pushTimer.reset();
                        pushPid.reset();
                    }
                }

                if (hitState == HitState.PUSH) {
                    if (pushTimer.seconds() >= HIT_PUSH_SECONDS) {
                        hitsDone++;
                        hitNote = "ball hit";
                        if (SEARCH_AGAIN_AFTER_HIT) {
                            hitState = HitState.SEARCH;   // look for the next ball
                        } else {
                            hitState = HitState.IDLE;
                        }
                    } else {
                        // Drive straight, holding the heading the push started with.
                        y = HIT_PUSH_POWER;
                        double pushErrorDeg = AngleUnit.normalizeDegrees(pushHeadingDeg - headingDeg);
                        turn = Range.clip(-pushPid.update(pushErrorDeg), -MAX_PUSH_TURN_POWER, MAX_PUSH_TURN_POWER);
                    }
                }

                if (hitState == HitState.LOST) {
                    double turnedDeg = Math.abs(AngleUnit.normalizeDegrees(headingDeg - lastSeenHeadingDeg));
                    if (ballLostTimer.seconds() > LOST_SECONDS || turnedDeg > LOST_MAX_TURN_DEG) {
                        hitNote = "lost the ball";
                        if (SEARCH_AGAIN_AFTER_HIT) {
                            hitState = HitState.SEARCH;
                        } else {
                            hitState = HitState.IDLE;
                        }
                    } else {
                        // Ball left on the right (+ error) -> clockwise (+ turn). Near the center -> just wait,
                        // it probably flickered out or rolled under the camera.
                        turn = Math.abs(lastBallErrorPx) < LOST_EDGE_PX
                                ? 0 : Math.signum(lastBallErrorPx) * LOST_TURN_POWER;
                    }
                }

                if (hitState == HitState.SEARCH) {
                    // Spin around and around (full circles) until a ball is seen.
                    // Something is in view but not confirmed yet: stand still and look at it.
                    turn = confirming ? 0 : SEARCH_DIRECTION * SEARCH_TURN_POWER;
                }

                // IDLE (the ball grab just ended) stands still, so heading hold may keep the robot pointing the same way.
                autoTurning = hitState != HitState.IDLE;
            }

            // ------------------------------------------------ GO_HOME (temporary): SQUARE drives back to the INIT spot
            if (squarePressed) {
                if (goingHome) {
                    goingHome = false;
                    homeNote = "stopped";
                } else if (!odometryOk) {
                    homeNote = "can't: odometry not ready";
                    gamepad1.rumble(1000);
                } else {
                    goingHome = true;
                    homeNote = "";
                    hitState = HitState.IDLE;   // only one automatic job at a time
                    tagAim = false;
                }
            }
            if (goingHome && (driverUsingSticks || !odometryOk || hitState != HitState.IDLE || tagAim)) {
                goingHome = false;
                homeNote = driverUsingSticks ? "cancelled by driver" : !odometryOk ? "stopped: odometry lost" : "stopped (HOME)";
            }
            if (goingHome) {
                // How far home is, in the INIT frame (X forward, Y left), and how much to turn back to the INIT heading.
                double toHomeX = -odoXCm;
                double toHomeY = -odoYCm;
                double homeDistCm = Math.hypot(toHomeX, toHomeY);
                double homeTurnErrDeg = AngleUnit.normalizeDegrees(0 - odoHeadingDeg);
                driveHeading = 0;   // x / y below are in the robot's own frame
                x = 0;
                y = 0;
                turn = 0;
                pointTurning = false;
                if (homeDistCm < HOME_DONE_CM && Math.abs(homeTurnErrDeg) < HOME_DONE_DEG) {
                    goingHome = false;
                    homeNote = "arrived home";
                    gamepad1.rumble(300);
                } else {
                    if (homeDistCm >= HOME_DONE_CM) {
                        // Turn the "toward home" arrow from the INIT frame into the robot's frame (it may be turned).
                        double h = Math.toRadians(odoHeadingDeg);
                        double forward = toHomeX * Math.cos(h) + toHomeY * Math.sin(h);
                        double left = -toHomeX * Math.sin(h) + toHomeY * Math.cos(h);
                        // Full speed far away, slower within HOME_SLOW_DOWN_CM, never below HOME_MIN_POWER.
                        double p = Range.clip(HOME_MAX_POWER * homeDistCm / HOME_SLOW_DOWN_CM, HOME_MIN_POWER, HOME_MAX_POWER);
                        y = p * forward / homeDistCm;
                        x = -p * left / homeDistCm;   // the drive's x is + = right
                    }
                    if (Math.abs(homeTurnErrDeg) >= HOME_DONE_DEG) {
                        // + turn spins clockwise, but + heading error means "turn counterclockwise": flip the sign.
                        double turnPower = Range.clip(HOME_TURN_KP * Math.abs(homeTurnErrDeg), HOME_MIN_TURN_POWER, HOME_MAX_TURN_POWER);
                        turn = -Math.signum(homeTurnErrDeg) * turnPower;
                    }
                }
                autoTurning = goingHome;   // heading hold stays out of the way while driving home
            }

            // ------------------------------------------------ POINT turning (TRIANGLE switches it on / off)
            // The robot turns to face the way the right stick points. The direction is measured like the drive's:
            // 0 deg = away from the driver (set by OPTIONS), + = counterclockwise.
            if (pointTurnMode && !autoTurning) {
                if (driverPointing) {
                    // atan2 gives the stick's angle with right = 0 deg and up = 90 deg (counterclockwise).
                    // Subtract 90 so that up = 0 deg = away from the driver, right = -90, left = +90, down = 180.
                    pointTargetDeg = AngleUnit.normalizeDegrees(Math.toDegrees(Math.atan2(rightY, rightX)) - 90);
                    if (!pointTurning) {
                        pointTurning = true;
                        pointPid.reset();   // start fresh, no old values from the last turn
                    }
                }
                if (pointTurning) {
                    // How far the robot still has to turn, the short way round (-180..180 deg, + = counterclockwise).
                    double pointErrorDeg = AngleUnit.normalizeDegrees(pointTargetDeg - headingDeg);
                    boolean arrived = Math.abs(pointErrorDeg) < POINT_TOLERANCE_DEG
                            && Math.abs(turnRateDeg) < POINT_SETTLED_DEG_PER_SEC;
                    if (!driverPointing && arrived) {
                        // Stick let go and the robot faces the chosen way: heading hold keeps exactly that direction.
                        pointTurning = false;
                        holding = true;
                        holdHeadingDeg = pointTargetDeg;
                    } else {
                        // Positive turn spins the robot clockwise, but the heading grows counterclockwise, so flip the sign.
                        turn = Range.clip(-pointPid.update(pointErrorDeg), -MAX_POINT_TURN_POWER, MAX_POINT_TURN_POWER);
                    }
                }
            }

            // ------------------------------------------------ heading hold
            // If nobody is turning the robot on purpose, keep it pointing the same way.
            if (driverTurning || autoTurning || pointTurning || !HEADING_HOLD_ENABLED) {
                holding = false;
            } else if (!holding && Math.abs(turnRateDeg) < HOLD_CAPTURE_DEG_PER_SEC) {
                // The robot has (almost) stopped turning: remember this heading and keep it.
                holding = true;
                holdHeadingDeg = headingDeg;
            }
            double holdErrorDeg = holding ? AngleUnit.normalizeDegrees(holdHeadingDeg - headingDeg) : 0;
            if (holding) {
                // Only the part of the error beyond the deadband counts, so the correction starts at 0 and grows smoothly.
                double beyondDeadbandDeg = Math.max(0, Math.abs(holdErrorDeg) - HOLD_DEADBAND_DEG);
                // Positive turn spins the robot clockwise, but heading grows counterclockwise, so flip the sign.
                // The rotation term works even inside the deadband: turning counterclockwise (+ rate) gets clockwise (+) power.
                turn = -Math.signum(holdErrorDeg) * HOLD_KP * beyondDeadbandDeg + HOLD_KD * turnRateDeg;
                turn = Range.clip(turn, -MAX_HOLD_TURN_POWER, MAX_HOLD_TURN_POWER);
            }

            // ------------------------------------------------ mecanum drive (sin/cos)
            double stickAngle = Math.atan2(y, x);
            // Field-centric = subtract the heading.
            double theta = stickAngle - driveHeading;
            double power = Math.hypot(x, y);

            double sin = Math.sin(theta - Math.PI / 4);
            double cos = Math.cos(theta - Math.PI / 4);
            double max = Math.max(Math.abs(sin), Math.abs(cos));

            double fl = power * cos / max + turn;
            double fr = power * sin / max - turn;
            double rl = power * sin / max + turn;
            double rr = power * cos / max - turn;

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

            // ------------------------------------------------ telemetry (short on purpose)
            String intakeText;
            if (intakeState == IntakeState.COLLECTING) {
                intakeText = "COLLECTING (DPAD DOWN = stop, DPAD UP = shoot)";
            } else if (intakeState == IntakeState.SHOOTING) {
                intakeText = "SHOOTING (DPAD UP = end)";
            } else if (grabIntake) {
                intakeText = "COLLECTING (on by itself during the ball grab)";
            } else {
                intakeText = "off (DPAD DOWN = collect, DPAD UP = shoot)";
            }
            telemetry.addLine(CODE_VERSION);
            telemetry.addData("intake", intakeText);

            StringBuilder shooterText = new StringBuilder();
            for (int i = 0; i < shooters.length; i++) {
                shooterText.append(String.format("%s %.0f rpm%s   ", shooterNames[i], shooterRpm[i],
                        shooterNoEncoder[i] ? " (NO ENCODER! plain power)" : ""));
            }
            if (SHOOTER_FULL_POWER) {
                shooterText.append("FULL POWER");
            } else {
                shooterText.append(String.format("target %.0f  %s", shooterTargetRpm, shooterAtSpeed ? "AT SPEED" : "spinning up / recovering"));
                // if (RPM_ADJUST_ENABLED) {                                                                                 // RPM_ADJUST
                //     shooterText.append("  (LB = -" + (int) RPM_ADJUST_STEP + ", RB = +" + (int) RPM_ADJUST_STEP + ")");   // RPM_ADJUST
                // }                                                                                                       // RPM_ADJUST
            }
            telemetry.addData("shooter", shooterText.toString());

            String ballText;
            switch (hitState) {
                case SEARCH:   ballText = (target != null ? "checking what it sees..." : "searching...")
                                       + " (HOME = stop)"; break;
                case APPROACH: ballText = target == null ? "driving at the ball (lost from view)"
                                       : String.format("driving at the ball ~%.0f cm", distanceCm); break;
                case LOST:     ballText = "ball lost, turning to find it again"; break;
                case PUSH:     ballText = "HITTING the ball"; break;
                default:       ballText = (hitNote.isEmpty() ? "ready" : hitNote) + " (HOME = go for the balls)"; break;
            }
            telemetry.addData("ball grab", ballText + "   hits so far: " + hitsDone);
            // What the camera sees. If the robot drives at nothing, look here: a huge "biggest" or many blobs
            // means the yellow range is catching more than the balls.
            telemetry.addData("camera sees", String.format("%d yellow blob(s), biggest %.0f px, roundness %.2f -> %s",
                    rawBlobCount, rawBiggestArea, rawBiggestCircularity,
                    target == null ? "no ball"
                            : String.format("%d ball(s) in the best group, nearest ~%.0f cm", target.count, distanceCm)));
            telemetry.addData("white balance", String.format("red x%.2f  green x%.2f  blue x%.2f  (measured on %.0f%% of the picture)",
                    colorFix.getRedGain(), colorFix.getGreenGain(), colorFix.getBlueGain(),
                    colorFix.getMeasuredShare() * 100));
            addColorProbeTelemetry(colorProbe);
            telemetry.addData("turning", pointTurnMode
                    ? "POINT: the robot faces where the right stick points (TRIANGLE = normal)"
                    : "NORMAL: right stick left / right (TRIANGLE = point mode)");
            String headingText = String.format("%.0f deg", headingDeg);
            if (pointTurning) {
                headingText += String.format(", turning to %.0f", pointTargetDeg);
            } else if (holding) {
                headingText += String.format(", holding %.0f", holdHeadingDeg);
            }
            telemetry.addData("heading", headingText);
            double armPos = armDown ? ARM_DOWN : ARM_UP;
            telemetry.addData("ball arm", String.format("%s (sR %.2f, sL %.2f) (CROSS = switch)",
                    armDown ? "DOWN" : "UP", armPos, armPos + ARM_SL_OFFSET));
            double cameraPos = cameraUp ? CAMERA_UP : CAMERA_DOWN;
            telemetry.addData("camera", String.format("%s (s2R %.2f, s2L %.2f) (CIRCLE = switch)",
                    cameraUp ? "UP" : "DOWN", cameraPos, cameraPos + CAMERA_S2L_OFFSET));
            String tagText;
            if (!cameraUp) {
                tagText = "camera DOWN (CIRCLE = camera UP, then HOME = aim)";
            } else if (tagAim) {
                tagText = tagTarget == null ? "ON, no tag in view, waiting (HOME = stop)"
                        : String.format("ON, aiming at %s, %.0f px off center (HOME = stop)",
                                tagTarget.groupName, tagTarget.aimX - CAMERA_WIDTH / 2.0);
            } else {
                tagText = (tagNote.isEmpty() ? "ready" : tagNote) + " (HOME = aim)";
            }
            telemetry.addData("AprilTag aim", tagText);
            if (cameraUp) {
                // One line per tag group in view: these are the numbers to write down at the best shooting spot.
                //   distance = from the camera to the middle of the group, along the floor
                //   bearing  = how far the group is from straight ahead (+ = to the LEFT, 0 = dead ahead)
                //   tag yaw  = how much the robot looks at the group from the side (0 = straight in front of it)
                if (tagReadouts.isEmpty()) {
                    telemetry.addData("tags seen", "none");
                }
                for (String line : tagReadouts) {
                    telemetry.addLine(line);
                }
            }
            addOdometryTelemetry(pinpoint);
            String homeText = goingHome
                    ? String.format("DRIVING HOME, %.0f cm to go (SQUARE = stop)", Math.hypot(odoXCm, odoYCm))
                    : (homeNote.isEmpty() ? "ready" : homeNote) + " (SQUARE = drive home)";
            telemetry.addData("go home", homeText);
            telemetry.update();
        }

        visionPortal.close();
    }

    // Moves both ball arm servos together: sR gets the position, sL the same + ARM_SL_OFFSET, so they stay in sync.
    private static void setArm(Servo armL, Servo armR, boolean down) {
        setServoPair(armL, armR, down ? ARM_DOWN : ARM_UP, ARM_SL_OFFSET);
    }

    // Moves both camera servos together: s2R gets the position, s2L the same + CAMERA_S2L_OFFSET.
    private static void setCamera(Servo cameraL, Servo cameraR, boolean up) {
        setServoPair(cameraL, cameraR, up ? CAMERA_UP : CAMERA_DOWN, CAMERA_S2L_OFFSET);
    }

    // Two servos on the same part: the right one gets pos, the left one pos + leftOffset (both kept inside 0..1).
    private static void setServoPair(Servo left, Servo right, double pos, double leftOffset) {
        right.setPosition(Range.clip(pos, 0.0, 1.0));
        left.setPosition(Range.clip(pos + leftOffset, 0.0, 1.0));
    }

    // Turn power that moves the ball to the picture's center.
    // The PID restarts fresh if it wasn't used in the previous loop, so old values don't carry over.
    double aimTurn(double aimErrorPx) {
        if (lastAimLoop != loopCount - 1) {
            aimPid.reset();
        }
        lastAimLoop = loopCount;
        if (Math.abs(aimErrorPx) < AIM_TOLERANCE_PX) {
            return 0;
        }
        // Ball right of center (+ error) needs a clockwise turn, which is + turn power, so no sign flip.
        double turn = aimPid.update(aimErrorPx) + Math.signum(aimErrorPx) * AIM_MIN_POWER;
        return Range.clip(turn, -MAX_AIM_TURN_POWER, MAX_AIM_TURN_POWER);
    }

    // The color in the white box in the middle of the stream, and whether it is inside BALL_COLOR.
    void addColorProbeTelemetry(ColorSampler probe) {
        boolean inside = probe.getY() >= BALL_MIN_Y && probe.getY() <= BALL_MAX_Y
                && probe.getCr() >= BALL_MIN_CR && probe.getCr() <= BALL_MAX_CR
                && probe.getCb() >= BALL_MIN_CB && probe.getCb() <= BALL_MAX_CB;
        telemetry.addData("color in the white box", String.format("Y %.0f  Cr %.0f  Cb %.0f  -> %s",
                probe.getY(), probe.getCr(), probe.getCb(), inside ? "BALL COLOR" : "not ball color"));
    }

    // Picks what to drive at: among all round blobs of the right color and a sensible size, the biggest GROUP of
    // balls (balls whose centers are within CLUSTER_DISTANCE_PX of each other; most ball area wins).
    // Returns null if there is no ball. Also fills the rawBlob* numbers for the telemetry.
    Target findTarget(ColorBlobLocatorProcessor locator) {
        List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>(locator.getBlobs());
        rawBlobCount = blobs.size();
        rawBiggestArea = 0;
        rawBiggestCircularity = 0;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (blob.getContourArea() > rawBiggestArea) {
                rawBiggestArea = blob.getContourArea();
                rawBiggestCircularity = blob.getCircularity();
            }
        }

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, BALL_MIN_AREA, BALL_MAX_AREA, blobs);
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, BALL_MIN_CIRCULARITY, 1, blobs);
        if (blobs.isEmpty()) {
            return null;
        }

        // For each ball: how much ball area sits around it (itself included)? The best ball marks the best group.
        ColorBlobLocatorProcessor.Blob bestCenter = null;
        double bestScore = -1;
        for (ColorBlobLocatorProcessor.Blob a : blobs) {
            double score = 0;
            for (ColorBlobLocatorProcessor.Blob b : blobs) {
                if (distancePx(a, b) <= CLUSTER_DISTANCE_PX) {
                    score += b.getContourArea();
                }
            }
            if (score > bestScore) {
                bestScore = score;
                bestCenter = a;
            }
        }

        // The group = every ball near that one. Aim at the group's middle (weighted by size), measure the nearest ball.
        Ball closest = null;
        double weightedX = 0;
        double totalArea = 0;
        int count = 0;
        for (ColorBlobLocatorProcessor.Blob b : blobs) {
            if (distancePx(bestCenter, b) <= CLUSTER_DISTANCE_PX) {
                count++;
                weightedX += b.getCircle().getX() * b.getContourArea();
                totalArea += b.getContourArea();
                if (closest == null || b.getContourArea() > closest.blob.getContourArea()) {
                    closest = new Ball(b);
                }
            }
        }
        return new Target(closest, weightedX / totalArea, count);
    }

    // Picks the AprilTag group to aim at: among the groups switched on in TAG_AIM_GROUP_ON, the closest one.
    // Returns null if no wanted group is in view. Also fills tagReadouts (distance / angles of every group in view)
    // for the telemetry.
    // Note (2026-12-07): with the BioBuzz library the SDK reports tags 30-45 ONLY as whole groups ("clusters",
    // AprilTagClusterDetection, one per basket / wall), never as single tags. The old code only looked at single
    // tags, so it could never see them. The group's numbers come from every tag of it in view, so they are steadier.
    TagTarget findTagTarget(AprilTagProcessor finder) {
        tagReadouts.clear();
        TagTarget best = null;
        double bestRange = 0;
        for (AprilTagDetection detection : finder.getDetections()) {
            String name;
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                name = cluster.metadata.name + " (" + cluster.percentClusterFound + "% of its tags)";
            } else if (detection instanceof AprilTagSingleDetection) {
                name = "tag " + ((AprilTagSingleDetection) detection).id;   // a tag that is not in a group
            } else {
                continue;
            }
            if (detection.ftcPose == null || detection.ftcPose.y <= 0) {
                tagReadouts.add(name + ": seen, but no distance (unknown tag size)");
                continue;
            }
            tagReadouts.add(String.format("%s: distance %.1f cm, bearing %.1f deg, tag yaw %.1f deg  (sideways %.1f, ahead %.1f cm)",
                    name, detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.yaw,
                    detection.ftcPose.x, detection.ftcPose.y));

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;   // only the field's tag groups can be aimed at
            }
            String groupName = ((AprilTagClusterDetection) detection).metadata.name;
            int group = -1;
            for (int g = 0; g < TAG_GROUP_NAMES.length; g++) {
                if (TAG_GROUP_NAMES[g].equals(groupName)) {
                    group = g;
                }
            }
            if (group < 0 || !TAG_AIM_GROUP_ON[group]) {
                continue;
            }
            if (best == null || detection.ftcPose.range < bestRange) {
                // Where the middle of the group is in the picture: x sideways / y ahead, times the lens focal length.
                double aimX = TAG_LENS_CX + TAG_LENS_FX * detection.ftcPose.x / detection.ftcPose.y;
                best = new TagTarget(groupName, aimX);
                bestRange = detection.ftcPose.range;
            }
        }
        return best;
    }

    // Odometry lines for the telemetry: position, heading, pod counts (for checking the directions), device status.
    void addOdometryTelemetry(GoBildaPinpointDriver pinpoint) {
        if (pinpoint == null) {
            telemetry.addData("odometry", "NOT FOUND: add \"" + PINPOINT_NAME
                    + "\" (goBILDA Pinpoint) to the DS config, Expansion Hub I2C bus 1");
            return;
        }
        Pose2D pose = pinpoint.getPosition();
        telemetry.addData("odometry", String.format("X %.1f cm (forward)  Y %.1f cm (left)  heading %.1f deg  [%s]",
                pose.getX(DistanceUnit.CM), pose.getY(DistanceUnit.CM), pose.getHeading(AngleUnit.DEGREES),
                pinpoint.getDeviceStatus()));
        telemetry.addData("odometry pods", String.format("X pod %d  Y pod %d (counts)", pinpoint.getEncoderX(), pinpoint.getEncoderY()));
    }

    // The AprilTag group the robot turns toward, and where its middle is in the picture (x, pixels).
    static class TagTarget {
        final String groupName;
        final double aimX;

        TagTarget(String groupName, double aimX) {
            this.groupName = groupName;
            this.aimX = aimX;
        }
    }

    static double distancePx(ColorBlobLocatorProcessor.Blob a, ColorBlobLocatorProcessor.Blob b) {
        return Math.hypot(a.getCircle().getX() - b.getCircle().getX(), a.getCircle().getY() - b.getCircle().getY());
    }

    // What the robot drives at: the nearest ball of the best group, where to aim (x in the picture), and how many balls are in the group.
    static class Target {
        final Ball closest;
        final double aimX;
        final int count;

        Target(Ball closest, double aimX, int count) {
            this.closest = closest;
            this.aimX = aimX;
            this.count = count;
        }
    }

    // A detected ball: the blob the color locator found.
    static class Ball {
        final ColorBlobLocatorProcessor.Blob blob;

        Ball(ColorBlobLocatorProcessor.Blob blob) {
            this.blob = blob;
        }

        Circle circle() {
            return blob.getCircle();
        }

        // Estimated distance from the camera lens, based on how big the ball looks (see CALIBRATION_*).
        double distanceCm() {
            double radius = Math.max(1, circle().getRadius());
            return CALIBRATION_DISTANCE_CM * CALIBRATION_RADIUS_PX / radius;
        }

        // True if the ball is cut off by the top or bottom of the picture, so its size can't be trusted.
        boolean touchesTopOrBottom() {
            for (Point p : blob.getContourPoints()) {
                if (p.y <= 2 || p.y >= CAMERA_HEIGHT - 3) {
                    return true;
                }
            }
            return false;
        }
    }
}
