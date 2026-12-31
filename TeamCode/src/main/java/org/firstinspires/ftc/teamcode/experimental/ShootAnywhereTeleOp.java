package org.firstinspires.ftc.teamcode.experimental;

import android.util.Size;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev9AxisImuOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.WheelHold;
import org.firstinspires.ftc.teamcode.CameraAutoExposure;
import org.firstinspires.ftc.teamcode.GoToPose;
import org.firstinspires.ftc.teamcode.LoopProfiler;
import org.firstinspires.ftc.teamcode.PIDController;
import org.firstinspires.ftc.teamcode.PedroOdometry;
import org.firstinspires.ftc.teamcode.HiveRoute;
import org.firstinspires.ftc.teamcode.PinpointReset;
import org.firstinspires.ftc.teamcode.ShotMap;
import org.firstinspires.ftc.teamcode.TagPositionFix;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

// SHOOT FROM ANYWHERE (2026-12-31): a full copy of Final/MainTeleOp (version 2026-12-18h) with ONE thing changed, the
// automatic shooting. Main itself is untouched: if this one doesn't work out, just start "Main TeleOp" again.
//   RIGHT TRIGGER in Main: drives to one fixed spot, always 2450 rpm. Here: the robot stops WHERE IT IS, turns to the HIVE and
//   shoots with the rpm that is right for that place (teamcode/ShotMap, from the simulator). Only outside the zone where
//   at least 85 % of the balls go in, it first drives to the nearest point of that zone.
//   Pushed while shooting: it does NOT drive back, it only corrects the heading and the rpm for the new place (feeding
//   waits while it moves). Only if it was pushed out of the zone does it drive back in.
//   The shooter wheel follows the place all the time (also between shots), so it is already right when you press RT.
//   Numbers: "SHOOTING FROM ANYWHERE" below, and ShotMap.RPM_SCALE (all shots too short / too long).
// The rest of this text is Main's.
//
// Competition TeleOp. Slimmed down on 2026-12-07: it only has what we need right now.
//   1) Driving: left stick = drive / strafe, right stick = turn. Always field-centric (headless) with heading hold.
//      The heading comes from the Pinpoint's gyro since 2026-12-07f (REV IMU if the Pinpoint is missing).
//      TRIANGLE switches the right stick between NORMAL turning (left / right = turn) and POINT turning
//      (the robot turns to face the way the right stick points, seen from the driver).
//      RIGHT BUMPER = SPEED 2 (full power), LEFT BUMPER = precise (sticks give at most half power). (2026-12-07)
//   2) Intake (three stages: m0 = 1st, m3 = 2nd, m1 = 3rd). The 1st stage (m0) spins all the time from START.
//      HOLD DPAD DOWN = FLUSH: all three stages spin BACKWARDS at full power (unjam); let go = back to normal
//      (2026-12-11; DPAD DOWN no longer switches the pickup off).
//      AUTOMATIC SHOOTING (2026-12-07): RIGHT TRIGGER = see SHOOT FROM ANYWHERE at the top. Feeds for
//      SHOOT_SECONDS (2 s), then goes back to collecting by itself. Before feeding, the AprilTags correct the odometry's
//      drift if they should be in the picture from here (TagPositionFix). LEFT TRIGGER cancels it any time. DPAD UP = feeding right where the robot is, ON until DPAD UP
//      is pressed again (since 2026-12-11; was 5 s) (backup if the odometry is broken).
//   3) Shooter (one motor, m2) spins from START until the end of the match, at the speed for the robot's place: a soft start (3.5 s),
//      then a calm HOLD (+-50 rpm, no jerking) between shots, and very aggressive (full power when more than 100 rpm
//      too slow) ONLY while the balls are fed (RT or DPAD UP; since 2026-12-11). The other motors get their power at once
//      (the +0.1 per loop power ramp was removed on 2026-12-08: it made driving laggy).
//   4) Ball arm (two servos, sL + sR, on the same arm): CROSS switches it between UP and DOWN.
//   5) Camera pitch (two servos, s2L + s2R): CIRCLE tilts the webcam between DOWN and UP. Starts UP (AprilTags).
//   6) AprilTags: with the camera UP the telemetry shows each tag group's distance / bearing / yaw, and
//      HOME turns the robot to face the tags (it only turns, never drives toward them). HOME again stops it.
//   7) Odometry (goBILDA Pinpoint, read by PEDRO PATHING's localizer since 2026-12-08, see teamcode/PedroOdometry)
//      + START POSITION: during INIT the bumpers choose where the robot starts (START_NAMES); Pedro then counts the
//      field position from there, and the driving knows which way "away from the driver" is. TRIANGLE during INIT =
//      recalibrate the gyro (robot still). SQUARE (temporary) = drive back to the start position by itself.
//      LIVE FIELD VIEW: Panels, http://192.168.43.1:8001 on the computer (robot's Wi-Fi): the robot drawn from above.
//      The AprilTags correct its X / Y at every automatic shot (2026-12-16, teamcode/TagPositionFix, once calibrated).
// REMOVED on 2026-12-07 (still in experimental/SecondaryTeleOp.java, the full copy from before): the ball grab
// (HOME with the camera DOWN: search, drive at the balls, push), ball color detection, white balance, color probe,
// startup check at INIT. The telemetry lines we don't need right now are commented out ("// TELEMETRY_OFF").
// New or untested ideas go to experimental/TestTeleOp first.
@TeleOp(name = "Main TeleOp 2 (lövés bárhonnan)", group = "Final")
public class ShootAnywhereTeleOp extends LinearOpMode {

    // Shown at the top of the Driver Station telemetry, so you can see which version is really on the robot.
    // Change it whenever you change this file (date + a few words about what is new).
    // (The line itself is commented out in the telemetry for now, "TELEMETRY_OFF".)
    static final String CODE_VERSION = "UPDATED VERSION 2026-12-31b: shoot from anywhere; ball counter two + two";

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

    // Speed modes (2026-12-07): RIGHT BUMPER = SPEED 2, the sticks give up to full power (1.0).
    // LEFT BUMPER = precise, the sticks give at most PRECISE_SPEED (0 .. 0.5), for careful moves.
    // Only the driver's sticks are scaled; the automatic drives (shooting, go home) have their own limits.
    static final double FAST_SPEED = 1.0;
    static final double PRECISE_SPEED = 0.5;
    static final boolean START_IN_FAST = true;   // the match starts in SPEED 2

    // ---------------------------------------------------------------- ball arm (servos sL + sR)
    // The front arm (balls, pollen from the flower). Two servos hold the SAME arm, facing each other
    // (DS config type "Servo"): "sL" = Expansion Hub servo port 0 (left), "sR" = Control Hub servo port 0 (right).
    // They face each other, so sL is reversed in software. They are not mounted at exactly the same angle,
    // so sL needs ARM_SL_OFFSET more than sR to be in sync (found with experimental/ServoTest: first sR 0 = sL 0.09,
    // then on 2026-11-30 sR 0.07 = sL 0.10). Never give them different angles: they would fight through the arm and get hot.
    // CROSS switches the arm between UP (the rest position) and DOWN. It goes UP when you press START.
    static final String ARM_SL_NAME = "sL";
    static final String ARM_SR_NAME = "sR";
    static final boolean ARM_SL_REVERSED = true;
    static final boolean ARM_SR_REVERSED = false;
    static final double ARM_SL_OFFSET = 0.14;   // sL position = sR position + this (sR 0.07 + 0.03 = sL 0.10)
    static final double ARM_UP = 0.59;          // rest position (sR's number; sL gets + ARM_SL_OFFSET)
    static final double ARM_DOWN = 0.13;     // leaned down (sR's number; sL gets + ARM_SL_OFFSET). 0.14 until 2026-12-12d
                                             // (team: 1-2 deg lower for the flower; 0.01 = one ServoTest step)
    // true = while the arm is DOWN, the intake (m0, 1st stage) spins by itself at this power, even if DPAD DOWN
    // switched it off. Since 2026-12-07j false: the intake spins all the time from START anyway (the team's wish),
    // so the arm doesn't need to start it. Shooting always wins.
    static final boolean ARM_DOWN_RUNS_INTAKE = false;
    static final double ARM_DOWN_INTAKE_POWER = 0.7;

    // ---------------------------------------------------------------- camera pitch (servos s2L + s2R)
    // Two servos tilt the webcam up and down. Like the ball arm they hold the same mount and face each other:
    // s2L is reversed, and s2L needs CAMERA_S2L_OFFSET more than s2R to be in sync
    // (found with experimental/CameraServoTest on 2026-12-01: s2R 0.10 = s2L 0.13).
    // CIRCLE switches the camera between DOWN and UP. Since 2026-12-07j it goes UP when you press START (CAMERA_UP_AT_START),
    // so the AprilTags are seen from the start (the automatic shooting needs them).
    static final String CAMERA_S2L_NAME = "s2L";
    static final String CAMERA_S2R_NAME = "s2R";
    static final boolean CAMERA_S2L_REVERSED = true;
    static final boolean CAMERA_S2R_REVERSED = false;
    static final double CAMERA_S2L_OFFSET = 0.03;   // s2L position = s2R position + this
    // 2026-12-16: NEW CAMERA MOUNT, it looks lower than the old one, so both angles went up: DOWN 0.0 -> 0.06,
    // UP 0.27 -> 0.38 (first guess) -> 0.41 (the same evening, set at the shooting spot with "Kamera kalibráció": all 4
    // tags of the cell in the middle of the picture, the camera looks up about 58.5 deg). Bigger number = more up.
    static final double CAMERA_DOWN = 0.06;         // rest position (s2R's number; s2L gets + CAMERA_S2L_OFFSET)
    // tilted up (s2R's number; s2L gets + CAMERA_S2L_OFFSET). History: 0.4 tilted too far up, 0.24 not far enough;
    // since 2026-12-07 (later) 0.30, between the two and a bit closer to 0.24. 2026-12-11 (new BRIO camera): 0.30
    // looked too far up, a bit lower: 0.27 (lower number = more down).
    // If you change it, the camera must be calibrated again (TagPositionFix.CAMERA_PITCH_UP_DEG belongs to this angle).
    public static final double CAMERA_UP = 0.41;
    static final boolean CAMERA_UP_AT_START = true;

    // ---------------------------------------------------------------- intake and shooting sequence
    // Three intake stages since 2026-11-23, in the order a ball travels:
    //   1st = m0 (Expansion Hub motor port 3), the main intake
    //   2nd = m3 (Expansion Hub motor port 1), the NEW stage that was added in between
    //   3rd = m1 (Control Hub motor port 0), the old "second intake wheel", now last before the shooter
    // Pickup: only the 1st stage (m0) spins (2nd m3 and 3rd m1 stay still; since 2026-11-30). Since 2026-12-07j it is
    //             ON from START (INTAKE_ON_AT_START). Since 2026-12-11 there is no button to switch it off (team: it works).
    // Shooting (feeding): all three (m0, m3, m1) spin inward at a steady power (m0 at M0_SHOOT_POWER, m3 at
    //             M3_SHOOT_POWER, m1 at M1_SHOOT_POWER), feeding the balls to the shooter. RIGHT TRIGGER = automatic
    //             (drive to the spot first, feed for SHOOT_SECONDS, see "automatic shooting" below). DPAD UP = right
    //             here: ON until DPAD UP is pressed again (or LEFT TRIGGER), since 2026-12-11 (was 5 s).
    // FLUSH (2026-12-11): while DPAD DOWN is HELD, all three stages spin BACKWARDS at FLUSH_POWER (pushes a jam back
    //             out of the front); the shooter is not touched. Let go = everything as before (a DPAD UP feeding
    //             that was on goes on). Flush wins over everything else while held.
    // m3 runs on plain power (no encoder); m1 too while it feeds, else it holds its place with its encoder (2026-12-18g).
    static final double INTAKE_POWER = 0.7;              // m0 only during pickup, forward (+) = pulling balls in
    // m0 current readout (2026-12-15): telemetry "intake m0 current". Current is NOT in the bulk read (every read is
    // an extra trip to the Expansion Hub), so it is only read this often, to keep the loop fast (10x a second since 2026-12-18, was 5x: one read takes only 0.3 ms).
    static final double INTAKE_CURRENT_READ_S = 0.1;
    // BALL COUNTER (2026-12-15, new method 2026-12-18, teamcode/BallCounter.java): counts the balls one by one. It
    // measures m0's current as a baseline; if the current goes up and is STILL up 0.5 s later, a ball came in (a short
    // spike, e.g. hitting the wall, doesn't count). How much it went up = how many balls came in
    // together. Ball 1 stays where it is; when ball 2 is in, the 2nd stage (m3) pulls ONCE, 0.3 s; then two more may come
    // (2026-12-18h). 4 balls = m0 stops (FULL). No 5-ball push-out for now. Shooting or a DPAD DOWN flush of 1 s or more =
    // 0 balls again. DPAD RIGHT = counter on / off during the match (off = m0 always picks up, like before).
    // Short buzz = full / counter on, long buzz = counter off.
    // TWO + TWO (2026-12-31, team, only here): ball 1: m0 spins on. Ball 2 (or more at once): m3 pulls 0.3 s, two go in.
    // Then m0 is looked at again as if empty: 1 ball there = it spins on, 2 balls there = m0 stops (4 balls in all).
    static final boolean BALL_COUNT_AT_START = true;
    // A flush SHORTER than this only loosens the balls, the robot is not empty (2026-12-18h): the count stays, and no second
    // pull. If it had stopped (FULL), it goes on from 3, so one more ball may come in. Before, it counted from 0 and
    // pulled with 3 balls inside, into the shooter.
    static final double FLUSH_EMPTIES_S = 1.0;
    // 2026-12-15g (team): at START there may already be balls in the robot (e.g. left from the auto) that the current
    // can't count right, so the counter only starts after the FIRST SHOT or DPAD DOWN flush (the robot is empty then).
    // Until then m0 just picks up, like with the counter off. DPAD RIGHT off + on = it counts from 0 at once (so only with an empty robot).
    static final boolean BALL_COUNT_WAITS_FOR_FIRST_SHOT = true;

    // FASTER LOOP (2026-12-15f, from the loop map: 25.5 ms per loop, 83 % of it talking to the hubs / Pinpoint).
    // 1) The SDK sends a motor power to the hub (about 2 ms each) whenever it changed AT ALL, and heading hold / the
    //    sticks / the shooter controller change it a tiny bit every loop. So the drive motors and the shooter only get
    //    a new power when it moved by at least this much (0 = stop and +-1 = full are always sent exactly).
    static final double DRIVE_POWER_SEND_STEP = 0.01;
    static final double SHOOTER_POWER_SEND_STEP = 0.005;   // ~2 rpm of controller error, far inside AT SPEED (3 %)
    // 2) The telemetry (DS + Panels text and field view) is built and sent only this often. The DS shows a new
    //    telemetry only every 250 ms anyway. The robot's logic still runs every loop.
    static final double TELEMETRY_PERIOD_S = 0.1;
    static final double M0_SHOOT_POWER = 0.7;            // m0 (1st stage) during shooting (steady, inward; since 2026-12-07)
    // m3 / m1 at FULL power since 2026-12-11 (team): two balls side by side jammed the intake and 0.7 couldn't push
    // them through to the shooter.
    static final double M3_SHOOT_POWER = 1.0;            // m3 (2nd stage) during shooting (0.7 until 2026-12-11)
    public static final double M1_SHOOT_POWER = 1.0;     // m1 (3rd stage) during shooting, steady (0.5 until 12-10, 0.7 until 12-11)
    // m1 whenever it is NOT feeding the shooter (and no flush): HOLDS ITS PLACE with its own encoder (Control Hub encoder
    // port 0), so a ball pushing on it can't turn it (2026-12-18g, team; teamcode/WheelHold.java has the settings).
    // 12-18f turned it slowly backwards instead: the ball rolled out.
    // m3 (2nd stage) feeds in PULSES while shooting (RT, DPAD UP, both autos): on 0.3 s, stop 0.1 s, on... so that balls stuck
    // next to each other come loose. m0 and m1 run steadily. (Team, 2026-12-18f. Before: 12-18d only m1 pulsed, 12-18e
    // m1 and m3 in turns.)
    static final double FEED_PULSE_ON_S = 0.3;
    static final double FEED_PULSE_OFF_S = 0.1;

    // m3's power when the feeding has been running for feedingS seconds (the autos use this too).
    public static double m3FeedPower(double feedingS) {
        return feedingS % (FEED_PULSE_ON_S + FEED_PULSE_OFF_S) < FEED_PULSE_ON_S ? M3_SHOOT_POWER : 0;
    }

    static final boolean INTAKE_ON_AT_START = true;      // the pickup (m0) spins from START (2026-12-07j)
    static final double SHOOT_SECONDS = 2.0;             // how long one AUTOMATIC shooting (RIGHT TRIGGER) feeds the balls (5 s until 2026-12-11)
    static final double FLUSH_POWER = -1.0;              // DPAD DOWN held: all three stages backwards, full power
    // If a wheel spins the wrong way, flip its direction here (FORWARD <-> REVERSE). Nothing else needs to change.
    static final DcMotorSimple.Direction M0_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M3_DIRECTION = DcMotorSimple.Direction.REVERSE;   // new, a guess: check it
    static final DcMotorSimple.Direction M1_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // ---------------------------------------------------------------- shooter (one motor: m2)
    // One-shooter design since 2026-11-16 (there used to be two motors, m2 and m3).
    // REV UltraPlanetary motor with encoder. It spins the WHOLE match at the same speed (no sudden speed-ups that would
    // pull the battery down; the shooter is well balanced, so that is fine).
    // Since 2026-12-07k OUR OWN speed controller does it (not the hub's PIDF any more), in three phases:
    //   1) SOFT START: after START the target speed grows from 0 to SHOOTER_RPM in SHOOTER_SPINUP_S (1.75 s since
    //      2026-12-12, was 3.5 s), with SHOOTER_SOFT_KP / KI: no full-power jump at the start. The robot needs 2-3 s
    //      to reach the shooting spot, so the wheel should be at speed when it gets there.
    //   2) HOLD (since 2026-12-11; from the first time it reaches the speed, whenever NO balls are fed): medium gains
    //      (SHOOTER_HOLD_KP / KI), no full-power jumps. Keeps the wheel within about +-50 rpm of SHOOTER_RPM, so it is
    //      already at speed when a shot starts, but without the big P that jerked the motor (knocking sound).
    //   3) AGGRESSIVE (since 2026-12-11 ONLY while the balls are fed: RIGHT TRIGGER feeding or DPAD UP; before that it
    //      was the whole match): every ball takes energy out of the flywheel, so it must get it back as fast as it can.
    //      More than SHOOTER_FULL_POWER_BELOW_RPM under the target = FULL POWER (1.0); closer = big P + I
    //      (SHOOTER_HARD_KP / KI). It never brakes (power >= 0).
    //   Power = feedforward (SHOOTER_KF x target rpm, corrected for the battery voltage) + P x error + I x summed error.
    //   The I part is what really holds the speed (without it the wheel would sit a bit under the target).
    // true = the shooter wheels just run at full power (1.0) from START (still with the soft start), no speed control.
    // false = they hold SHOOTER_RPM as above.
    static final boolean SHOOTER_FULL_POWER = false;
    // HERE (2026-12-31) this is only the speed when the position is unknown (odometry not working). Else: ShotMap.
    // 2026-12-16 (team): 2450 with the 75 deg shooter (2350 tried the same evening, then back to 2450; before: 2550, found with the
    // bumpers on 2026-12-07 with the old 60 deg one). The autos use this same number.
    public static final double SHOOTER_RPM = 2450;  // wheel speed, constantly from START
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
    // Our speed controller (2026-12-07k). Starting values: tune them while watching the rpm on the Driver Station.
    // (Before: the hub's PIDF with P 150, I 5, D 0.)
    // FASTER SPIN-UP (2026-12-12, team: at the start it waited too long, it should be at speed by the time the robot
    // has driven out and turned to the spot = about half the old time): the ramp is 1.75 s (was 3.5 s), and the soft
    // start's P is 3x stronger (0.0015, = HOLD; was 0.0005) so the wheel keeps up with the faster ramp instead of
    // lagging behind it. KI stays low (a big I would pile up during the ramp and overshoot). The telemetry / robot log
    // say how many seconds it really took ("at speed after X s"): if it is still slow, raise SHOOTER_SOFT_KP a little;
    // if it overshoots a lot after the ramp, lower it.
    public static final double SHOOTER_SPINUP_S = 1.75;   // soft start: 0 -> SHOOTER_RPM in this many seconds (was 3.5)
    static final double SHOOTER_KF = 1.0 / MOTOR_MAX_RPM; // power per rpm of target, at 12 V (the I part adds the rest)
    public static final double SHOOTER_SOFT_KP = 0.0015;  // soft start: power per rpm under the target (100 rpm -> 0.15; was 0.0005)
    public static final double SHOOTER_SOFT_KI = 0.0005;  // soft start: power per rpm x second
    // Between shots (2026-12-11, first guess): 50 rpm under -> +0.075 power. Still knocks = lower HOLD_KP;
    // drifts more than 50 rpm from the target = raise HOLD_KI a little.
    static final double SHOOTER_HOLD_KP = 0.0015;         // hold: power per rpm under the target
    static final double SHOOTER_HOLD_KI = 0.001;          // hold: power per rpm x second
    static final double SHOOTER_HARD_KP = 0.003;          // aggressive (only while feeding): 100 rpm under -> +0.3 power
    static final double SHOOTER_HARD_KI = 0.002;          // aggressive (only while feeding): power per rpm x second
    static final double SHOOTER_FULL_POWER_BELOW_RPM = 100; // aggressive: this much under the target = full power
    static final double SHOOTER_I_LIMIT = 0.3;            // the I part never adds / takes more than this much power
    static final double SHOOTER_VOLTAGE_READ_S = 0.5;     // battery voltage read this often (each read costs time)
    // If the shooter spins the wrong way, flip this (FORWARD <-> REVERSE).
    // 2026-12-08: FORWARD (was REVERSE): the team moved the shooter to the other side, so it must spin the other way.
    static final DcMotorSimple.Direction M2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    // WHERE THE SHOOTER'S ENCODER IS READ (2026-12-08): the shooter motor (m2, Control Hub port 2) has its encoder
    // cable plugged into the EXPANSION HUB's encoder port 0 (the cable didn't reach m2's own port). An encoder port
    // belongs to the motor on the same port number, so the SDK reports it as the encoder of "mec0" (front-left wheel).
    // So the shooter's speed is read with mec0.getVelocity(). That's fine because mec0 only ever gets plain power
    // (RUN_WITHOUT_ENCODER, set below): the wheel never uses that encoder. Never put mec0 in RUN_USING_ENCODER /
    // RUN_TO_POSITION, or its speed control would use the shooter's encoder.
    // The sign of the reading depends on mec0's direction (REVERSE) and how the encoder is wired, so we use the size
    // of the speed (Math.abs): the shooter only ever spins one way (its power is never negative).
    static final String SHOOTER_ENCODER_MOTOR = "mec0";
    // Safety: if a shooter motor reports (almost) no speed, its encoder cable is probably missing. Then it runs on
    // plain power instead (the speed controller would otherwise go to full power).
    // FIXED 2026-12-11 (team: "randomly" switched to plain power mid-match, shot short, OK again after restarting the
    // OpMode): the check used to run every loop and switch FOR GOOD on ONE low reading, e.g. one failed hub read
    // (the SDK then returns 0) or a ball jammed in the flywheel for a moment. Now the speed must stay under 10 % of
    // the goal for SHOOTER_NO_SPEED_SECONDS in a row, and as soon as the encoder reads a real speed again
    // (SHOOTER_ENCODER_BACK_SHARE of the goal) the speed control comes back by itself. Each switch goes into the
    // robot log (tag MainTeleOp) and shows on the DS.
    public static final double SHOOTER_ENCODER_CHECK_SECONDS = 1.5;   // no check this soon after START (still spinning up)
    public static final double SHOOTER_NO_SPEED_SECONDS = 1.0;        // under 10 % this long in a row = no encoder
    public static final double SHOOTER_ENCODER_BACK_SHARE = 0.3;      // reads at least 30 % of the goal = encoder works again
    static final double SHOOTER_READY_TOLERANCE = 0.03;  // within 3% of the target counts as "at speed"

    // ---------------------------------------------------------------- camera
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_WIDTH = 320;
    static final int CAMERA_HEIGHT = 240;

    // ---------------------------------------------------------------- AprilTags (camera UP)
    // The BioBuzz field has four groups of 4 AprilTags (numbers from the SDK's AprilTagGameDatabase, SDK 12.0.0):
    //   30-33 = RED SCORING, 34-37 = RED AUDIENCE, 38-41 = BLUE AUDIENCE, 42-45 = BLUE SCORING.
    // With the camera UP, HOME turns the robot until the best group in view is in the middle of the picture
    // (best = the closest group). It only TURNS, it never drives toward the tags. The left stick
    // still drives (field-centric) while it aims; using the right stick (turning) or HOME again stops it.
    // No tag in view: the robot doesn't turn by itself (heading hold keeps it still) and waits for a tag.
    static final String[] TAG_GROUP_NAMES = {"RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING"};
    // Which groups the robot may aim at (same order as the names above). E.g. only our scoring tags when we are
    // red: {true, false, false, false}.
    static final boolean[] TAG_AIM_GROUP_ON = {true, true, true, true};
    // 1 = finds smaller / farther tags (our picture is only 320x240), 2 or 3 = faster but shorter range.
    static final float TAG_DECIMATION = 1;
    // The SDK reports each group of 4 tags as ONE "cluster" (the whole basket), with its distance and angles worked out
    // from every tag of the group it sees. Those numbers are shown in the telemetry ("RED SCORING: ...").
    // For that the SDK needs to know our webcam's lens. We don't have a measured calibration for 320x240, so these are
    // estimates (a typical webcam). Distances may be off by some %, but they are always off the SAME way, so a number
    // we read off the telemetry today can be used as a target later. If you change these, read the target numbers again.
    // (2026-12-16: the numbers are in TagPositionFix now, measured with "Kamera kalibráció".)
    static final double TAG_LENS_FX = TagPositionFix.TAG_LENS_FX;   // focal length in pixels
    static final double TAG_LENS_FY = TagPositionFix.TAG_LENS_FY;
    static final double TAG_LENS_CX = CAMERA_WIDTH / 2.0;    // middle of the picture
    static final double TAG_LENS_CY = CAMERA_HEIGHT / 2.0;
    // Aim turning. Error = how many pixels the group's middle is right (+) or left (-) of the picture's center.
    static final double AIM_KP = 0.001;
    static final double AIM_KI = 0;
    static final double AIM_KD = 0;
    static final double AIM_I_ZONE_PX = 40;
    static final double AIM_TOLERANCE_PX = 10;   // close enough to center: stop turning
    static final double AIM_MIN_POWER = 0.08;    // smallest turn power that still moves the robot
    static final double MAX_AIM_TURN_POWER = 0.4;

    // ---------------------------------------------------------------- odometry: goBILDA Pinpoint (2026-12-07)
    // The Pinpoint odometry computer is on the Expansion Hub, I2C bus 1. DS config: Expansion Hub > I2C Bus 1 >
    // "goBILDA® Pinpoint Odometry Computer", name "pinpoint". It lies flat. Both odometry pods plug into it
    // (X pod = measures forward, into its X port; Y pod = measures sideways, into its Y port).
    // Forward = the INTAKE side, left = the Control Hub side (as in the CAD top view).
    // Since 2026-12-08 PEDRO PATHING's Pinpoint localizer does the odometry math (teamcode/PedroOdometry), and ALL the
    // Pinpoint settings live in pedro/Constants.java (offsets, counts per mm, directions): CHANGE THEM THERE.
    // These names only point there, so the other OpModes (Pinpoint Calibration, Go Home Tuner, Secondary) still work.
    public static final String PINPOINT_NAME = Constants.PINPOINT_NAME;
    public static final double PINPOINT_X_POD_OFFSET_MM = Constants.X_POD_OFFSET_MM;
    public static final double PINPOINT_Y_POD_OFFSET_MM = Constants.Y_POD_OFFSET_MM;
    public static final double PINPOINT_TICKS_PER_MM = Constants.TICKS_PER_MM;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIRECTION = Constants.X_POD_DIRECTION;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIRECTION = Constants.Y_POD_DIRECTION;
    // HEADING SOURCE (2026-12-07f): true = the driving (field-centric, heading hold, POINT turning) uses the
    // Pinpoint's own gyro. false = the REV IMU ("imu"), like before. If the Pinpoint is missing from the DS config,
    // the REV IMU is used anyway. The Pinpoint's gyro calibrates itself at INIT: the robot must stand still then.
    static final boolean HEADING_FROM_PINPOINT = true;

    // ---------------------------------------------------------------- GO_HOME (TEMPORARY, 2026-12-07): SQUARE
    // SQUARE = the robot drives back by itself to where it was at INIT ("home" = the start position, facing the start
    // way), using the field position (odometry + AprilTag fixes since 2026-12-07j). SQUARE again or touching a stick stops it.
    // Since 2026-12-07 (later) a PD controller with a minimum push (the shared GoToPose class). TUNE these with
    // experimental/GoHomeTuner (DS "Go Home Tuner"): it starts with these numbers and shows the better ones.
    // (The old one: P only, max 0.5, min 0.12, slowing down from 40 cm, done at 2 cm / 2 deg. It arrived slowly.)
    public static final double HOME_DRIVE_KP = 0.03;    // drive power per cm still to go
    public static final double HOME_DRIVE_KD = 0.003;   // drive power taken off per cm/s of speed (brakes, less overshoot)
    public static final double HOME_DRIVE_KS = 0.10;    // extra push while not there yet (least power that moves the robot)
    public static final double HOME_DRIVE_MAX = 0.6;    // top drive power
    public static final double HOME_TURN_KP = 0.012;    // turn power per degree still to turn
    public static final double HOME_TURN_KD = 0.0008;   // turn power taken off per deg/s of turning
    public static final double HOME_TURN_KS = 0.08;     // extra turn push while not straight yet
    public static final double HOME_TURN_MAX = 0.5;     // top turn power
    public static final double HOME_DONE_CM = 1.5;      // arrived when closer than this...
    public static final double HOME_DONE_DEG = 1.5;     // ...facing within this many degrees, and (almost) standing still
    // Safety (2026-12-07): go home gives up after this long (it should never take this long).
    static final double HOME_TIMEOUT_S = 8.0;
    // Safety (2026-12-08): an automatic drive (go home, auto shooting) that gets this many cm FARTHER from its target
    // than the closest it has been stops at once ("RUNAWAY"). That only happens when the odometry disagrees with how the
    // robot really moves (a pod direction / heading the wrong way round): the robot would otherwise drive off forever.
    static final double RUNAWAY_CM = 30;

    // ---------------------------------------------------------------- START POSITION + FIELD COORDINATES (2026-12-07j)
    // Our field coordinates (see PedroOdometry), in cm, seen from the AUDIENCE like the tiles in the game manual:
    //   (0, 0) = corner of tile A1 (bottom left, the red GARDEN), X = toward column F (right), Y = toward row 6 (away from
    //   the audience). Heading 0 = facing +X (toward the blue wall), 90 = facing away from the audience, + = counterclockwise.
    //   One tile = 60.96 cm, the field = 365.76 cm. Red = columns A-C, the red drivers stand along the LEFT wall (column A);
    //   blue = columns D-F, the blue drivers stand along the RIGHT wall (column F). (BIOBUZZ manual TU12, 9.5 and G304.)
    // During INIT, LEFT / RIGHT BUMPER go through the start positions below. PUT THE ROBOT THERE BEFORE YOU PRESS INIT:
    // the odometry is set to 0 at INIT, and "0" means the chosen start position.
    // Rules for a start position (G304): on our own side (red A-C, blue D-F), touching the field wall, not in the LOADING
    // ZONE, not touching a FLOWER, fully still after INIT. x / y = the robot's turning center; the numbers assume an
    // 18 in (45.7 cm) robot pushed against the wall (center 22.9 cm from the wall). MEASURE ours and correct them.
    // heading = which way the robot's FRONT (the intake side) points.
    // Order = the order the bumpers go through: KÉK 1, KÉK 2, PIROS 1, PIROS 2.
    // 2026-12-16: only POZ 1 and POZ 2, the same for both alliances: each stands in the MIDDLE OF ITS TILE, back to the wall.
    // The whole field (flowers, gardens, loading zones, HIVE) is the same when turned 180 deg, so BLUE IS WORKED OUT FROM
    // RED: from POZ 1 blue does exactly what red does. (Before, KÉK 1 was in the F1 corner, which had no red twin.)
    static final double RED_POZ1_X_CM = 91.4, RED_POZ1_Y_CM = 22.9, RED_POZ1_HEADING_DEG = 90;   // tile B1
    static final double RED_POZ2_X_CM = 22.9, RED_POZ2_Y_CM = 213.4, RED_POZ2_HEADING_DEG = 0;   // tile A4
    public static final String[] START_NAMES = {
            "KÉK POZ 1: E6 csempe közepe, a hátsó falnál (a nézőkkel szemben), a kék kert mellett, eleje a pálya felé",
            "KÉK POZ 2: F3 csempe közepe, a kék oldalfalnál (a töltőzóna és a virág között), eleje a pálya felé",
            "PIROS POZ 1: B1 csempe közepe, a nézők felőli falnál, a piros kert mellett, eleje a pálya felé",
            "PIROS POZ 2: A4 csempe közepe, a piros oldalfalnál (a virág és a töltőzóna között), eleje a pálya felé"};
    public static final boolean[] START_IS_RED = {false, false, true, true};
    private static final double FIELD_CM = TagPositionFix.FIELD_CM;
    public static final double[] START_X_CM = {FIELD_CM - RED_POZ1_X_CM, FIELD_CM - RED_POZ2_X_CM, RED_POZ1_X_CM, RED_POZ2_X_CM};
    public static final double[] START_Y_CM = {FIELD_CM - RED_POZ1_Y_CM, FIELD_CM - RED_POZ2_Y_CM, RED_POZ1_Y_CM, RED_POZ2_Y_CM};
    public static final double[] START_HEADING_DEG = {RED_POZ1_HEADING_DEG - 180, RED_POZ2_HEADING_DEG + 180, RED_POZ1_HEADING_DEG, RED_POZ2_HEADING_DEG};
    public static final int START_DEFAULT_INDEX = 2;   // PIROS POZ 1 is shown first at INIT (when no auto ran just before)
    // CONTINUE FROM THE AUTO (2026-12-12): the autos save their field position every loop (teamcode/AutoPoseHandoff).
    // If an auto ended at most this many seconds before Main's INIT, an extra start choice "FOLYTATÁS AZ AUTÓ UTÁN" is
    // added and chosen by itself: the odometry starts from where the auto left the robot. (Before, Main always reset
    // to the START position, so after an auto the field-centric driving was turned, e.g. 90 deg after the park.)
    // LB / RB still change it. Starting Main uses it up (the next Main run starts from the START list again).
    // Since 2026-12-12 (later) the Pinpoint is then NOT reset at all: Main keeps reading its live position and heading
    // (the gyro calibrated at the auto's INIT). Only if it doesn't match the auto's last position (more than
    // AUTO_POSE_MATCH_CM / _DEG off, e.g. the robot was switched off in between) is it reset and set to that position.
    static final double AUTO_POSE_MAX_AGE_S = 300;   // 5 min: covers any match transition (was 60 s)
    static final double AUTO_POSE_MATCH_CM = 30;
    static final double AUTO_POSE_MATCH_DEG = 20;
    // "Away from the driver" on the field (the left stick's forward), per alliance: red drivers look toward +X (0 deg),
    // blue drivers toward -X (180 deg). OPTIONS still sets it again by hand (point the robot away from you, press OPTIONS).
    static final double RED_DRIVER_FORWARD_DEG = 0;
    static final double BLUE_DRIVER_FORWARD_DEG = 180;

    // ---------------------------------------------------------------- SHOOTING FROM ANYWHERE: RIGHT TRIGGER (2026-12-31)
    // (1) picks the cell of our HIVE with the better chance from here (audience side or far side; it can't see which one
    //     is UP, so shoot from the side whose cell is up, like in Main),
    // (2) not in the zone (ShotMap.ZONE_CHANCE, 85 %), or no room to turn here: drives to the nearest good point (DRIVING),
    // (3) stops, turns to the HIVE, waits for the rpm of this place (AIMING),
    // (4) if the cell's AprilTags should be in the picture from here: stands still ~0.5 s and corrects the odometry
    //     (LOCATING), then the heading / rpm for the corrected place,
    // (5) feeds for SHOOT_SECONDS (FEEDING). The heading and the rpm follow the robot's place all the time; the place
    //     itself is not held. Moving, turned away or the rpm no longer right = back to (3), the fed time is kept.
    // LEFT TRIGGER = cancel, any time. The sticks do nothing while it runs.
    static final String[] CELL_NAMES = {"red, audience cell (C3)", "red, far cell (C4)",
            "blue, audience cell (D3)", "blue, far cell (D4)"};
    // Which way the balls leave the robot, measured from its FRONT (intake side): 0 = over the front (same as in Main).
    static final double SHOOTER_DIRECTION_DEG = 0;
    static final double SHOOT_ARRIVE_CM = 4.0;        // driving to the zone: at the point = closer than this
    static final double AIM_DEG = 1.5;                // feeding starts within this angle...
    static final double AIM_TURN_DEG_PER_S = 10;      // ...turning slower than this...
    static final double AIM_SPEED_CM_PER_S = 8;       // ...and standing (almost) still
    static final double AIM_RPM = 50;                 // ...with the wheel this close to the right speed
    static final double PAUSE_DEG = 3.0;              // while feeding: turned away more than this = pause
    static final double PAUSE_SPEED_CM_PER_S = 20;    // ...moving faster than this (being pushed) = pause
    static final double PAUSE_RPM_CHANGE = 60;        // ...or this place needs this much other rpm than where feeding began
    static final double PUSHED_RUNAWAY_CM = 100;      // RUNAWAY_CM while driving back after a push (the other robot may still be pushing)
    static final double SHOOT_DRIVE_TIMEOUT_S = 5.0;  // can't get into the zone in this time = give up (long buzz)
    static final double SHOOT_TOTAL_TIMEOUT_S = 12.0; // the whole shot never takes longer than this
    static final double SHOOTER_SPEED_WAIT_S = 1.5;   // aimed and still: waits at most this long for the rpm, then feeds
    // The wheel follows the robot's place also between shots. Not faster than this, so driving around costs little battery.
    static final double RPM_CHANGE_PER_S = 800;
    static final double MAP_RPM_MIN = 1500, MAP_RPM_MAX = 4500;
    static final double ZONE_LOOK_S = 0.25;           // between shots: looks for the nearest zone point this often

    // Should the tags of this cell be in the camera's picture from here (camera UP, robot turned to headingDeg)? The
    // camera looks up at a fixed angle, so that is only so about 50 .. 130 cm from the tags. Else looking is a waste of time.
    static boolean tagsInPicture(int cell, double xCm, double yCm, double headingDeg) {
        double h = Math.toRadians(headingDeg), p = Math.toRadians(TagPositionFix.CAMERA_PITCH_UP_DEG);
        double dx = TagPositionFix.tagFieldX(cell) - xCm, dy = TagPositionFix.tagFieldY(cell) - yCm;
        double ahead = dx * Math.cos(h) + dy * Math.sin(h) - TagPositionFix.lensForwardCm(TagPositionFix.CAMERA_PITCH_UP_DEG);
        double left = -dx * Math.sin(h) + dy * Math.cos(h) - TagPositionFix.CAMERA_LEFT_CM;
        double up = TagPositionFix.TAG_HEIGHT_CM - TagPositionFix.LENS_HEIGHT_LEVEL_CM - TagPositionFix.LENS_FROM_AXIS_CM * Math.sin(p);
        double alongLens = ahead * Math.cos(p) + up * Math.sin(p);
        double upInPicture = up * Math.cos(p) - ahead * Math.sin(p);
        return alongLens > 0
                && Math.abs(left) / alongLens * TagPositionFix.TAG_LENS_FX < CAMERA_WIDTH / 2.0 - 20
                && Math.abs(upInPicture) / alongLens * TagPositionFix.TAG_LENS_FY < CAMERA_HEIGHT / 2.0 - 20;
    }

    // Camera preview on the Control Hub's own screen output (HDMI). Nobody looks at it in a match and drawing it costs
    // processor time, so it is off (2026-12-07). The Driver Station camera stream is a separate thing.
    static final boolean CAMERA_LIVE_VIEW = false;

    // ---------------------------------------------------------------- PC GAMEPAD (2026-12-08)
    // true = a gamepad plugged into the LAPTOP also drives the robot, through Panels in the browser
    // (http://192.168.43.1:8001 on the robot's Wi-Fi; the Panels tab must stay IN FRONT, browsers don't read gamepads
    // in a hidden tab). Both gamepads work at the same time: whatever is pressed on the laptop gamepad counts,
    // otherwise the Driver Station gamepad. Every button does the same as on the DS gamepad.
    // SAFETY (checked in Panels' GamepadManager 1.0.6): a laptop gamepad value only counts for 60 ms after the
    // browser last sent it, so if the tab closes or the Wi-Fi drops, its sticks and buttons fall back to 0 / released.
    // Rumble (buzz) only reaches the DS gamepad. The DS STOP button still stops everything.
    // PRACTICE ONLY: in a match the robot must be driven from the Driver Station: set this to FALSE before a competition.
    static final boolean PC_GAMEPAD = true;

    // The gamepad the code reads (filled once per loop by readGamepad()). gamepad1 itself is only used for rumble.
    // It is the same object every loop, so the "...WasPressed()" button checks keep working.
    private final Gamepad pad = new Gamepad();

    // Sends power p to motor m only if it moved by at least step since the last power sent (lastSent), or it is
    // exactly 0 / +-1 and was not already. Returns what the motor has now (keep it for the next call; NaN = never
    // sent). FASTER LOOP, 2026-12-15f.
    static double sendPower(DcMotor m, double p, double lastSent, double step) {
        boolean exactEnd = (p == 0 || Math.abs(p) >= 1.0) && p != lastSent;
        if (Double.isNaN(lastSent) || exactEnd || Math.abs(p - lastSent) >= step) {
            m.setPower(p);
            return p;
        }
        return lastSent;
    }

    private void readGamepad() {
        if (PC_GAMEPAD) {
            Gamepad combined = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
            // FIX 2026-12-11 (OPTIONS did nothing): Panels sets the combined gamepad's "options" but never "start".
            // copy() only carries "start" and then rebuilds options = start, so OPTIONS was always false here.
            // (combined is a new object every loop, so changing it is safe.)
            combined.start = combined.options;
            pad.copy(combined);
        } else {
            pad.copy(gamepad1);
        }
    }

    // Makes the go-home controller with the numbers above (GoHomeTuner starts from the same ones).
    public static GoToPose makeHomeController() {
        GoToPose c = new GoToPose();
        c.driveKp = HOME_DRIVE_KP;
        c.driveKd = HOME_DRIVE_KD;
        c.driveKs = HOME_DRIVE_KS;
        c.driveMax = HOME_DRIVE_MAX;
        c.turnKp = HOME_TURN_KP;
        c.turnKd = HOME_TURN_KD;
        c.turnKs = HOME_TURN_KS;
        c.turnMax = HOME_TURN_MAX;
        c.doneCm = HOME_DONE_CM;
        c.doneDeg = HOME_DONE_DEG;
        return c;
    }

    enum IntakeState {
        OFF,
        COLLECTING,   // m0 (1st stage only) pulling in
        SHOOTING      // m0 + m3 + m1 (all three stages) feeding the shooter, right where the robot is (DPAD UP)
    }

    // The automatic shooting (RIGHT TRIGGER), step by step.
    enum ShotState {
        IDLE,          // not running
        DRIVING,       // outside the zone: driving to its nearest point
        AIMING,        // stopping, turning to the HIVE, waiting for the rpm (also after a push while feeding)
        LOCATING,      // standing still, the AprilTags correct the odometry
        FEEDING        // feeding the balls (SHOOT_SECONDS in total)
    }

    // These live outside runOpMode so aimTurn() can use them.
    PIDController aimPid = new PIDController(AIM_KP, AIM_KI, AIM_KD, AIM_I_ZONE_PX);
    int loopCount = 0;
    int lastAimLoop = -10;
    // Distance / angles of every AprilTag group the camera sees this loop (set by findTagTarget).
    List<String> tagReadouts = new ArrayList<>();

    @Override
    public void runOpMode() {
        // Every telemetry line goes to the Driver Station AND to Panels in the browser (2026-12-08).
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // Read all hub values (encoders, velocities) in one go per loop: faster loops.
        // MANUAL (since 2026-12-07): one bulk read per hub per loop, no matter how often a value is read; the cache
        // is cleared at the top of every loop (AUTO could read a hub twice in one loop).
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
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
        // mec0's encoder port carries the SHOOTER's encoder (2026-12-08, see SHOOTER_ENCODER_MOTOR): plain power only.
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ---- intake motors
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "m0");   // 1st stage, main intake ("Ex" = can read current)
        DcMotor intake2 = hardwareMap.get(DcMotor.class, "m3");   // 2nd stage (new, Expansion Hub port 1)
        DcMotor intake3 = hardwareMap.get(DcMotor.class, "m1");   // 3rd stage (the old second wheel)
        intake.setDirection(M0_DIRECTION);
        intake2.setDirection(M3_DIRECTION);
        intake3.setDirection(M1_DIRECTION);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // stops at once between its pushes (2026-12-18e)
        intake3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // a ball pushing on it must not turn it (2026-12-18)

        // ---- shooter motors
        // A list, so a second shooter motor could be added back later with one more entry.
        DcMotorEx[] shooters = {hardwareMap.get(DcMotorEx.class, "m2")};
        String[] shooterNames = {"m2"};
        shooters[0].setDirection(M2_DIRECTION);
        // The shooter's speed is read from the encoder port of SHOOTER_ENCODER_MOTOR (mec0), see above.
        DcMotorEx[] shooterEncoders = {hardwareMap.get(DcMotorEx.class, SHOOTER_ENCODER_MOTOR)};
        double shooterTicksPerRev = MOTOR_ENCODER_TICKS_PER_REV * SHOOTER_GEAR_RATIO;   // per wheel turn
        double shooterTargetRpm = SHOOTER_RPM;   // follows the robot's place every loop (ShotMap, 2026-12-31)
        double shooterTargetTps = shooterTargetRpm / 60.0 * shooterTicksPerRev;         // ticks per second
        boolean[] shooterNoEncoder = new boolean[shooters.length];   // all false at the start
        double[] shooterLowSeconds = new double[shooters.length];    // how long the speed has read (almost) 0 in a row
        int shooterEncoderSwitches = 0;                               // plain power <-> speed control switches (telemetry)
        // Our own speed controller (2026-12-07k): the motor runs on plain power, the encoder is only read.
        for (DcMotorEx shooter : shooters) {
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        double[] shooterI = new double[shooters.length];        // the I part (power) of each shooter motor
        boolean shooterSpunUp = false;   // false = soft start, true = spun up (hold between shots, aggressive while feeding)
        double shooterSpunUpSeconds = 0; // when it got there (seconds after START), for the telemetry (2026-12-12)
        // Battery voltage, for the feedforward (a weaker battery needs more power for the same speed).
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;
        double batteryVolts = 12.0;
        ElapsedTime voltageTimer = new ElapsedTime();
        long lastShooterNanos = System.nanoTime();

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

        // ---- odometry: goBILDA Pinpoint, read by PEDRO PATHING's localizer (2026-12-08, teamcode/PedroOdometry).
        // If "pinpoint" is missing from the DS config, Main still runs (no position then, telemetry says so).
        PedroOdometry odo = new PedroOdometry(this);
        // The start choices = the 4 START_* positions, plus "continue from the AUTO" (2026-12-12) when an auto ended
        // less than AUTO_POSE_MAX_AGE_S ago: then that is the default, so in a match the teleop starts from where the
        // auto really left the robot (not from the start position, which turned the field-centric driving).
        boolean fromAutoAvailable = AutoPoseHandoff.available(AUTO_POSE_MAX_AGE_S);
        int choices = START_NAMES.length + (fromAutoAvailable ? 1 : 0);
        String[] startNames = java.util.Arrays.copyOf(START_NAMES, choices);
        double[] startX = java.util.Arrays.copyOf(START_X_CM, choices);
        double[] startY = java.util.Arrays.copyOf(START_Y_CM, choices);
        double[] startHeading = java.util.Arrays.copyOf(START_HEADING_DEG, choices);
        boolean[] startIsRed = java.util.Arrays.copyOf(START_IS_RED, choices);
        int startIndex = START_DEFAULT_INDEX;   // the bumpers choose it during INIT
        if (fromAutoAvailable) {
            startIndex = START_NAMES.length;
            startNames[startIndex] = String.format("FOLYTATÁS AZ AUTÓ UTÁN (%s, ahol az autó hagyta, %.0f s-a)",
                    AutoPoseHandoff.isRed() ? "PIROS" : "KÉK", AutoPoseHandoff.ageSeconds());
            startX[startIndex] = AutoPoseHandoff.xCm();
            startY[startIndex] = AutoPoseHandoff.yCm();
            startHeading[startIndex] = AutoPoseHandoff.headingDeg();
            startIsRed[startIndex] = AutoPoseHandoff.isRed();
        }
        String autoPoseNote = "";   // INIT telemetry: what happened to the auto's position
        if (odo.found()) {
            boolean continued = false;
            if (fromAutoAvailable) {
                // RIGHT AFTER AN AUTO: no reset, keep the Pinpoint's live position + heading (see AUTO_POSE_MAX_AGE_S).
                telemetry.addLine("Continuing from the auto: keeping the odometry's position, DON'T TOUCH THE ROBOT...");
                telemetry.update();
                continued = odo.continueWithoutReset(this, AutoPoseHandoff.correctionXCm(), AutoPoseHandoff.correctionYCm())
                        && Math.hypot(odo.xCm - AutoPoseHandoff.xCm(), odo.yCm - AutoPoseHandoff.yCm()) < AUTO_POSE_MATCH_CM
                        && Math.abs(AngleUnit.normalizeDegrees(odo.headingDeg - AutoPoseHandoff.headingDeg())) < AUTO_POSE_MATCH_DEG;
                if (continued) {
                    startX[startIndex] = odo.xCm;   // the live position is the newest one
                    startY[startIndex] = odo.yCm;
                    startHeading[startIndex] = odo.headingDeg;
                    autoPoseNote = "   Odometry NOT reset: it goes on exactly where the auto left it.";
                } else {
                    autoPoseNote = "   !! The odometry didn't match the auto's last position (robot switched off?): reset to that position.";
                }
            }
            if (!continued) {
                // FULL RESET: position 0, gyro recalibrated (only accepted if the robot stood still, see PinpointReset),
                // then Pedro is told "you are at the start position". THE ROBOT MUST STAND STILL NOW.
                telemetry.addLine("Resetting the odometry and calibrating the gyro, DON'T TOUCH THE ROBOT...");
                telemetry.update();
                odo.reset(this);
                odo.setFieldPoseCm(this, startX[startIndex], startY[startIndex], startHeading[startIndex]);
            }
        }
        // Which gyro the driving uses (see HEADING_FROM_PINPOINT). Chosen once here, so the heading never jumps
        // from one gyro to the other in the middle of a match.
        boolean headingFromPinpoint = HEADING_FROM_PINPOINT && odo.found();
        // "Away from the driver" as a field heading (set from the alliance at START). OPTIONS sets it again by hand: with
        // the Pinpoint we don't reset its heading (that would turn the odometry's X / Y too and break the field position);
        // we remember the field heading at OPTIONS and subtract it instead.
        double headingZeroDeg = 0;

        // ---- camera: AprilTag finder (camera UP): the aim and the distance / angle readout. The BioBuzz library
        // groups the tags into 4 clusters (one per basket / wall), and the SDK reports each cluster with its distance
        // and angles.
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
        // Our own automatic exposure + white balance (2026-12-10, teamcode/CameraAutoExposure): the webcam's own one
        // made the picture very dark and blue (lamps / white walls in view), so the tags were not found. It only
        // measures the picture (added FIRST), and corrects the camera's settings in update() every loop.
        CameraAutoExposure cameraExposure = new CameraAutoExposure();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .addProcessor(cameraExposure)
                .addProcessor(tagFinder)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                // Our webcam only offers 320x240 in MJPEG, not in the default YUY2 format.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .enableLiveView(CAMERA_LIVE_VIEW)
                .build();
        // The tag finder only runs while the camera is UP (CIRCLE switches it). Off during INIT (the camera servos get
        // no position until START); at START it goes on together with the camera (CAMERA_UP_AT_START).
        visionPortal.setProcessorEnabled(tagFinder, false);

        // ---- state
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
        GoToPose homeController = makeHomeController();

        boolean fastSpeed = START_IN_FAST;   // RIGHT BUMPER = SPEED 2 (full), LEFT BUMPER = precise (half)

        // Automatic shooting (RIGHT TRIGGER).
        ShotState shot = ShotState.IDLE;
        String shotNote = "";
        int shotCell = 0;                      // the cell it shoots into (CELL_NAMES), fixed during one shot
        ShotMap.load();
        ShotMap.Shot here = null;              // rpm / heading / chance for where the robot is now (null = no position)
        double[] zonePoint = null;             // the zone's nearest point {x, y, 1 = straight line free}; null = in the zone
        ElapsedTime zoneTimer = new ElapsedTime();
        double shotTargetHeading = 0;          // field heading the robot turns to
        boolean pushedOut = false;             // this shot was already in the zone and got pushed out of it
        double feedStartRpm = 0;               // the right rpm when the feeding (re)started
        GoToPose shotController = makeHomeController();   // same tuned gains as go home
        shotController.doneCm = SHOOT_ARRIVE_CM;
        shotController.doneDeg = AIM_DEG - 0.5;   // pushes on (HOME_TURN_KS) until clearly inside AIM_DEG
        ElapsedTime shotStepTimer = new ElapsedTime();     // time in the current step
        ElapsedTime shotTotalTimer = new ElapsedTime();    // time since RIGHT TRIGGER
        ElapsedTime aimedTimer = new ElapsedTime();        // AIMING: how long the robot has been still and aimed
        TagPositionFix tagFix = new TagPositionFix();      // AprilTag odometry correction (2026-12-16)
        boolean locatedThisShot = false;       // the correction runs once per shot
        ElapsedTime stillTimer = new ElapsedTime();        // LOCATING: how long the robot has been standing still
        ElapsedTime feedPulseTimer = new ElapsedTime();      // since the feeding (re)started: m3's pulses (2026-12-18)
        WheelHold m1Hold = new WheelHold();   // keeps the 3rd stage still when it isn't feeding (2026-12-18g)
        double feedSeconds = 0;                // feeding time done so far (pauses while pushed away don't count)
        double shotGoalX = Double.NaN, shotGoalY = Double.NaN;   // the point it drives toward now (HiveRoute)
        double shotClosestCm = Double.MAX_VALUE;   // RUNAWAY check: the closest the robot got to the spot in this drive
        double homeClosestCm = Double.MAX_VALUE;   // RUNAWAY check for go home
        ElapsedTime manualShootTimer = new ElapsedTime();  // DPAD UP: how long the feeding right here has been on
        long lastFeedNanos = System.nanoTime();
        // Loop speed counter ("loop" line in the telemetry): loops per second, and the slowest loop in that second.
        ElapsedTime loopRateTimer = new ElapsedTime();
        long lastLoopNanos = System.nanoTime();
        int loopsCounted = 0;
        double slowestLoopMs = 0;
        double shownLoopsPerSecond = 0;
        double shownSlowestLoopMs = 0;
        ElapsedTime homeTimer = new ElapsedTime();
        // m0 current readout (2026-12-15), read every INTAKE_CURRENT_READ_S.
        ElapsedTime intakeCurrentTimer = new ElapsedTime();
        double intakeAmps = 0;
        double intakePeakAmps = 0;   // highest since START
        double intakeCurrentReadMs = 0;   // how long the last current read took (it is not in the bulk read)
        BallCounter ballCounter = new BallCounter(true);   // ball count from m0's current; true = TWO + TWO (2026-12-31)
        boolean ballCountOn = BALL_COUNT_AT_START;     // DPAD RIGHT switches it
        boolean ballCountArmed = !BALL_COUNT_WAITS_FOR_FIRST_SHOT;   // false = waiting for the first shot / flush
        double flushStartS = Double.NaN;               // DPAD DOWN held since then (NaN = not held)
        int ballsBeforeFlush = 0;

        IntakeState intakeState = IntakeState.OFF;

        // INIT loop instead of a plain waitForStart(), so the odometry updates live while you push the robot by hand.
        // Nothing moves here.
        while (opModeInInit()) {
            readGamepad();   // DS gamepad (+ laptop gamepad through Panels, PC_GAMEPAD)
            // TELEMETRY_OFF (2026-12-07): help text and status lines, commented out so the screen stays short.
            // telemetry.addLine(CODE_VERSION);                                                                       // TELEMETRY_OFF
            // telemetry.addData("IMU initialized", imuOk);                                                           // TELEMETRY_OFF
            // telemetry.addLine("Left stick = drive / strafe, right stick = turn (field-centric + heading hold)");    // TELEMETRY_OFF
            // telemetry.addLine("TRIANGLE = turning mode NORMAL / POINT. OPTIONS = reset heading");                    // TELEMETRY_OFF
            // telemetry.addLine("CROSS = ball arm UP / DOWN (DOWN = intake spins). CIRCLE = camera DOWN / UP");         // TELEMETRY_OFF
            // telemetry.addLine("HOME (camera UP) = AprilTag aim. DPAD DOWN = intake, DPAD UP = shooting sequence");   // TELEMETRY_OFF
            // telemetry.addLine("SQUARE = drive back home (where the robot is now) by odometry");                      // TELEMETRY_OFF
            // START POSITION (2026-12-07j): LEFT / RIGHT BUMPER = previous / next. Nothing moves.
            // A new choice also tells Pedro "the robot is there now" (so the field view jumps there).
            boolean startChanged = false;
            if (pad.rightBumperWasPressed()) {
                startIndex = (startIndex + 1) % startNames.length;
                startChanged = true;
            }
            if (pad.leftBumperWasPressed()) {
                startIndex = (startIndex + startNames.length - 1) % startNames.length;
                startChanged = true;
            }
            // TRIANGLE (2026-12-08) = recalibrate the gyro + reset to the start position. THE ROBOT MUST STAND STILL.
            // Use it when the telemetry says the gyro creeps, or after pushing the robot around to test the odometry.
            if (pad.triangleWasPressed() && odo.found()) {
                telemetry.addLine("Recalibrating, DON'T TOUCH THE ROBOT...");
                telemetry.update();
                odo.reset(this);
                startChanged = true;
            }
            if (startChanged && odo.found()) {
                odo.setFieldPoseCm(this, startX[startIndex], startY[startIndex], startHeading[startIndex]);
            }
            String cameraProblem = cameraExposure.problemText();   // camera not working: what to do (2026-12-10)
            if (cameraProblem != null) {
                telemetry.addLine(cameraProblem);
            }
            telemetry.addLine("START POSITION (LB / RB = change):");
            telemetry.addLine(">> " + startNames[startIndex] + " <<");
            telemetry.addData("   field", String.format("X %.0f cm, Y %.0f cm, facing %.0f deg  (%s alliance)",
                    startX[startIndex], startY[startIndex], startHeading[startIndex],
                    startIsRed[startIndex] ? "RED" : "BLUE"));
            telemetry.addLine(startIndex >= START_NAMES.length
                    ? "   = where the AUTO left the robot. DON'T MOVE IT. (LB / RB = a start position instead)\n" + autoPoseNote
                    : "   Put the robot THERE, keep it still, TRIANGLE = recalibrate + reset to it.");
            // The odometry already works now: push the robot by hand to check the directions (watch the field view).
            odo.update();
            addOdometryTelemetry(odo);
            cameraExposure.update(visionPortal);   // already in INIT, so the picture is good by START
            telemetry.addData("camera", cameraExposure.statusText());
            odo.drawOnField(Double.NaN, 0, 0);
            telemetry.update();
            sleep(50);
        }
        // The shooter starts here (soft start); the speed controller runs every loop below.
        ElapsedTime shooterTimer = new ElapsedTime();
        lastShooterNanos = System.nanoTime();
        if (battery != null) {
            batteryVolts = battery.getVoltage();
        }
        // Ball arm UP. Right after an auto that left it DOWN (in the flower, 2026-12-12d) it stays DOWN: going UP there
        // caught the flower's top. CROSS raises it as usual once the robot has backed away.
        armDown = startIndex == START_NAMES.length && AutoPoseHandoff.armDown();
        setArm(armL, armR, armDown);
        cameraUp = CAMERA_UP_AT_START;       // camera UP (AprilTags) since 2026-12-07j
        setCamera(cameraL, cameraR, cameraUp);
        visionPortal.setProcessorEnabled(tagFinder, cameraUp);
        if (INTAKE_ON_AT_START) {
            intakeState = IntakeState.COLLECTING;   // the pickup spins from START
        }
        // Pedro already counts from the chosen start position (set at INIT), so nothing to do for the position here.
        boolean isRed = startIsRed[startIndex];
        double driverForwardDeg = isRed ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG;
        // Driving heading 0 = away from the driver. Pinpoint (field heading): heading - headingZeroDeg. REV IMU (reset at
        // INIT, so it reads 0 in the start direction): IMU yaw - headingZeroDeg.
        headingZeroDeg = headingFromPinpoint ? driverForwardDeg : driverForwardDeg - startHeading[startIndex];
        boolean drivingZeroFromOptions = false;   // true once OPTIONS has set "away from the driver" by hand
        AutoPoseHandoff.clear();   // used up: the next Main run starts from the START list again

        loopRateTimer.reset();
        lastLoopNanos = System.nanoTime();
        LoopProfiler loopMap = new LoopProfiler();   // LOOP MAP (2026-12-15): ms per part of the loop, robot log
        // FASTER LOOP (2026-12-15f): the last power sent to each drive motor (fl, fr, rl, rr) and shooter motor.
        double[] driveSent = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        double[] shooterSent = new double[shooters.length];
        java.util.Arrays.fill(shooterSent, Double.NaN);
        ElapsedTime telemetryTimer = new ElapsedTime();
        while (opModeIsActive()) {
            loopMap.loopStart();   // LOOP MAP
            loopCount++;
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();   // fresh hub values for this loop (MANUAL bulk reads)
            }

            // Loop speed: how long the last loop took, and loops per second (shown once a second).
            long nowNanos = System.nanoTime();
            slowestLoopMs = Math.max(slowestLoopMs, (nowNanos - lastLoopNanos) / 1e6);
            lastLoopNanos = nowNanos;
            loopsCounted++;
            if (loopRateTimer.seconds() >= 1.0) {
                shownLoopsPerSecond = loopsCounted / loopRateTimer.seconds();
                shownSlowestLoopMs = slowestLoopMs;
                loopsCounted = 0;
                slowestLoopMs = 0;
                loopRateTimer.reset();
            }

            readGamepad();   // DS gamepad (+ laptop gamepad through Panels, PC_GAMEPAD). Read the buttons after this.
            boolean homePressed = pad.psWasPressed();   // HOME / PS button. Read each button once per loop
            boolean flushHeld = pad.dpad_down;   // FLUSH while held (2026-12-11)
            boolean upTapped = pad.dpadUpWasPressed();
            boolean rightTapped = pad.dpadRightWasPressed();   // ball counter on / off (2026-12-15)
            boolean optionsPressed = pad.optionsWasPressed();
            boolean trianglePressed = pad.triangleWasPressed();
            boolean crossPressed = pad.crossWasPressed();
            boolean circlePressed = pad.circleWasPressed();
            // boolean leftBumperPressed = gamepad1.leftBumperWasPressed();    // RPM_ADJUST (temporary): shooter - 50 rpm
            // boolean rightBumperPressed = gamepad1.rightBumperWasPressed();  // RPM_ADJUST (temporary): shooter + 50 rpm
            boolean squarePressed = pad.squareWasPressed();   // GO_HOME (temporary): drive back to the INIT spot
            boolean rightBumperPressed = pad.rightBumperWasPressed();   // SPEED 2 (full power)
            boolean leftBumperPressed = pad.leftBumperWasPressed();     // precise (half power)
            boolean shootPressed = pad.rightTriggerWasPressed();        // automatic shooting
            boolean cancelPressed = pad.leftTriggerWasPressed();        // cancel the shooting

            loopMap.mark("gamepad");   // LOOP MAP
            // ------------------------------------------------ odometry: where the robot is on the field (Pedro)
            // odo.xCm / yCm / headingDeg = FIELD position (cm, deg, heading + = counterclockwise), counted by Pedro from
            // the start position. Read first: the driving below uses its heading.
            odo.update();
            // Usable for the automatic drives: found, reset OK at INIT, not stuck on garbled reads.
            boolean odometryOk = odo.ok();

            // OPTIONS = HEADING RESET for the driving: point the robot straight AWAY FROM YOU (the way you look from your
            // driver station onto the field), then press OPTIONS. From then on "forward" on the left stick (and "up" in
            // POINT turning) is that direction. You don't need to know how the robot started. Only the driving's zero
            // changes: the odometry's field position / heading (automatic shooting, go home) is not touched.
            // (It did nothing from 2026-12-08 to 12-11 with PC_GAMEPAD on, see readGamepad.)
            if (optionsPressed) {
                gamepad1.rumble(300);   // short buzz = reset done
            }
            if (pad.options) {
                if (headingFromPinpoint) {
                    headingZeroDeg = odo.headingDeg;   // "away from the driver" = the way the robot faces now
                } else {
                    imu.resetYaw();
                    headingZeroDeg = 0;
                }
                holding = false;       // the old held heading means nothing after a reset
                pointTurning = false;   // ...and neither does an old POINT direction
                drivingZeroFromOptions = true;
            }

            loopMap.mark("odometry (Pinpoint)");   // LOOP MAP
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
                // Up = look for AprilTags. A tilted-down camera can't see them, so the aim stops.
                visionPortal.setProcessorEnabled(tagFinder, cameraUp);
                if (tagAim) {
                    tagAim = false;
                    tagNote = "stopped (camera moved)";
                }
            }

            // The driving's heading: 0 = away from the driver (from the alliance at START, or set by OPTIONS),
            // + = counterclockwise.
            double headingDeg;
            double turnRateDeg;   // how fast the robot turns, deg/s, + = counterclockwise
            if (headingFromPinpoint) {
                headingDeg = AngleUnit.normalizeDegrees(odo.headingDeg - headingZeroDeg);
                turnRateDeg = odo.turnRateDegPerS;
            } else {
                headingDeg = AngleUnit.normalizeDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) - headingZeroDeg);
                turnRateDeg = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
            }

            // ------------------------------------------------ speed mode (bumpers)
            if (rightBumperPressed && !fastSpeed) {
                fastSpeed = true;
                gamepad1.rumble(300);    // short buzz = SPEED 2
            } else if (leftBumperPressed && fastSpeed) {
                fastSpeed = false;
                gamepad1.rumble(800);    // long buzz = precise
            }
            double stickScale = fastSpeed ? FAST_SPEED : PRECISE_SPEED;
            double heading = Math.toRadians(headingDeg);

            // ------------------------------------------------ intake / shooting right here (DPAD)
            // DPAD UP = feed the balls right where the robot is, ON until DPAD UP is pressed again (or LEFT TRIGGER),
            // then back to pickup (2026-12-11; it used to stop by itself after 5 s). Not while the automatic shooting runs.
            // DPAD DOWN (held) = FLUSH, handled at the intake motors below. (It no longer switches the pickup off.)
            if (upTapped && shot == ShotState.IDLE) {
                if (intakeState == IntakeState.SHOOTING) {
                    intakeState = IntakeState.COLLECTING;   // DPAD UP again: stop
                    gamepad1.rumble(300);
                } else {
                    intakeState = IntakeState.SHOOTING;
                    manualShootTimer.reset();
                }
            }
            if (intakeState == IntakeState.SHOOTING && cancelPressed) {
                intakeState = IntakeState.COLLECTING;   // LEFT TRIGGER: stop, back to pickup
                gamepad1.rumble(300);
            }
            // DPAD RIGHT = ball counter on / off (2026-12-15). Off = m0 always picks up, like before (if the count is
            // wrong in a match). On again = it counts from 0 (the robot should be empty then).
            if (rightTapped) {
                ballCountOn = !ballCountOn;
                ballCountArmed = true;   // switched on by hand = count from now
                ballCounter.reset(getRuntime());
                gamepad1.rumble(ballCountOn ? 300 : 1000);
            }

            loopMap.mark("buttons / servos / heading");   // LOOP MAP
            // ------------------------------------------------ shooter wheels
            // RPM_ADJUST (temporary, commented out 2026-12-07): the bumpers change the target speed by RPM_ADJUST_STEP.
            // (Out of date since 2026-12-07k: the bumpers are the speed modes now, and our own controller only needs
            //  shooterTargetRpm changed, no setVelocity. Rewrite it before using it again.)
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
            // Our speed controller (2026-12-07k): soft start, then HOLD between shots and AGGRESSIVE only while the
            // balls are fed (2026-12-11, see SHOOTER_SPINUP_S at the top). The feeding state is the one the intake
            // code further down set in the previous loop (a few ms old).
            boolean shooterShooting = intakeState == IntakeState.SHOOTING || shot == ShotState.FEEDING || shot == ShotState.AIMING;
            long shooterNow = System.nanoTime();
            double shooterDt = Math.min(0.1, (shooterNow - lastShooterNanos) / 1e9);
            lastShooterNanos = shooterNow;
            // THE RPM FOR THIS PLACE (2026-12-31, ShotMap). Outside the zone: the rpm of the zone's nearest point, because
            // that is where the next shot will be. DPAD UP (shooting right here) gets this place's own rpm.
            double wantedRpm = SHOOTER_RPM;
            if (!odometryOk) {
                here = null;
            } else {
                if (shot == ShotState.IDLE) {
                    shotCell = ShotMap.chooseCell(isRed, odo.xCm, odo.yCm);
                    if (zoneTimer.seconds() > ZONE_LOOK_S) {
                        zoneTimer.reset();
                        zonePoint = ShotMap.canShootHere(shotCell, odo.xCm, odo.yCm, ShotMap.ZONE_CHANCE) ? null
                                : ShotMap.nearestZonePoint(shotCell, odo.xCm, odo.yCm);
                    }
                }
                here = ShotMap.at(shotCell, odo.xCm, odo.yCm);
                boolean goingToZone = shot == ShotState.DRIVING || (shot == ShotState.IDLE && intakeState != IntakeState.SHOOTING);
                double mapRpm = goingToZone && zonePoint != null
                        ? ShotMap.at(shotCell, zonePoint[0], zonePoint[1]).rpm : here.rpm;
                wantedRpm = Double.isNaN(mapRpm) ? SHOOTER_RPM : Range.clip(mapRpm, MAP_RPM_MIN, MAP_RPM_MAX);
            }
            double rpmStep = RPM_CHANGE_PER_S * shooterDt;
            shooterTargetRpm += Range.clip(wantedRpm - shooterTargetRpm, -rpmStep, rpmStep);
            boolean rpmRight = true;   // every wheel close enough to the rpm this place needs (set in the loop below)
            if (battery != null && voltageTimer.seconds() > SHOOTER_VOLTAGE_READ_S) {
                batteryVolts = battery.getVoltage();
                voltageTimer.reset();
            }
            double voltageFix = 12.0 / Math.max(batteryVolts, 8.0);   // weaker battery = a bit more power
            // Soft start: the target grows from 0 to SHOOTER_RPM in SHOOTER_SPINUP_S, then stays there the whole match.
            double spinupShare = Math.min(1.0, shooterTimer.seconds() / SHOOTER_SPINUP_S);
            double shooterGoalRpm = shooterTargetRpm * spinupShare;
            double[] shooterRpm = new double[shooters.length];
            boolean shooterAtSpeed = true;
            for (int i = 0; i < shooters.length; i++) {
                double tps = Math.abs(shooterEncoders[i].getVelocity());   // via mec0's encoder port (2026-12-08)
                shooterRpm[i] = tps / shooterTicksPerRev * 60.0;
                // Encoder check (fixed 2026-12-11, see SHOOTER_NO_SPEED_SECONDS): only a LASTING "no speed" counts,
                // and a real speed reading brings the speed control back.
                if (!SHOOTER_FULL_POWER && shooterTimer.seconds() > SHOOTER_ENCODER_CHECK_SECONDS) {
                    if (shooterRpm[i] < 0.1 * shooterGoalRpm) {
                        shooterLowSeconds[i] += shooterDt;
                    } else {
                        shooterLowSeconds[i] = 0;
                    }
                    if (!shooterNoEncoder[i] && shooterLowSeconds[i] >= SHOOTER_NO_SPEED_SECONDS) {
                        // No speed reading for a while: no encoder. Plain power instead of letting the controller floor it.
                        shooterNoEncoder[i] = true;
                        shooterEncoderSwitches++;
                        RobotLog.ww("ShootAnywhere", "shooter %s: NO SPEED READING for %.1f s (reads %.0f rpm, goal %.0f) -> plain power. Battery %.1f V",
                                shooterNames[i], shooterLowSeconds[i], shooterRpm[i], shooterGoalRpm, batteryVolts);
                    } else if (shooterNoEncoder[i] && shooterRpm[i] > SHOOTER_ENCODER_BACK_SHARE * shooterGoalRpm) {
                        // The encoder reads a real speed again: back to the speed control.
                        shooterNoEncoder[i] = false;
                        shooterI[i] = 0;
                        shooterEncoderSwitches++;
                        RobotLog.ww("ShootAnywhere", "shooter %s: speed reading is back (%.0f rpm) -> speed control again",
                                shooterNames[i], shooterRpm[i]);
                    }
                }
                double power;
                if (SHOOTER_FULL_POWER) {
                    power = spinupShare;                                    // full power, reached slowly
                } else if (shooterNoEncoder[i]) {
                    power = SHOOTER_KF * shooterGoalRpm * SHOOTER_GEAR_RATIO * voltageFix;   // plain power, no control
                } else {
                    double errorRpm = shooterGoalRpm - shooterRpm[i];      // + = too slow
                    double feedforward = SHOOTER_KF * shooterGoalRpm * SHOOTER_GEAR_RATIO * voltageFix;
                    if (shooterShooting && errorRpm > SHOOTER_FULL_POWER_BELOW_RPM) {
                        power = 1.0;   // a ball took energy out: everything the motor has (I part waits meanwhile)
                    } else {
                        double kp = shooterShooting ? SHOOTER_HARD_KP : shooterSpunUp ? SHOOTER_HOLD_KP : SHOOTER_SOFT_KP;
                        double ki = shooterShooting ? SHOOTER_HARD_KI : shooterSpunUp ? SHOOTER_HOLD_KI : SHOOTER_SOFT_KI;
                        shooterI[i] = Range.clip(shooterI[i] + ki * errorRpm * shooterDt, -SHOOTER_I_LIMIT, SHOOTER_I_LIMIT);
                        power = feedforward + kp * errorRpm + shooterI[i];
                    }
                }
                // Never brakes (no negative power). Sent only when it moved by SHOOTER_POWER_SEND_STEP (2026-12-15f).
                shooterSent[i] = sendPower(shooters[i], Range.clip(power, 0.0, 1.0), shooterSent[i],
                        SHOOTER_POWER_SEND_STEP);
                if (shooterNoEncoder[i]
                        || Math.abs(shooterRpm[i] - shooterTargetRpm) > SHOOTER_READY_TOLERANCE * shooterTargetRpm) {
                    shooterAtSpeed = false;
                }
                if (shooterNoEncoder[i] || Math.abs(shooterRpm[i] - wantedRpm) > AIM_RPM) {
                    rpmRight = false;
                }
            }
            // From the first time it reaches the full speed: soft start over, HOLD gains from now on
            // (3 s after the soft start at the latest, in case it never gets quite there with the gentle gains).
            if (!shooterSpunUp && spinupShare >= 1.0
                    && (shooterAtSpeed || shooterTimer.seconds() > SHOOTER_SPINUP_S + 3.0)) {
                shooterSpunUp = true;
                shooterSpunUpSeconds = shooterTimer.seconds();   // how long the spin-up really took (telemetry + log)
                RobotLog.ii("ShootAnywhere", "shooter %s after %.2f s (ramp %.2f s)",
                        shooterAtSpeed ? "AT SPEED" : "NOT at speed, gave up waiting", shooterSpunUpSeconds, SHOOTER_SPINUP_S);
            }

            double rightX = pad.right_stick_x;
            double rightY = -pad.right_stick_y;   // the gamepad says "up" is negative, so flip it: up = +
            // NORMAL mode: the driver turns with the right stick's left / right.
            boolean driverTurning = !pointTurnMode && Math.abs(rightX) > 0.1;
            // POINT mode: the right stick is pushed far enough to choose a direction.
            boolean driverPointing = pointTurnMode && Math.hypot(rightX, rightY) > POINT_STICK_MIN;
            boolean driverUsingSticks = driverTurning || driverPointing
                    || Math.hypot(pad.left_stick_x, pad.left_stick_y) > 0.1;

            // The driver's stick powers, scaled by the speed mode (SPEED 2 = up to 1.0, precise = up to 0.5).
            double y = -pad.left_stick_y * stickScale;
            double x = pad.left_stick_x * stickScale;
            double turn = pointTurnMode ? 0 : rightX * stickScale;   // POINT mode works out its turn power further down
            double driveHeading = heading;   // field-centric while the driver is in control
            boolean autoTurning = false;     // an automatic job (tag aim, go home) decides the turn power this loop

            loopMap.mark("shooter");   // LOOP MAP
            // ------------------------------------------------ AprilTag aim (camera UP + HOME)
            // Only turns the robot toward the tags; the left stick still drives (x, y stay the driver's).
            if (homePressed && shot == ShotState.IDLE) {   // (ignored while the automatic shooting runs)
                if (tagAim) {
                    tagAim = false;
                    tagNote = "stopped";
                } else if (!cameraUp) {
                    tagNote = "camera is DOWN (CIRCLE = camera UP first)";
                } else if (!driverTurning && !driverPointing) {
                    tagAim = true;
                    tagNote = "";
                }
            }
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

            loopMap.mark("AprilTags");   // LOOP MAP
            // ------------------------------------------------ GO_HOME (temporary): SQUARE drives back to the INIT spot
            if (squarePressed && shot == ShotState.IDLE) {   // (ignored while the automatic shooting runs)
                if (goingHome) {
                    goingHome = false;
                    homeNote = "stopped";
                } else if (!odometryOk) {
                    homeNote = "can't: odometry not ready";
                    gamepad1.rumble(1000);
                } else {
                    goingHome = true;
                    homeController.reset();   // no old speed from an earlier drive
                    homeClosestCm = Double.MAX_VALUE;
                    homeTimer.reset();
                    homeNote = "";
                    tagAim = false;   // only one automatic job at a time
                }
            }
            if (goingHome && (driverUsingSticks || !odometryOk || tagAim || homeTimer.seconds() > HOME_TIMEOUT_S)) {
                goingHome = false;
                homeNote = driverUsingSticks ? "cancelled by driver" : !odometryOk ? "stopped: odometry lost"
                        : tagAim ? "stopped (HOME)" : "stopped: took too long";
                gamepad1.rumble(driverUsingSticks ? 200 : 1000);
            }
            if (goingHome) {
                // The shared GoToPose controller (tuned with experimental/GoHomeTuner): home = the start position
                // (where the robot was at INIT), in field coordinates. Its outputs are in the robot's own frame.
                boolean arrived = homeController.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                        startX[startIndex], startY[startIndex], startHeading[startIndex]);
                homeClosestCm = Math.min(homeClosestCm, homeController.distanceCm);
                driveHeading = 0;   // x / y below are in the robot's own frame
                pointTurning = false;
                boolean runaway = homeController.distanceCm > homeClosestCm + RUNAWAY_CM;
                if (arrived || runaway) {
                    goingHome = false;
                    homeNote = arrived ? "arrived home"
                            : "RUNAWAY STOP: it got farther from home instead of closer. The odometry doesn't match how the robot moves (pod direction / heading wrong?)";
                    gamepad1.rumble(arrived ? 300 : 1500);
                    x = 0;
                    y = 0;
                    turn = 0;
                } else {
                    y = homeController.forwardPower;
                    x = homeController.rightPower;        // the drive's x is + = right
                    turn = homeController.clockwisePower; // the drive's turn is + = clockwise
                }
                autoTurning = goingHome;   // heading hold stays out of the way while driving home
            }

            // ------------------------------------------------ SHOOTING FROM ANYWHERE: RIGHT TRIGGER (LEFT TRIGGER = cancel)
            // See "SHOOTING FROM ANYWHERE" at the top for the steps. Everything is in field coordinates (Pedro's odometry).
            if (shootPressed && shot == ShotState.IDLE) {
                if (!odometryOk || here == null) {
                    shotNote = "can't: odometry not ready (DPAD UP = shoot right here)";
                    gamepad1.rumble(1000);
                } else {
                    zonePoint = ShotMap.canShootHere(shotCell, odo.xCm, odo.yCm, ShotMap.ZONE_CHANCE) ? null
                            : ShotMap.nearestZonePoint(shotCell, odo.xCm, odo.yCm);
                    shot = zonePoint == null ? ShotState.AIMING : ShotState.DRIVING;
                    shotController.reset();
                    shotStepTimer.reset();
                    shotTotalTimer.reset();
                    aimedTimer.reset();
                    feedSeconds = 0;
                    locatedThisShot = false;
                    shotClosestCm = Double.MAX_VALUE;
                    shotGoalX = Double.NaN;
                    pushedOut = false;
                    shotNote = "";
                    goingHome = false;   // only one automatic job at a time
                    tagAim = false;
                    if (intakeState == IntakeState.SHOOTING) {
                        intakeState = IntakeState.COLLECTING;   // a DPAD UP feeding ends here
                    }
                }
            }
            if (shot != ShotState.IDLE) {
                String stopNote = null;    // set = the shooting ends this loop
                boolean stopBad = false;   // true = long buzz (something went wrong)
                if (cancelPressed) {
                    stopNote = "cancelled (LEFT TRIGGER)";
                } else if (!odometryOk || here == null) {
                    stopNote = "stopped: odometry lost";
                    stopBad = true;
                } else if (shotTotalTimer.seconds() > SHOOT_TOTAL_TIMEOUT_S) {
                    stopNote = "gave up: took too long (state " + shot + ")";
                    stopBad = true;
                } else if (shot != ShotState.DRIVING && here.chance < ShotMap.LEAVE_CHANCE) {
                    // Pushed (or corrected by the AprilTags) out of the zone: back to its nearest point.
                    zonePoint = ShotMap.nearestZonePoint(shotCell, odo.xCm, odo.yCm);
                    shot = ShotState.DRIVING;
                    shotController.reset();
                    shotStepTimer.reset();
                    shotGoalX = Double.NaN;
                    pushedOut = true;
                    gamepad1.rumble(200);
                }

                if (stopNote == null && shot == ShotState.DRIVING) {
                    // Straight to the point if nothing is in the way, else around the HIVE's end (HiveRoute).
                    double[] goal = zonePoint[2] > 0 ? zonePoint
                            : HiveRoute.next(isRed, odo.xCm, odo.yCm, zonePoint[0], zonePoint[1]);
                    if (goal[0] != shotGoalX || goal[1] != shotGoalY) {
                        shotGoalX = goal[0];
                        shotGoalY = goal[1];
                        shotClosestCm = Double.MAX_VALUE;   // another point to drive to: the runaway check starts again
                    }
                    shotTargetHeading = AngleUnit.normalizeDegrees(
                            ShotMap.at(shotCell, zonePoint[0], zonePoint[1]).headingDeg - SHOOTER_DIRECTION_DEG);
                    shotController.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                            goal[0], goal[1], shotTargetHeading);
                    boolean atPoint = goal[0] == zonePoint[0] && goal[1] == zonePoint[1]
                            && shotController.distanceCm < SHOOT_ARRIVE_CM;   // the exact heading comes in AIMING
                    shotClosestCm = Math.min(shotClosestCm, shotController.distanceCm);
                    if (atPoint || ShotMap.canShootHere(shotCell, odo.xCm, odo.yCm, ShotMap.TARGET_CHANCE)) {
                        shot = ShotState.AIMING;   // in the zone: stop here
                        zonePoint = null;
                        shotStepTimer.reset();
                        aimedTimer.reset();
                    } else if (shotController.distanceCm > shotClosestCm + (pushedOut ? PUSHED_RUNAWAY_CM : RUNAWAY_CM)) {
                        // Getting FARTHER from the point while driving to it: the odometry doesn't match the real motion.
                        stopNote = "RUNAWAY STOP: it got farther from the zone instead of closer. The odometry doesn't match how the robot moves (pod direction / heading wrong?)";
                        stopBad = true;
                    } else if (shotStepTimer.seconds() > SHOOT_DRIVE_TIMEOUT_S) {
                        stopNote = "gave up: couldn't get into the shooting zone";
                        stopBad = true;
                    }
                } else if (stopNote == null) {
                    // AIMING, LOCATING, FEEDING: the heading always follows the place. The target position is where the
                    // robot IS, so nothing pulls it back after a push; the controller only brakes the movement.
                    if (!Double.isNaN(here.headingDeg)) {
                        shotTargetHeading = AngleUnit.normalizeDegrees(here.headingDeg - SHOOTER_DIRECTION_DEG);
                    }
                    shotController.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                            odo.xCm, odo.yCm, shotTargetHeading);
                    double offDeg = Math.abs(shotController.headingErrorDeg);
                    if (shot == ShotState.AIMING) {
                        boolean aimed = offDeg < AIM_DEG && Math.abs(odo.turnRateDegPerS) < AIM_TURN_DEG_PER_S
                                && shotController.speedCmPerS < AIM_SPEED_CM_PER_S;
                        if (!aimed) {
                            aimedTimer.reset();
                        } else if (!locatedThisShot && cameraUp && TagPositionFix.isCalibrated()
                                && tagsInPicture(shotCell, odo.xCm, odo.yCm, odo.headingDeg)) {
                            shot = ShotState.LOCATING;   // first check with the AprilTags where we really are
                            shotStepTimer.reset();
                            stillTimer.reset();
                            tagFix.start();
                            tagFinder.getFreshDetections();   // throw away the picture from before
                        } else if (rpmRight || aimedTimer.seconds() > SHOOTER_SPEED_WAIT_S) {
                            RobotLog.ii("ShootAnywhere", "feeding from X %.0f Y %.0f, heading %.1f (goal %.1f), %.0f rpm (goal %.0f), chance %.0f %%",
                                    odo.xCm, odo.yCm, odo.headingDeg, shotTargetHeading, shooterRpm[0], wantedRpm, here.chance * 100);
                            shot = ShotState.FEEDING;
                            feedStartRpm = wantedRpm;
                            lastFeedNanos = System.nanoTime();
                        }
                    } else if (shot == ShotState.LOCATING) {
                        if (shotController.speedCmPerS > TagPositionFix.STILL_CM_PER_S
                                || Math.abs(odo.turnRateDegPerS) > TagPositionFix.STILL_DEG_PER_S) {
                            stillTimer.reset();
                        }
                        List<AprilTagDetection> fresh = tagFinder.getFreshDetections();
                        if (fresh != null && stillTimer.seconds() > TagPositionFix.SETTLE_S) {
                            tagFix.addPicture(fresh, shotCell, odo);
                        }
                        double lookS = shotStepTimer.seconds();
                        if (tagFix.enough() || lookS > TagPositionFix.MAX_LOOK_S || !cameraUp
                                || (lookS > TagPositionFix.NO_TAG_GIVE_UP_S && tagFix.pictures() == 0)) {
                            if (tagFix.finish(odo)) {
                                shotController.reset();   // the position jumped: that is not a speed
                            }
                            RobotLog.ii("ShootAnywhere", "AprilTag correction at %s after %.2f s: %s", CELL_NAMES[shotCell], lookS,
                                    tagFix.note);
                            locatedThisShot = true;
                            shot = ShotState.AIMING;   // heading + rpm for the corrected place
                            shotStepTimer.reset();
                            aimedTimer.reset();
                        }
                    } else if (shot == ShotState.FEEDING) {
                        long now = System.nanoTime();
                        feedSeconds += (now - lastFeedNanos) / 1e9;
                        lastFeedNanos = now;
                        if (feedSeconds >= SHOOT_SECONDS) {
                            stopNote = "done";
                        } else if (offDeg > PAUSE_DEG || shotController.speedCmPerS > PAUSE_SPEED_CM_PER_S
                                || Math.abs(wantedRpm - feedStartRpm) > PAUSE_RPM_CHANGE) {
                            shot = ShotState.AIMING;   // pushed: no new ball until it stands still and is aimed again
                            shotStepTimer.reset();
                            aimedTimer.reset();
                            gamepad1.rumble(200);
                        }
                    }
                }

                if (stopNote != null) {
                    shot = ShotState.IDLE;
                    shotNote = stopNote;
                    intakeState = IntakeState.COLLECTING;   // back to pickup
                    gamepad1.rumble(stopBad ? 1000 : 300);
                    x = 0;
                    y = 0;
                    turn = 0;
                } else {
                    y = shotController.forwardPower;
                    x = shotController.rightPower;          // the drive's x is + = right
                    turn = shotController.clockwisePower;   // the drive's turn is + = clockwise
                }
                driveHeading = 0;      // x / y are in the robot's own frame
                pointTurning = false;
                autoTurning = true;    // heading hold stays out of the way
            }

            loopMap.mark("go home + auto shoot");   // LOOP MAP
            // ------------------------------------------------ intake motors (after the shooting decided what it needs)
            boolean feeding = intakeState == IntakeState.SHOOTING || shot == ShotState.FEEDING;
            if (!feeding || flushHeld) {
                feedPulseTimer.reset();   // every feeding starts with a full push of m3
            }
            double m0Power = 0;   // 1st stage
            double m3Power = 0;   // 2nd stage
            double m1Power = 0;   // 3rd stage: 0 = no job, it holds its place (m1Hold below)
            if (flushHeld) {
                m0Power = FLUSH_POWER;   // FLUSH (DPAD DOWN held): all three backwards, wins over everything
                m3Power = FLUSH_POWER;
                m1Power = FLUSH_POWER;
            } else if (feeding) {
                m0Power = M0_SHOOT_POWER;   // shooting: all three stages (wins over everything else)
                m3Power = m3FeedPower(feedPulseTimer.seconds());   // pulses: 0.3 s on, 0.1 s stop
                m1Power = M1_SHOOT_POWER;
            } else if (shot == ShotState.LOCATING) {
                m0Power = 0;   // m0 shakes the camera: paused while the AprilTags are read
            } else if (ARM_DOWN_RUNS_INTAKE && armDown) {
                m0Power = ARM_DOWN_INTAKE_POWER;   // arm DOWN: the intake spins by itself
            } else if (intakeState == IntakeState.COLLECTING || shot != ShotState.IDLE) {
                m0Power = INTAKE_POWER;     // pickup: the 1st stage (the 2nd stands still, the 3rd holds its place)
            }
            loopMap.mark("intake logic");   // LOOP MAP
            // m0's current, 10x a second (INTAKE_CURRENT_READ_S; not in the bulk read, each read is a hub trip).
            boolean freshIntakeAmps = false;
            if (intakeCurrentTimer.seconds() >= INTAKE_CURRENT_READ_S) {
                long readStart = System.nanoTime();
                intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
                intakeCurrentReadMs = (System.nanoTime() - readStart) / 1e6;
                intakePeakAmps = Math.max(intakePeakAmps, intakeAmps);
                intakeCurrentTimer.reset();
                freshIntakeAmps = true;
            }
            loopMap.mark("m0 current read");   // LOOP MAP
            // BALL COUNTER (new method 2026-12-18): only while m0 is picking up (inward). When ball 2 is in, m3
            // pulls once for 0.3 s; at 4 balls m0 stops (FULL). Shooting / long flush / off = 0 balls, counts again later.
            // m1 (3rd stage) is never touched here.
            double nowS = getRuntime();
            if (!flushHeld) {
                flushStartS = Double.NaN;
            } else if (Double.isNaN(flushStartS)) {
                flushStartS = nowS;
                ballsBeforeFlush = ballCounter.count();
            }
            if (feeding || flushHeld) {
                ballCountArmed = true;   // the robot is being emptied: from now on the count is right (2026-12-15g)
            }
            if (ballCountOn && ballCountArmed && !flushHeld && !feeding && m0Power > 0) {
                ballCounter.update(nowS, freshIntakeAmps, intakeAmps);
                m0Power = ballCounter.m0Power(m0Power);
                m3Power = ballCounter.m3Power();   // 0, except the one short pull when ball 2 is in
            } else if (ballCountOn && ballCountArmed && shot == ShotState.LOCATING) {
                // m0 only paused: keep the count (its start-up current afterwards is not counted).
                if (ballCounter.state() != BallCounter.State.FULL) {
                    ballCounter.startCounting(nowS, ballCounter.count());
                }
            } else if (ballCountOn && flushHeld && !feeding && nowS - flushStartS < FLUSH_EMPTIES_S) {
                ballCounter.startCounting(nowS, Math.min(ballsBeforeFlush, BallCounter.FULL_COUNT - 1));   // short flush
            } else {
                ballCounter.reset(nowS);
            }
            if (ballCounter.changed()) {
                BallCounter.State bs = ballCounter.state();
                if (bs == BallCounter.State.FULL) {
                    gamepad1.rumble(300);    // short buzz = full, intake stopped
                }
                if (bs != BallCounter.State.SETTLING) {
                    RobotLog.ii("ShootAnywhere", "ball counter: %s, count %d, baseline %.2f A, decided on %.2f A, now %.2f A, battery %.2f V",
                            bs, ballCounter.count(), ballCounter.baselineAmps(), ballCounter.decidedAmps(), intakeAmps, batteryVolts);
                }
            }
            // Straight to the motors (the PowerRamp soft start was removed on 2026-12-08).
            intake.setPower(m0Power);
            intake2.setPower(m3Power);
            int m1Position = intake3.getCurrentPosition();   // from the bulk read, costs nothing
            if (feeding || flushHeld) {
                if (m1Hold.holding()) {
                    RobotLog.ii("ShootAnywhere", "m1 hold: %s", m1Hold.statusText());
                }
                intake3.setPower(m1Hold.drive(m1Power, m1Position, getRuntime()));
            } else {
                intake3.setPower(m1Hold.hold(m1Position, getRuntime()));
            }

            loopMap.mark("ball counter + intake motors");   // LOOP MAP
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

            // Straight to the wheels (the PowerRamp soft start was removed on 2026-12-08: it made driving laggy), but
            // only when a power moved by DRIVE_POWER_SEND_STEP (2026-12-15f: each send is ~2 ms of hub time).
            driveSent[0] = sendPower(frontLeft, fl, driveSent[0], DRIVE_POWER_SEND_STEP);
            driveSent[1] = sendPower(frontRight, fr, driveSent[1], DRIVE_POWER_SEND_STEP);
            driveSent[2] = sendPower(rearLeft, rl, driveSent[2], DRIVE_POWER_SEND_STEP);
            driveSent[3] = sendPower(rearRight, rr, driveSent[3], DRIVE_POWER_SEND_STEP);

            loopMap.mark("drive (turning / hold / motors)");   // LOOP MAP
            // Camera exposure / white balance (2026-12-10): corrected every loop (outside the telemetry timer).
            cameraExposure.update(visionPortal);
            loopMap.mark("camera exposure");   // LOOP MAP
            // TELEMETRY (text, DS + Panels send, field view) only every TELEMETRY_PERIOD_S (2026-12-15f).
            if (telemetryTimer.seconds() >= TELEMETRY_PERIOD_S) {
                telemetryTimer.reset();
                // ------------------------------------------------ telemetry: ONLY shooter, AprilTags, odometry
                // Everything else is commented out (TELEMETRY_OFF, 2026-12-07). Remove the "//" to show a line again.
                // telemetry.addLine(CODE_VERSION);                                                                       // TELEMETRY_OFF
                // String intakeText = intakeState == IntakeState.SHOOTING ? "SHOOTING (DPAD UP = end)"                   // TELEMETRY_OFF
                //         : intakeState == IntakeState.COLLECTING ? "COLLECTING (DPAD DOWN = stop)"                      // TELEMETRY_OFF
                //         : armDown ? "COLLECTING (arm is DOWN)" : "off (DPAD DOWN = collect, DPAD UP = shoot)";         // TELEMETRY_OFF
                // telemetry.addData("intake", intakeText);                                                               // TELEMETRY_OFF
                // telemetry.addData("turning", pointTurnMode ? "POINT (TRIANGLE = normal)" : "NORMAL (TRIANGLE = point)");// TELEMETRY_OFF
                // telemetry.addData("heading", String.format("%.0f deg%s", headingDeg,                                   // TELEMETRY_OFF
                //         pointTurning ? String.format(", turning to %.0f", pointTargetDeg)                              // TELEMETRY_OFF
                //                 : holding ? String.format(", holding %.0f", holdHeadingDeg) : ""));                    // TELEMETRY_OFF
                // double armPos = armDown ? ARM_DOWN : ARM_UP;                                                           // TELEMETRY_OFF
                // telemetry.addData("ball arm", String.format("%s (sR %.2f, sL %.2f) (CROSS = switch)",                  // TELEMETRY_OFF
                //         armDown ? "DOWN" : "UP", armPos, armPos + ARM_SL_OFFSET));                                     // TELEMETRY_OFF
                // double cameraPos = cameraUp ? CAMERA_UP : CAMERA_DOWN;                                                 // TELEMETRY_OFF
                // telemetry.addData("camera", String.format("%s (s2R %.2f, s2L %.2f) (CIRCLE = switch)",                 // TELEMETRY_OFF
                //         cameraUp ? "UP" : "DOWN", cameraPos, cameraPos + CAMERA_S2L_OFFSET));                          // TELEMETRY_OFF

                // Loop speed (2026-12-07): how many times a second the whole loop runs (more = quicker reactions),
                // and the slowest single loop in the last second.
                String cameraProblem = cameraExposure.problemText();   // camera not working: what to do (2026-12-10)
                if (cameraProblem != null) {
                    telemetry.addLine(cameraProblem);
                }
                telemetry.addData("loop", String.format("%.0f per second (slowest %.0f ms)", shownLoopsPerSecond, shownSlowestLoopMs));

                // Shooter speed.
                StringBuilder shooterText = new StringBuilder();
                for (int i = 0; i < shooters.length; i++) {
                    shooterText.append(String.format("%s %.0f rpm%s   ", shooterNames[i], shooterRpm[i],
                            shooterNoEncoder[i] ? " (NO SPEED READING! plain power, comes back by itself)" : ""));
                }
                if (shooterEncoderSwitches > 0) {
                    // Tells us it happened even if it already came back (the details are in the robot log).
                    shooterText.append(String.format("[encoder dropped out / came back %d x]  ", shooterEncoderSwitches));
                }
                if (SHOOTER_FULL_POWER) {
                    shooterText.append("FULL POWER");
                } else {
                    shooterText.append(String.format("target %.0f  %s  [%s]", shooterTargetRpm,
                            shooterAtSpeed ? "AT SPEED" : "spinning up / recovering",
                            shooterShooting ? "shooting: aggressive"
                                    : shooterSpunUp ? String.format("hold; at speed after %.1f s", shooterSpunUpSeconds)
                                    : String.format("soft start %.0f rpm", shooterGoalRpm)));
                    // if (RPM_ADJUST_ENABLED) {                                                                                 // RPM_ADJUST
                    //     shooterText.append("  (LB = -" + (int) RPM_ADJUST_STEP + ", RB = +" + (int) RPM_ADJUST_STEP + ")");   // RPM_ADJUST
                    // }                                                                                                       // RPM_ADJUST
                }
                telemetry.addData("shooter", shooterText.toString());

                // 1st intake stage (m0) current (2026-12-15, read at the intake motors) + the ball counter.
                telemetry.addData("intake m0 current", String.format("%.2f A  (peak %.2f A)  battery %.1f V  [read %.1f ms]",
                        intakeAmps, intakePeakAmps, batteryVolts, intakeCurrentReadMs));
                telemetry.addData("balls", ballCountOn && !ballCountArmed ? "not counting until the first shot (balls from before)"
                        : ballCountOn ? ballCounter.statusText(getRuntime()) + "  (DPAD RIGHT = counter off)"
                        : "counter OFF, intake always picks up  (DPAD RIGHT = on)");

                telemetry.addData("3rd intake (m1)", m1Hold.statusText());

                // Automatic shooting + speed mode (2026-12-07j).
                String shotText;
                if (shot == ShotState.IDLE) {
                    shotText = intakeState == IntakeState.SHOOTING
                            ? String.format("SHOOTING RIGHT HERE for %.0f s (DPAD UP or LT = stop)", manualShootTimer.seconds())
                            : (shotNote.isEmpty() ? "ready" : shotNote) + " (RT = shoot)";
                } else {
                    shotText = String.format("%s -> %s, %s%.1f deg off, fed %.1f / %.0f s (LT = cancel)",
                            shot, CELL_NAMES[shotCell],
                            shot == ShotState.DRIVING ? String.format("%.0f cm to go, ", shotController.distanceCm) : "",
                            shotController.headingErrorDeg, feedSeconds, SHOOT_SECONDS);
                }
                telemetry.addData("auto shoot", shotText);
                telemetry.addData("from here", here == null ? "position unknown, fixed rpm"
                        : String.format("%.0f %% -> %s, %.0f rpm, %.0f deg%s", here.chance * 100, CELL_NAMES[shotCell], here.rpm,
                                here.headingDeg, zonePoint == null ? "  IN THE ZONE"
                                        : String.format("  (RT drives to X %.0f Y %.0f first)", zonePoint[0], zonePoint[1])));
                telemetry.addData("speed", fastSpeed ? "SPEED 2 (full)  (LB = precise)" : "PRECISE (half)  (RB = SPEED 2)");
                if (flushHeld) {
                    telemetry.addData("intake", "FLUSH: all stages backwards (let go of DPAD DOWN = normal)");
                }

                // AprilTags.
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

                // Odometry (Pedro) + the start position it counts from.
                telemetry.addData("start", startNames[startIndex]);
                // Which way the left stick's "forward" drives (2026-12-12, to spot a wrong field-centric zero at once).
                telemetry.addData("stick forward", drivingZeroFromOptions
                        ? "set by OPTIONS (the way the robot faced when it was pressed)"
                        : isRed ? "away from the RED wall (field +X)" : "away from the BLUE wall (field -X)");
                telemetry.addData("AprilTag correction", tagFix.note);
                addOdometryTelemetry(odo);
                if (HEADING_FROM_PINPOINT && !headingFromPinpoint) {
                    telemetry.addData("heading from", "REV IMU (no Pinpoint found)");
                }
                String homeText = goingHome
                        ? String.format("DRIVING HOME, %.0f cm to go (SQUARE = stop)", homeController.distanceCm)
                        : (homeNote.isEmpty() ? "ready" : homeNote) + " (SQUARE = drive home)";
                telemetry.addData("go home", homeText);
                loopMap.mark("telemetry text");   // LOOP MAP
                telemetry.addData("camera", cameraExposure.statusText());
                telemetry.addData("loop map", loopMap.shortText() + "  (details: robot log, tag LoopMap)");
                telemetry.update();
                loopMap.mark("telemetry send (DS + Panels)");   // LOOP MAP

                // Live field view on Panels: the robot, and the target while an automatic drive runs.
                if (shot == ShotState.DRIVING) {
                    odo.drawOnField(zonePoint[0], zonePoint[1], shotTargetHeading);
                } else if (shot != ShotState.IDLE) {
                    odo.drawOnField(odo.xCm, odo.yCm, shotTargetHeading);
                } else if (goingHome) {
                    odo.drawOnField(startX[startIndex], startY[startIndex], startHeading[startIndex]);
                } else {
                    odo.drawOnField(Double.NaN, 0, 0);
                }
                loopMap.mark("Panels field");   // LOOP MAP
            }
        }

        cameraExposure.restoreCameraAuto(visionPortal);   // the next OpMode gets the camera's own automatic back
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

    // Turn power that moves the tag group to the picture's center.
    // The PID restarts fresh if it wasn't used in the previous loop, so old values don't carry over.
    double aimTurn(double aimErrorPx) {
        if (lastAimLoop != loopCount - 1) {
            aimPid.reset();
        }
        lastAimLoop = loopCount;
        if (Math.abs(aimErrorPx) < AIM_TOLERANCE_PX) {
            return 0;
        }
        // Target right of center (+ error) needs a clockwise turn, which is + turn power, so no sign flip.
        double turn = aimPid.update(aimErrorPx) + Math.signum(aimErrorPx) * AIM_MIN_POWER;
        return Range.clip(turn, -MAX_AIM_TURN_POWER, MAX_AIM_TURN_POWER);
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

    // Which of TAG_GROUP_NAMES a detection is (-1 = not one of the field's tag groups).
    static int tagGroupIndex(AprilTagDetection detection) {
        if (!(detection instanceof AprilTagClusterDetection)) {
            return -1;
        }
        String name = ((AprilTagClusterDetection) detection).metadata.name;
        for (int g = 0; g < TAG_GROUP_NAMES.length; g++) {
            if (TAG_GROUP_NAMES[g].equals(name)) {
                return g;
            }
        }
        return -1;
    }

    // Odometry lines for the telemetry (2026-12-08, Pedro): field position, how far each pod rolled since the reset
    // (for checking directions and cm with a tape measure, without any heading math), warnings.
    void addOdometryTelemetry(PedroOdometry odo) {
        if (!odo.found()) {
            telemetry.addData("odometry", "NOT FOUND: add \"" + PINPOINT_NAME
                    + "\" (goBILDA Pinpoint) to the DS config, Expansion Hub I2C bus 1");
            return;
        }
        telemetry.addData("field pos (Pedro)", String.format("X %.1f cm  Y %.1f cm  heading %.1f deg  [%s, fw v%d]",
                odo.xCm, odo.yCm, odo.headingDeg, odo.status, odo.firmware));
        // Pod travel since the reset: push straight FORWARD 100 cm -> X pod +100, Y pod ~0. Push LEFT 100 cm -> Y pod
        // +100, X pod ~0. Counts are since the reset too, with the pod direction applied (2026-12-08; the Pinpoint's
        // own raw counters count from power-on and ignore the direction setting). 100 cm = about 19,900 counts.
        telemetry.addData("pods since reset", String.format("X pod (forward) %.1f cm  Y pod (left) %.1f cm   [counts %d / %d]",
                odo.podXCm(), odo.podYCm(), odo.podXCountsSinceReset(), odo.podYCountsSinceReset()));
        telemetry.addData("gyro calibration", PinpointReset.lastMessage);
        if (odo.drifting()) {
            telemetry.addLine(String.format("!! GYRO CREEPS %.2f deg/s while standing still: the robot will turn slowly by "
                    + "itself. Keep it still, %s", odo.driftDegPerS,
                    opModeInInit() ? "press TRIANGLE (recalibrate)." : "then STOP, INIT again without touching it."));
        }
        if (odo.badReadsInARow >= PedroOdometry.BAD_READS_IN_A_ROW_LIMIT) {
            telemetry.addLine("!! ODOMETRY STUCK (garbled reads in a row): check the Pinpoint cable");
        } else if (odo.badReads > 0) {
            telemetry.addData("odometry bad reads", odo.badReads + " (cable / static; a few are harmless)");
        }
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
}
