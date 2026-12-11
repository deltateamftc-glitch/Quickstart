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

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Final.MainTeleOp;
import org.firstinspires.ftc.teamcode.CameraAutoExposure;
import org.firstinspires.ftc.teamcode.GoToPose;
import org.firstinspires.ftc.teamcode.PedroOdometry;
import org.firstinspires.ftc.teamcode.PinpointReset;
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
// WHAT "Auto kamerával" DOES (the team's drawing of 2026-12-10, red side, start PIROS 1 = B1):
//   1) Drives to the first shooting spot (red: (65, 68) cm, 45 deg, the team's first spot, again since 2026-12-11) and shoots into the
//      HIVE cell that starts tipped UP (FIRST_CELL: red C3, blue D4).
//   2) TIP CHECK with the camera: after the shot it watches that cell's AprilTag group. If it can't see the tags any
//      more, the HIVE has tipped over (that cell went down, the other one is up now).
//   3) Picks up the 4 pollen of our GARDEN. Game manual 10.3.1: they stand in a LINE along the audience wall, starting
//      in the A1 corner (the red GARDEN tape, 58 cm long). So the robot does NOT go into the corner at 45 deg any more:
//      it lines up with the row (intake toward the red wall, its side along the audience wall), drives slowly along
//      the row into the corner, waits, and backs out the same way. Only m0 (the front intake stage) spins; arm UP.
//   4) Shoots again: TIPPED = drives up along the red wall (the drawn line) to the far shooting spot and shoots into the
//      far cell (C4), which is up now. NOT tipped = goes back to the first spot and shoots into the same cell again.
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
//     (same list as Main: KÉK 1, KÉK 2, PIROS 1, PIROS 2), TRIANGLE = recalibrate. Nothing moves during INIT.
//   - START: shooter spins up (same soft start + speed controller as Main), ball arm UP, camera UP, intake (m0) on.
//   - Driving: the shared GoToPose controller with Main's tuned HOME_* gains, on Pedro's field position (cm, deg).
//     (Pedro's own path follower is not tuned yet, so we don't use it.)
//   - Shooting: all three intake stages feed the balls to the shooter (Main's powers), while the robot holds its spot.
//
// Safety (same idea as Main): a drive step that can't reach its target in time, a "RUNAWAY" (getting 30 cm farther from
// the target than it has been) or lost odometry stops the whole auto, and the robot stands still.
@Autonomous(name = "Auto kamerával", group = "Auto", preselectTeleOp = "Main TeleOp")
public class MainAuto extends LinearOpMode {

    static final String CODE_VERSION = "MAIN AUTO 2026-12-10h: camera / no camera versions, garden row pickup, park, new spot";

    // true = "Auto kamerával" (tip check with the camera, second shot); MainAutoNoCamera returns false.
    protected boolean useCamera() {
        return true;
    }

    // ---------------------------------------------------------------- the auto's own numbers (tune these)
    // Cells are counted in the RED view: 0 = the cell on our GARDEN's side (red C3 audience / blue D4 far), 1 = the
    // other one (red C4 / blue D3). Cell 0 starts tipped UP for both alliances (point-symmetric field).
    static final int FIRST_CELL = 0;
    static final double SHOOT_SECONDS = 4.0;        // feeding time per shot (Main: 5 s)
    static final double SHOOTER_SPEED_WAIT_S = 3.0; // a shot waits at most this long for "AT SPEED" (the soft start
                                                    // takes 3.5 s, the first shot comes ~2 s after START)
    static final double TIP_CHECK_DELAY_S = 0.5;    // after the shot: let the last ball land first...
    static final double TIP_CHECK_S = 1.0;          // ...then watch the cell's tags this long. Not seen at all = TIPPED.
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
    // On the way to the FAR spot / to park: pass through this point (the drawn line along the red wall, away from the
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
    static final double ARM_DOWN = 0.14;
    static final double CAMERA_S2L_OFFSET = 0.03;
    static final double CAMERA_UP = 0.27;   // same as Main (0.30 until 2026-12-11: looked too far up)

    static final double INTAKE_POWER = 0.7;     // m0 while collecting
    static final double M0_SHOOT_POWER = 0.7;   // feeding the shooter: all three stages
    static final double M3_SHOOT_POWER = 1.0;   // full power since 2026-12-11 (balls jammed side by side at 0.7)
    static final double M1_SHOOT_POWER = 1.0;   // 0.5 until 12-10, 0.7 until 12-11, now full (same as Main)
    static final DcMotorSimple.Direction M0_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M3_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction M1_DIRECTION = DcMotorSimple.Direction.REVERSE;

    static final double SHOOTER_RPM = 2550;
    static final double SHOOTER_GEAR_RATIO = 1.0;
    static final double MOTOR_ENCODER_TICKS_PER_REV = 28;
    static final double MOTOR_MAX_RPM = 6000;
    static final double SHOOTER_SPINUP_S = 3.5;
    static final double SHOOTER_KF = 1.0 / MOTOR_MAX_RPM;
    static final double SHOOTER_SOFT_KP = 0.0005;
    static final double SHOOTER_SOFT_KI = 0.0005;
    static final double SHOOTER_HARD_KP = 0.003;
    static final double SHOOTER_HARD_KI = 0.002;
    static final double SHOOTER_FULL_POWER_BELOW_RPM = 100;
    static final double SHOOTER_I_LIMIT = 0.3;
    static final double SHOOTER_VOLTAGE_READ_S = 0.5;
    static final DcMotorSimple.Direction M2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final String SHOOTER_ENCODER_MOTOR = "mec0";   // the shooter's encoder is in mec0's port (see Main)
    static final double SHOOTER_ENCODER_CHECK_SECONDS = 1.5;
    static final double SHOOTER_READY_TOLERANCE = 0.03;

    // Start positions: the SAME list as Main (KÉK 1, KÉK 2, PIROS 1, PIROS 2). Keep them equal to Main's START_*.
    static final String[] START_NAMES = {
            "KÉK 1: közönség felőli fal, F1 sarok (eleje a pálya felé)",
            "KÉK 2: kék oldalfal, F3 (a töltőzóna és a virág között, eleje a pálya közepe felé)",
            "PIROS 1: közönség felőli fal, B1 (a kert mellett, eleje a pálya felé)",
            "PIROS 2: piros oldalfal, A4 (a virág és a töltőzóna között, eleje a pálya közepe felé)"};
    static final boolean[] START_IS_RED = {false, false, true, true};
    static final double[] START_X_CM = {335.3, 342.9, 91.4, 22.9};
    static final double[] START_Y_CM = {22.9, 152.4, 22.9, 213.4};
    static final double[] START_HEADING_DEG = {90, 180, 90, 0};
    static final int START_DEFAULT_INDEX = 2;   // PIROS 1 (the drawing's start)

    // Shooting spots: the SAME as Main's SPOT_* (index = alliance * 2 + cell: 0 red audience, 1 red far, 2 blue
    // audience, 3 blue far). aim = the direction the balls must fly (field heading, deg).
    static final String[] SPOT_NAMES = {"red, audience cell (C3)", "red, far cell (C4)",
            "blue, audience cell (D3)", "blue, far cell (D4)"};
    // 2026-12-10h: new spot from the team's drawing (red audience (57, 81) / 38 deg, was (65, 68) / 45 deg).
    // 2026-12-11: after trying (37, 60) / 34 deg too, the team chose the FIRST spot again: (65, 68) / 45 deg.
    static final double[] SPOT_X_CM = {65, 65, 300.8, 300.8};
    static final double[] SPOT_Y_CM = {68, 297.8, 68, 297.8};
    static final double[] SPOT_AIM_DEG = {45, -45, 135, -135};
    // The AprilTag group under each cell (same index): the tip check watches these.
    static final String[] SPOT_TAG_GROUP = {"RED AUDIENCE", "RED SCORING", "BLUE AUDIENCE", "BLUE SCORING"};
    // Which way the balls leave the robot, from its FRONT (0 = over the front, 180 = over the back).
    // Same as Main's SHOOTER_DIRECTION_DEG (still unchecked there).
    static final double SHOOTER_DIRECTION_DEG = 0;

    // Camera / AprilTags (copies of Main's).
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_WIDTH = 320;
    static final int CAMERA_HEIGHT = 240;
    static final double TAG_LENS_FX = 290;
    static final double TAG_LENS_FY = 290;
    static final float TAG_DECIMATION = 1;

    // ---------------------------------------------------------------- driving
    static final double FIELD_CM = 365.76;            // the field is 12 ft = 365.76 cm wide
    static final double ARRIVE_CM = 2.0;              // a STOP point: arrived when closer than this...
    static final double ARRIVE_DEG = 1.5;             // ...within this angle, and standing still
    static final double PASS_CM = 10.0;               // a PASS-THROUGH point: closer than this = go on to the next step
    static final double RUNAWAY_CM = 30;              // see Main's RUNAWAY_CM

    // ---------------------------------------------------------------- the steps of the path
    enum Kind { DRIVE, DRIVE_TO_SHOT, SHOOT, TIP_CHECK, WAIT, ARM, INTAKE }

    static class Step {
        Kind kind;
        String name;
        double x, y, heading;   // DRIVE: target in field cm / deg (written for RED, mirrored for blue)
        boolean pass;           // DRIVE: true = pass through (don't stop there)
        boolean push;           // DRIVE: true = it may not get there (pushing into a wall): time up = just go on
        double maxPower;        // DRIVE: top drive power (0 = Main's HOME_DRIVE_MAX)
        double seconds;         // DRIVE: time limit; SHOOT: feeding time; WAIT: time
        boolean on;             // ARM: true = DOWN; INTAKE: true = on; DRIVE_TO_SHOT: true = the NEXT shot (after the tip check)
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
    // else the same cell again. Going to the far spot it passes WALL_VIA first (the drawn line).
    void driveToShot(boolean next, double timeoutS) {
        Step s = add(Kind.DRIVE_TO_SHOT, next ? "to the next shooting spot" : "to the first shooting spot");
        s.on = next;
        s.seconds = timeoutS;
    }

    void shoot(double seconds) {
        add(Kind.SHOOT, "shoot").seconds = seconds;
    }

    void tipCheck() {
        add(Kind.TIP_CHECK, "tip check (camera)");
    }

    void waitFor(double seconds) {
        add(Kind.WAIT, "wait").seconds = seconds;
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
        // 1) first shooting spot, shoot into the cell that starts UP, then (camera) look whether the HIVE tipped
        driveToShot(false, 7.0);   // 7 s: from a blue audience start it is ~2.6 m to the blue D4 spot
        shoot(SHOOT_SECONDS);
        if (camera) {
            tipCheck();
        }
        // 2) the 4 pollen of our GARDEN, in a row along the audience wall from the A1 corner. Line up with the row
        //    (intake toward the red wall), drive slowly along it into the corner, wait, back out the same way.
        //    Only m0 (the front, outermost intake stage) spins inward; the arm stays UP (only needed at the flower).
        intake(true);
        driveTo("garden: line up with the row", GARDEN_APPROACH_X, GARDEN_APPROACH_Y, GARDEN_HEADING, 3.0);
        driveTo("garden: down next to the wall", GARDEN_APPROACH_X, GARDEN_ROW_Y, GARDEN_HEADING, 2.0);
        Step sweep = driveTo("garden: along the row (pickup)", GARDEN_END_X, GARDEN_ROW_Y, GARDEN_HEADING, GARDEN_SWEEP_S);
        sweep.push = true;
        sweep.maxPower = GARDEN_SWEEP_POWER;
        waitFor(PICKUP_WAIT_S);
        Step back = driveTo("garden: back out", GARDEN_BACK_X, GARDEN_BACK_Y, GARDEN_HEADING, 3.0);
        back.pass = true;
        if (camera) {
            // 3) the next shot: the far spot (up along the red wall) if the HIVE tipped, else the first spot again
            driveToShot(true, 7.0);
            shoot(SHOOT_SECONDS);
        } else {
            // 3) no camera = we can't know whether the HIVE tipped: PARK in our loading zone instead (5 points)
            parkStepIndex = path.size();
            Step via = driveTo("park: along the red wall", WALL_VIA_X, WALL_VIA_Y, PARK_HEADING, 4.0);
            via.pass = true;
            driveTo("park: in the loading zone", PARK_X, PARK_Y, PARK_HEADING, 4.0);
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
        DcMotor intake = hardwareMap.get(DcMotor.class, "m0");
        DcMotor intake2 = hardwareMap.get(DcMotor.class, "m3");
        DcMotor intake3 = hardwareMap.get(DcMotor.class, "m1");
        intake.setDirection(M0_DIRECTION);
        intake2.setDirection(M3_DIRECTION);
        intake3.setDirection(M1_DIRECTION);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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
        boolean shooterAggressive = false;
        boolean shooterNoEncoder = false;

        setServoPair(armL, armR, ARM_UP, ARM_SL_OFFSET);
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
        boolean viaPhase = false;            // DRIVE_TO_SHOT to the far spot: first the WALL_VIA point
        // The spot the robot holds while shooting / waiting (the last drive target it reached).
        double holdX = 0, holdY = 0, holdHeading = 0;
        boolean holdActive = false;
        double shootFed = 0;
        boolean shootFeeding = false;
        long lastFeedNanos = System.nanoTime();
        // Shooting cell + tip check.
        int shotCell = FIRST_CELL;           // in the red view: 0 = the cell on our garden's side, 1 = the other (spotIndex)
        boolean tipped = false;
        boolean tipChecked = false;
        boolean tagSeenBeforeShot = false;   // the cell's tags were seen while driving there / shooting
        boolean tagSeenInCheck = false;
        String tipNote = "not checked yet";
        String status = "running";
        boolean finished = false;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            odo.update();
            boolean odometryOk = odo.ok();
            Set<String> groupsSeen = camera ? tagGroupsSeen(tagFinder) : new HashSet<String>();

            // ------------------------------------------------ shooter speed controller (Main's, soft start + aggressive)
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
            if (!shooterNoEncoder && shooterTimer.seconds() > SHOOTER_ENCODER_CHECK_SECONDS
                    && shooterRpm < 0.1 * shooterGoalRpm) {
                shooterNoEncoder = true;
            }
            double feedforward = SHOOTER_KF * shooterGoalRpm * SHOOTER_GEAR_RATIO * voltageFix;
            double shooterPower;
            if (shooterNoEncoder) {
                shooterPower = feedforward;
            } else {
                double errorRpm = shooterGoalRpm - shooterRpm;
                if (shooterAggressive && errorRpm > SHOOTER_FULL_POWER_BELOW_RPM) {
                    shooterPower = 1.0;
                } else {
                    double kp = shooterAggressive ? SHOOTER_HARD_KP : SHOOTER_SOFT_KP;
                    double ki = shooterAggressive ? SHOOTER_HARD_KI : SHOOTER_SOFT_KI;
                    shooterI = Range.clip(shooterI + ki * errorRpm * shooterDt, -SHOOTER_I_LIMIT, SHOOTER_I_LIMIT);
                    shooterPower = feedforward + kp * errorRpm + shooterI;
                }
            }
            shooter.setPower(Range.clip(shooterPower, 0.0, 1.0));
            boolean shooterAtSpeed = !shooterNoEncoder
                    && Math.abs(shooterRpm - SHOOTER_RPM) <= SHOOTER_READY_TOLERANCE * SHOOTER_RPM;
            if (!shooterAggressive && spinupShare >= 1.0
                    && (shooterAtSpeed || shooterTimer.seconds() > SHOOTER_SPINUP_S + 3.0)) {
                shooterAggressive = true;
            }

            // ------------------------------------------------ the path, step by step
            int spot = spotIndex(isRed, shotCell);   // the current shooting spot / cell (SPOT_* index)
            double forward = 0, right = 0, clockwise = 0;
            boolean feeding = false;
            boolean drivingNow = false;
            // Running out of time (no-camera version): skip what is left and go park, so the 5 points are not lost.
            if (!finished && parkStepIndex >= 0 && stepIndex < parkStepIndex
                    && autoTimer.seconds() > PARK_LATEST_START_S) {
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
                if (!stepStarted) {
                    stepStarted = true;
                    stepTimer.reset();
                    controller.reset();
                    closestCm = Double.MAX_VALUE;
                    shootFed = 0;
                    shootFeeding = false;
                    tagSeenInCheck = false;
                    if (step.kind == Kind.DRIVE) {
                        targetX = step.x;
                        targetY = step.y;
                        targetHeading = step.heading;
                    } else if (step.kind == Kind.DRIVE_TO_SHOT) {
                        // Which cell: the first shot = FIRST_CELL; the next = the other one if the HIVE tipped.
                        if (step.on && tipped) {
                            shotCell = 1 - shotCell;
                        }
                        tipped = false;
                        tipChecked = false;
                        tagSeenBeforeShot = false;
                        spot = spotIndex(isRed, shotCell);
                        targetX = SPOT_X_CM[spot];
                        targetY = SPOT_Y_CM[spot];
                        targetHeading = AngleUnit.normalizeDegrees(SPOT_AIM_DEG[spot] - SHOOTER_DIRECTION_DEG);
                        // Going to the far spot from below: along the red (blue) wall, through WALL_VIA (the drawing).
                        // (Y in the red view: blue is turned 180 deg, so its "below" is FIELD_CM - Y.)
                        viaPhase = shotCell == 1 && (isRed ? odo.yCm : FIELD_CM - odo.yCm) < WALL_VIA_Y;
                    }
                }
                boolean stepDone = false;
                String fail = null;
                switch (step.kind) {
                    case DRIVE:
                    case DRIVE_TO_SHOT: {
                        if (!odometryOk) {
                            fail = "odometry lost";
                            break;
                        }
                        drivingNow = true;
                        double gx = targetX, gy = targetY, gh = targetHeading;
                        if (step.kind == Kind.DRIVE_TO_SHOT && viaPhase) {
                            gx = isRed ? WALL_VIA_X : FIELD_CM - WALL_VIA_X;
                            gy = isRed ? WALL_VIA_Y : FIELD_CM - WALL_VIA_Y;
                        }
                        controller.driveMax = step.maxPower > 0 ? step.maxPower : MainTeleOp.HOME_DRIVE_MAX;
                        controller.doneCm = ARRIVE_CM;
                        controller.doneDeg = ARRIVE_DEG;
                        boolean arrived = controller.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                                gx, gy, gh);
                        closestCm = Math.min(closestCm, controller.distanceCm);
                        boolean passing = step.pass || (step.kind == Kind.DRIVE_TO_SHOT && viaPhase);
                        if (passing) {
                            arrived = controller.distanceCm < PASS_CM;
                        }
                        if (step.kind == Kind.DRIVE_TO_SHOT && groupsSeen.contains(SPOT_TAG_GROUP[spot])) {
                            tagSeenBeforeShot = true;
                        }
                        if (arrived && step.kind == Kind.DRIVE_TO_SHOT && viaPhase) {
                            viaPhase = false;              // past the wall point: now to the spot itself
                            closestCm = Double.MAX_VALUE;  // the runaway check starts again for the new target
                            forward = controller.forwardPower;
                            right = controller.rightPower;
                            clockwise = controller.clockwisePower;
                        } else if (arrived) {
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
                                holdActive = false;    // and don't keep pushing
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
                        if (groupsSeen.contains(SPOT_TAG_GROUP[spot])) {
                            tagSeenBeforeShot = true;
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
                    case TIP_CHECK: {
                        // Wait TIP_CHECK_DELAY_S (the last ball lands), then watch the cell's tags for TIP_CHECK_S.
                        // Not seen at all in that time = the cell went DOWN = the HIVE tipped.
                        double t = stepTimer.seconds();
                        if (t >= TIP_CHECK_DELAY_S && groupsSeen.contains(SPOT_TAG_GROUP[spot])) {
                            tagSeenInCheck = true;
                        }
                        if (t >= TIP_CHECK_DELAY_S + TIP_CHECK_S) {
                            // TIPPED only if the tags WERE seen before / during the shot and are gone now. Never seen
                            // at all = we can't tell (camera can't see them from here): count it as NOT tipped, so the
                            // robot shoots into the same cell again (2026-12-10: a too dark picture always said "tipped").
                            tipped = tagSeenBeforeShot && !tagSeenInCheck;
                            tipChecked = true;
                            if (!tagSeenBeforeShot) {
                                tipNote = "CAN'T TELL: " + SPOT_TAG_GROUP[spot] + " tags were never seen from this spot (camera angle / picture?) -> same cell again";
                            } else if (tipped) {
                                tipNote = "TIPPED (" + SPOT_TAG_GROUP[spot] + " tags gone) -> next shot into the other cell";
                            } else {
                                tipNote = "not tipped (" + SPOT_TAG_GROUP[spot] + " tags still seen) -> next shot into the same cell";
                            }
                            stepDone = true;
                        }
                        break;
                    }
                    case WAIT:
                        stepDone = stepTimer.seconds() >= step.seconds;
                        break;
                    case ARM:
                        setServoPair(armL, armR, step.on ? ARM_DOWN : ARM_UP, ARM_SL_OFFSET);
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

            // ------------------------------------------------ intake / feeding
            intake.setPower(feeding ? M0_SHOOT_POWER : intakeOn ? INTAKE_POWER : 0);
            intake2.setPower(feeding ? M3_SHOOT_POWER : 0);
            intake3.setPower(feeding ? M1_SHOOT_POWER : 0);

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
                        step.kind == Kind.DRIVE_TO_SHOT ? " (" + SPOT_NAMES[spot] + (viaPhase ? ", via the wall" : "") + ")" : ""));
                if (drivingNow) {
                    telemetry.addData("   to go", String.format("%.0f cm, %.1f deg", controller.distanceCm, controller.headingErrorDeg));
                } else if (step.kind == Kind.SHOOT) {
                    telemetry.addData("   fed", shootFeeding ? String.format("%.1f / %.1f s", shootFed, step.seconds)
                            : "waiting for the shooter (AT SPEED)");
                }
            } else {
                telemetry.addData("auto", status);
            }
            if (camera) {
                telemetry.addData("tip check", tipNote);
                telemetry.addData("tags seen", groupsSeen.isEmpty() ? "none" : String.join(", ", groupsSeen));
                cameraExposure.update(visionPortal);
                telemetry.addData("camera", cameraExposure.statusText());
            }
            telemetry.addData("shooter", String.format("%.0f rpm (target %.0f) %s%s", shooterRpm, SHOOTER_RPM,
                    shooterAtSpeed ? "AT SPEED" : "spinning up", shooterNoEncoder ? " (NO ENCODER! plain power)" : ""));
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

    // The names of the AprilTag groups the camera sees now ("RED AUDIENCE", ...). With the BioBuzz library the SDK
    // reports tags 30-45 only as whole groups (clusters), see Main's findTagTarget.
    static Set<String> tagGroupsSeen(AprilTagProcessor finder) {
        Set<String> seen = new HashSet<>();
        for (AprilTagDetection detection : finder.getDetections()) {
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
