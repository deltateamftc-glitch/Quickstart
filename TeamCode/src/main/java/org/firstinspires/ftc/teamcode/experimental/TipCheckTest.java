package org.firstinspires.ftc.teamcode.experimental;

import android.util.Size;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.CameraAutoExposure;
import org.firstinspires.ftc.teamcode.Final.MainTeleOp;
import org.firstinspires.ftc.teamcode.GoToPose;
import org.firstinspires.ftc.teamcode.PedroOdometry;
import org.firstinspires.ftc.teamcode.PinpointReset;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;

// BILLENÉS KAMERA TESZT (2026-12-11b): measures what the camera can see for Main Auto's tip check, so its numbers
// (TIP_* in MainAuto) can be calibrated. Uses the SAME camera setup, camera angle, check spot and look timing as the auto.
//
// INIT: like the auto: Pinpoint reset + gyro calibration (ROBOT STILL), LB / RB = start position. Nothing moves.
// After START:
//   LEFT STICK = drive (robot frame, half power), RIGHT STICK left / right = turn.
//   SQUARE     = drive by itself to the auto's tip check spot (TIP_CHECK_*); any stick stops it.
//   CIRCLE     = one tip check exactly like the auto (intake paused, settle, look TIP_LOOK_S, but always the full
//                time so you see the hit rate); the result goes into the list on screen and into the robot log.
//   CROSS      = intake (m0) on / off: compare the "seen %" with it on and off (it shakes the camera).
//   TRIANGLE   = shooter on / off (plain power, about the auto's speed): does it shake the camera too?
//   DPAD UP / DOWN = camera angle +/- 0.01 (the auto uses MainAuto.CAMERA_UP; write down the best number).
// The screen shows every tag group in the last 1 s: how many % of the pictures showed it, distance, bearing (+ = left),
// elevation, and how many % of the group's tags were found.
@TeleOp(name = "Billenés kamera teszt", group = "Test")
public class TipCheckTest extends LinearOpMode {

    static final double DRIVE_POWER = 0.5;
    static final double WINDOW_S = 1.0;      // the live "seen %" is counted over this long
    static final int RESULTS_KEPT = 6;

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // mec0's encoder port = the shooter's encoder

        DcMotor intake = hardwareMap.get(DcMotor.class, "m0");
        intake.setDirection(MainAuto.M0_DIRECTION);
        DcMotor shooter = hardwareMap.get(DcMotor.class, "m2");
        shooter.setDirection(MainAuto.M2_DIRECTION);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        Servo armL = hardwareMap.get(Servo.class, "sL");
        Servo armR = hardwareMap.get(Servo.class, "sR");
        armL.setDirection(Servo.Direction.REVERSE);
        armR.setDirection(Servo.Direction.FORWARD);
        Servo cameraL = hardwareMap.get(Servo.class, "s2L");
        Servo cameraR = hardwareMap.get(Servo.class, "s2R");
        cameraL.setDirection(Servo.Direction.REVERSE);
        cameraR.setDirection(Servo.Direction.FORWARD);

        // ---- camera: the same as Main Auto
        AprilTagProcessor tagFinder = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setLensIntrinsics(MainAuto.TAG_LENS_FX, MainAuto.TAG_LENS_FY,
                        MainAuto.CAMERA_WIDTH / 2.0, MainAuto.CAMERA_HEIGHT / 2.0)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .setDrawAxes(false)
                .setSuppressCalibrationWarnings(true)
                .build();
        tagFinder.setDecimation(MainAuto.TAG_DECIMATION);
        CameraAutoExposure cameraExposure = new CameraAutoExposure();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .addProcessor(cameraExposure)
                .addProcessor(tagFinder)
                .setCameraResolution(new Size(MainAuto.CAMERA_WIDTH, MainAuto.CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCamera(hardwareMap.get(WebcamName.class, MainAuto.WEBCAM_NAME))
                .enableLiveView(false)
                .build();

        // ---- odometry, start position (same list as the auto)
        PedroOdometry odo = new PedroOdometry(this);
        int startIndex = MainAuto.START_DEFAULT_INDEX;
        if (odo.found()) {
            telemetry.addLine("Resetting the odometry and calibrating the gyro, DON'T TOUCH THE ROBOT...");
            telemetry.update();
            odo.reset(this);
            odo.setFieldPoseCm(this, MainAuto.START_X_CM[startIndex], MainAuto.START_Y_CM[startIndex],
                    MainAuto.START_HEADING_DEG[startIndex]);
        }
        while (opModeInInit()) {
            boolean changed = false;
            if (gamepad1.rightBumperWasPressed()) {
                startIndex = (startIndex + 1) % MainAuto.START_NAMES.length;
                changed = true;
            }
            if (gamepad1.leftBumperWasPressed()) {
                startIndex = (startIndex + MainAuto.START_NAMES.length - 1) % MainAuto.START_NAMES.length;
                changed = true;
            }
            if (changed && odo.found()) {
                odo.setFieldPoseCm(this, MainAuto.START_X_CM[startIndex], MainAuto.START_Y_CM[startIndex],
                        MainAuto.START_HEADING_DEG[startIndex]);
            }
            odo.update();
            cameraExposure.update(visionPortal);
            String problem = cameraExposure.problemText();
            if (problem != null) {
                telemetry.addLine(problem);
            }
            telemetry.addLine("BILLENÉS KAMERA TESZT. Start position (LB / RB), only needed for SQUARE:");
            telemetry.addLine(">> " + MainAuto.START_NAMES[startIndex] + " <<");
            telemetry.addData("field pos", String.format("X %.1f  Y %.1f  heading %.1f", odo.xCm, odo.yCm, odo.headingDeg));
            telemetry.addData("gyro calibration", PinpointReset.lastMessage);
            telemetry.addData("camera", cameraExposure.statusText());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            cameraExposure.restoreCameraAuto(visionPortal);
            visionPortal.close();
            return;
        }

        boolean isRed = MainAuto.START_IS_RED[startIndex];
        int nearSpot = MainAuto.spotIndex(isRed, MainAuto.FIRST_CELL);
        String nearGroup = MainAuto.SPOT_TAG_GROUP[nearSpot];
        double checkX = isRed ? MainAuto.TIP_CHECK_X : MainAuto.FIELD_CM - MainAuto.TIP_CHECK_X;
        double checkY = isRed ? MainAuto.TIP_CHECK_Y : MainAuto.FIELD_CM - MainAuto.TIP_CHECK_Y;
        double checkHeading = AngleUnit.normalizeDegrees(MainAuto.TIP_CHECK_HEADING + (isRed ? 0 : 180));

        double cameraPos = MainAuto.CAMERA_UP;
        MainAuto.setServoPair(armL, armR, MainAuto.ARM_UP, MainAuto.ARM_SL_OFFSET);
        MainAuto.setServoPair(cameraL, cameraR, cameraPos, MainAuto.CAMERA_S2L_OFFSET);
        boolean intakeOn = false;
        boolean shooterOn = false;
        boolean goingToSpot = false;
        GoToPose controller = MainTeleOp.makeHomeController();

        // live window: one entry per new picture (time, groups in it); newest detection of each group
        ArrayDeque<Long> frameTimes = new ArrayDeque<>();
        ArrayDeque<Set<String>> frameGroups = new ArrayDeque<>();
        Map<String, AprilTagClusterDetection> lastDetection = new HashMap<>();
        // tip check run (CIRCLE)
        boolean checking = false;
        ElapsedTime checkTimer = new ElapsedTime();
        int checkFrames = 0, checkHits = 0, checkAnyHits = 0;
        double firstSeenS = -1;
        Map<String, Integer> checkGroupHits = new TreeMap<>();
        List<String> results = new ArrayList<>();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            odo.update();
            long now = System.nanoTime();

            // ---- buttons
            if (gamepad1.crossWasPressed()) {
                intakeOn = !intakeOn;
            }
            if (gamepad1.triangleWasPressed()) {
                shooterOn = !shooterOn;
            }
            if (gamepad1.dpadUpWasPressed()) {
                cameraPos = Range.clip(cameraPos + 0.01, 0, 1);
                MainAuto.setServoPair(cameraL, cameraR, cameraPos, MainAuto.CAMERA_S2L_OFFSET);
            }
            if (gamepad1.dpadDownWasPressed()) {
                cameraPos = Range.clip(cameraPos - 0.01, 0, 1);
                MainAuto.setServoPair(cameraL, cameraR, cameraPos, MainAuto.CAMERA_S2L_OFFSET);
            }
            if (gamepad1.squareWasPressed() && odo.found()) {
                goingToSpot = !goingToSpot;
                controller.reset();
            }
            if (gamepad1.circleWasPressed() && !checking) {
                checking = true;
                checkTimer.reset();
                checkFrames = 0;
                checkHits = 0;
                checkAnyHits = 0;
                firstSeenS = -1;
                checkGroupHits.clear();
            }

            // ---- pictures
            List<AprilTagDetection> fresh = tagFinder.getFreshDetections();
            if (fresh != null) {
                Set<String> groups = MainAuto.tagGroupsIn(fresh);
                frameTimes.addLast(now);
                frameGroups.addLast(groups);
                for (AprilTagDetection d : fresh) {
                    if (d instanceof AprilTagClusterDetection) {
                        AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                        lastDetection.put(c.metadata.name, c);
                    }
                }
                if (checking && checkTimer.seconds() >= MainAuto.TIP_SETTLE_S) {
                    checkFrames++;
                    if (MainAuto.cellSeen(groups, nearSpot)) {
                        checkHits++;
                        if (firstSeenS < 0) {
                            firstSeenS = checkTimer.seconds() - MainAuto.TIP_SETTLE_S;
                        }
                    }
                    if (!groups.isEmpty()) {
                        checkAnyHits++;
                    }
                    for (String g : groups) {
                        Integer n = checkGroupHits.get(g);
                        checkGroupHits.put(g, n == null ? 1 : n + 1);
                    }
                }
            }
            while (!frameTimes.isEmpty() && now - frameTimes.peekFirst() > WINDOW_S * 1e9) {
                frameTimes.removeFirst();
                frameGroups.removeFirst();
            }
            if (checking && checkTimer.seconds() >= MainAuto.TIP_SETTLE_S + MainAuto.TIP_LOOK_S) {
                checking = false;
                boolean autoWouldSee = checkHits >= MainAuto.TIP_SEEN_FRAMES;
                String result = String.format("%s: %s %d/%d pictures%s, any tag %d/%d, all: %s (camera %.2f, intake %s, shooter %s)",
                        autoWouldSee ? "SEEN" : "NOT SEEN", MainAuto.cellGroupText(nearSpot), checkHits, checkFrames,
                        firstSeenS >= 0 ? String.format(", first after %.2f s", firstSeenS) : "",
                        checkAnyHits, checkFrames, checkGroupHits, cameraPos, intakeOn ? "ON" : "off",
                        shooterOn ? "ON" : "off");
                results.add(0, result);
                if (results.size() > RESULTS_KEPT) {
                    results.remove(results.size() - 1);
                }
                RobotLog.ii("TipCheckTest", "check: %s | pos X %.1f Y %.1f h %.1f", result, odo.xCm, odo.yCm, odo.headingDeg);
            }

            // ---- driving
            double forward = -gamepad1.left_stick_y * DRIVE_POWER;
            double right = gamepad1.left_stick_x * DRIVE_POWER;
            double clockwise = gamepad1.right_stick_x * DRIVE_POWER;
            boolean sticks = Math.abs(forward) + Math.abs(right) + Math.abs(clockwise) > 0.05;
            if (sticks) {
                goingToSpot = false;
            }
            if (goingToSpot) {
                if (!odo.ok()) {
                    goingToSpot = false;
                } else {
                    controller.driveMax = MainTeleOp.HOME_DRIVE_MAX;
                    boolean arrived = controller.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                            checkX, checkY, checkHeading);
                    if (!arrived) {
                        forward = controller.forwardPower;
                        right = controller.rightPower;
                        clockwise = controller.clockwisePower;
                    }
                }
            }
            MainAuto.drive(frontLeft, frontRight, rearLeft, rearRight, forward, right, clockwise);

            // ---- mechanisms (the intake pauses during a check, like in the auto)
            intake.setPower(intakeOn && !checking ? MainAuto.INTAKE_POWER : 0);
            double volts = battery != null ? battery.getVoltage() : 12.0;
            shooter.setPower(shooterOn ? Range.clip(MainAuto.SHOOTER_KF * MainAuto.SHOOTER_RPM * 12.0
                    / Math.max(volts, 8.0), 0, 1) : 0);

            // ---- telemetry
            cameraExposure.update(visionPortal);
            String problem = cameraExposure.problemText();
            if (problem != null) {
                telemetry.addLine(problem);
            }
            telemetry.addLine("BILLENÉS KAMERA TESZT  (CIRCLE = check, SQUARE = go to check spot, CROSS = intake, "
                    + "TRIANGLE = shooter, DPAD = camera angle)");
            int frames = frameTimes.size();
            telemetry.addData("pictures", String.format("%d in the last %.0f s", frames, WINDOW_S));
            telemetry.addData("camera angle", String.format("%.2f (auto: %.2f)", cameraPos, MainAuto.CAMERA_UP));
            telemetry.addData("intake / shooter", (intakeOn ? (checking ? "paused" : "ON") : "off") + " / "
                    + (shooterOn ? "ON" : "off"));
            telemetry.addData("watching", nearGroup + (MainAuto.TIP_ANY_GROUP_COUNTS ? " (auto: ANY group counts)" : ""));
            Map<String, Integer> hits = new TreeMap<>();
            for (Set<String> g : frameGroups) {
                for (String name : g) {
                    Integer n = hits.get(name);
                    hits.put(name, n == null ? 1 : n + 1);
                }
            }
            if (hits.isEmpty()) {
                telemetry.addData("tags (last 1 s)", "none");
            }
            for (Map.Entry<String, Integer> e : hits.entrySet()) {
                AprilTagClusterDetection c = lastDetection.get(e.getKey());
                String pose = (c != null && c.ftcPose != null)
                        ? String.format("dist %.0f cm, bearing %.0f, elev %.0f deg, %d%% of its tags",
                        c.ftcPose.range, c.ftcPose.bearing, c.ftcPose.elevation, c.percentClusterFound)
                        : "";
                telemetry.addData(e.getKey(), String.format("%d%% of pictures  %s", frames > 0 ? 100 * e.getValue() / frames : 0, pose));
            }
            if (checking) {
                telemetry.addData("CHECK", checkTimer.seconds() < MainAuto.TIP_SETTLE_S ? "intake paused, settling..."
                        : String.format("looking... %d / %d pictures", checkHits, checkFrames));
            }
            for (int i = 0; i < results.size(); i++) {
                telemetry.addData("result " + (i + 1), results.get(i));
            }
            telemetry.addData("field pos", String.format("X %.1f  Y %.1f  heading %.1f  (check spot %.0f, %.0f, %.0f)%s",
                    odo.xCm, odo.yCm, odo.headingDeg, checkX, checkY, checkHeading, goingToSpot ? " DRIVING THERE" : ""));
            telemetry.addData("camera", cameraExposure.statusText());
            telemetry.update();
        }

        cameraExposure.restoreCameraAuto(visionPortal);
        visionPortal.close();
    }
}
