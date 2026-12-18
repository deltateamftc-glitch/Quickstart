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
import org.firstinspires.ftc.teamcode.TagPositionFix;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

// KAMERA KALIBRÁCIÓ (2026-12-16): measures the numbers teamcode/TagPositionFix needs to correct the odometry from the
// AprilTags. It never changes them by itself: copy the "EREDMÉNY" lines into TagPositionFix.java (or send them to Claude).
// Do it again whenever the camera mount, CAMERA_UP or the camera changes.
//
// INIT: robot on PIROS POZ 1 (or KÉK POZ 1 / any start position, LB / RB), still. The near cell (red C3 / blue D4) must be UP.
// After START:
//   SQUARE         = drives to the near shooting spot by itself (any stick stops it). The odometry is fresh, so it is exact.
//   DPAD UP / DOWN = camera angle +/- 0.01: put the tags in the middle of the picture ("a tagek ... fokkal"). Clears the
//                    measurements (they belong to one camera angle).
//   CROSS          = measurement 1, standing at the spot (refused anywhere else).
//   then LEFT STICK: drive 20-25 cm STRAIGHT FORWARD, don't turn, let go,
//                    Pushing it by hand is fine too (the odometry measures it). Do NOT change the camera angle in between:
//                    the tags wander up in the picture, that is normal (half of them is enough).
//   CIRCLE         = measurement 2. Now the result is on the screen.
//   Afterwards drive around a little: "ellenőrzés" compares the camera's position with the odometry (good: under 3 cm).
//
// How (changed 2026-12-16d): the camera's tilt comes from measurement 1 and the known height of the tags
// (TagPositionFix.TAG_HEIGHT_CM), the place of the tags from the tilt. Measurement 2 is the CHECK: from 20 cm closer the tags
// must come out at the same place. (Before, the tilt came from the difference of the two, and 1 cm of error made 10 deg.)
// Without any measurement, "ellenőrzés" already checks the numbers that are in the code now.
@TeleOp(name = "Kamera kalibráció", group = "Test")
public class CameraCalibration extends LinearOpMode {

    static final double DRIVE_POWER = 0.35;
    static final int PICTURES = 40;          // per measurement
    static final double MEASURE_MAX_S = 6;
    static final double MIN_FORWARD_CM = 18; // measurement 2 must be at least this far in front of (or behind) 1
    static final double MAX_SIDE_CM = 8;
    static final double MAX_TURN_DEG = 5;    // each measurement uses its own heading, so a small turn does no harm
    static final double MAX_FROM_SPOT_CM = 10;      // measurement 1 only this close to the shooting spot
    static final double MAX_FROM_SPOT_DEG = 8;
    static final double MAX_DISAGREE_CM = 4;
    // The red near cell is here (HIVE from above), anything else is a wrong measurement.
    static final double TAG_X_MIN_CM = 135, TAG_X_MAX_CM = 165, TAG_Y_MIN_CM = 120, TAG_Y_MAX_CM = 155;

    // One measurement: the middle (median) of many pictures. Camera frame x / y / z and the robot's odometry pose.
    static class Measurement {
        double x, y, z, robotX, robotY, heading;
        int pictures;
    }

    // What the two measurements give.
    static class Result {
        double pitchDeg, redNearX, redNearY, disagreeCm;
        String problem;   // null = fine
    }

    static Measurement average(List<double[]> rows) {
        Measurement m = new Measurement();
        m.x = TagPositionFix.median(rows, 0);
        m.y = TagPositionFix.median(rows, 1);
        m.z = TagPositionFix.median(rows, 2);
        m.robotX = TagPositionFix.median(rows, 3);
        m.robotY = TagPositionFix.median(rows, 4);
        m.heading = rows.get(rows.size() / 2)[5];
        m.pictures = rows.size();
        return m;
    }

    // Where the tag group is on the field according to one measurement, with this tilt.
    static double[] tagOnField(Measurement m, double pitchDeg) {
        double[] t = TagPositionFix.toField(TagPositionFix.tagFromRobot(m.x, m.y, m.z, pitchDeg), m.heading);
        return new double[]{m.robotX + t[0], m.robotY + t[1]};
    }

    static Result solve(Measurement a, Measurement b, int spot) {
        Result r = new Result();
        double h = Math.toRadians(AngleUnit.normalizeDegrees(b.heading - a.heading) / 2 + a.heading);
        double dx = b.robotX - a.robotX;
        double dy = b.robotY - a.robotY;
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h);
        double turned = AngleUnit.normalizeDegrees(b.heading - a.heading);
        if (Math.abs(forward) < MIN_FORWARD_CM || Math.abs(left) > MAX_SIDE_CM || Math.abs(turned) > MAX_TURN_DEG) {
            r.problem = String.format("a 2. mérés rossz helyen volt: előre %.0f cm (kell 20-25), oldalra %.0f cm, fordult %.1f fok",
                    forward, left, turned);
            return r;
        }
        r.pitchDeg = TagPositionFix.pitchFromTagDeg(a.y, a.z);
        if (Double.isNaN(r.pitchDeg) || r.pitchDeg < 5) {
            r.problem = "lehetetlen kameraszög jött ki: fejjel lefelé van a kép? Nézd meg a Camera Streamet, és mérd újra";
            return r;
        }
        double[] fromA = tagOnField(a, r.pitchDeg);
        double[] fromB = tagOnField(b, r.pitchDeg);
        r.disagreeCm = Math.hypot(fromA[0] - fromB[0], fromA[1] - fromB[1]);
        // Measurement 1 counts (it was at the shooting spot). Blue far cell -> red near cell: turned 180 deg.
        r.redNearX = spot < 2 ? fromA[0] : TagPositionFix.FIELD_CM - fromA[0];
        r.redNearY = spot == 0 || spot == 2 ? fromA[1] : TagPositionFix.FIELD_CM - fromA[1];
        if (r.disagreeCm > MAX_DISAGREE_CM) {
            r.problem = String.format("a két mérés %.1f cm-rel mást mond, mérd újra", r.disagreeCm);
        } else if (r.redNearX < TAG_X_MIN_CM || r.redNearX > TAG_X_MAX_CM || r.redNearY < TAG_Y_MIN_CM || r.redNearY > TAG_Y_MAX_CM) {
            r.problem = String.format("a tagek X %.0f Y %.0f helyre jöttek ki, ott nincs kosár. A POZ-ról indult a robot (INIT előtt odatéve)?",
                    r.redNearX, r.redNearY);
        }
        return r;
    }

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

        Servo armL = hardwareMap.get(Servo.class, "sL");
        Servo armR = hardwareMap.get(Servo.class, "sR");
        armL.setDirection(Servo.Direction.REVERSE);
        armR.setDirection(Servo.Direction.FORWARD);
        Servo cameraL = hardwareMap.get(Servo.class, "s2L");
        Servo cameraR = hardwareMap.get(Servo.class, "s2R");
        cameraL.setDirection(Servo.Direction.REVERSE);
        cameraR.setDirection(Servo.Direction.FORWARD);

        // ---- camera: the same as Main and the auto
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

        PedroOdometry odo = new PedroOdometry(this);
        int startIndex = MainAuto.START_DEFAULT_INDEX;
        if (odo.found()) {
            telemetry.addLine("Odometria nullázás + giroszkóp kalibrálás, NE NYÚLJ A ROBOTHOZ...");
            telemetry.update();
            odo.reset(this);
            setStart(odo, startIndex);
        }
        while (opModeInInit()) {
            int oldIndex = startIndex;
            if (gamepad1.rightBumperWasPressed()) {
                startIndex = (startIndex + 1) % MainAuto.START_NAMES.length;
            }
            if (gamepad1.leftBumperWasPressed()) {
                startIndex = (startIndex + MainAuto.START_NAMES.length - 1) % MainAuto.START_NAMES.length;
            }
            if (startIndex != oldIndex && odo.found()) {
                setStart(odo, startIndex);
            }
            odo.update();
            cameraExposure.update(visionPortal);
            showCameraProblem(cameraExposure);
            telemetry.addLine("KAMERA KALIBRÁCIÓ. Kezdőhely (LB / RB):");
            telemetry.addLine(">> " + MainAuto.START_NAMES[startIndex] + " <<");
            telemetry.addLine("1) Pontosan oda tedd a robotot, a falhoz tolva. A közeli kosár legyen FELBILLENVE.");
            telemetry.addLine("2) DS: ⋮ -> Camera Stream: a kép ne legyen fejjel lefelé! (CameraAutoExposure.PICTURE_ROTATE_180)");
            telemetry.addData("giroszkóp", PinpointReset.lastMessage);
            telemetry.addData("kamera", cameraExposure.statusText());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            cameraExposure.restoreCameraAuto(visionPortal);
            visionPortal.close();
            return;
        }

        int spot = MainAuto.spotIndex(MainAuto.START_IS_RED[startIndex], MainAuto.FIRST_CELL);   // the near cell
        String group = TagPositionFix.tagGroup(spot);
        double spotHeading = AngleUnit.normalizeDegrees(MainAuto.SPOT_AIM_DEG[spot]
                - MainAuto.SHOOTER_DIRECTION_DEG + MainAuto.SHOOT_AIM_TRIM_DEG);

        double cameraPos = MainTeleOp.CAMERA_UP;
        MainAuto.setServoPair(armL, armR, MainAuto.ARM_UP, MainAuto.ARM_SL_OFFSET);
        MainAuto.setServoPair(cameraL, cameraR, cameraPos, MainAuto.CAMERA_S2L_OFFSET);
        GoToPose controller = MainTeleOp.makeHomeController();
        boolean goingToSpot = false;

        int measuring = 0;   // 0 = not measuring, 1 / 2 = which measurement is running
        long measureStart = 0;
        List<double[]> rows = new ArrayList<>();
        Measurement first = null, second = null;
        Result result = null;
        String note = "";
        AprilTagClusterDetection last = null;
        long lastSeen = 0;

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }
            odo.update();
            long now = System.nanoTime();

            // ---- buttons
            double step = gamepad1.dpadUpWasPressed() ? 0.01 : gamepad1.dpadDownWasPressed() ? -0.01 : 0;
            if (step != 0) {
                cameraPos = Range.clip(cameraPos + step, 0, 1 - MainAuto.CAMERA_S2L_OFFSET);
                MainAuto.setServoPair(cameraL, cameraR, cameraPos, MainAuto.CAMERA_S2L_OFFSET);
                measuring = 0;
                first = null;
                second = null;
                result = null;
                note = "a kameraszög változott: kezdd újra az 1. méréssel (X)";
            }
            if (gamepad1.squareWasPressed()) {
                goingToSpot = !goingToSpot && odo.ok();
                measuring = 0;
                controller.reset();
            }
            int wanted = gamepad1.crossWasPressed() ? 1 : gamepad1.circleWasPressed() ? 2 : 0;
            if (wanted == 2 && first == null) {
                note = "előbb az 1. mérés kell (X) a lövési pozíción";
            } else if (wanted != 0 && !odo.ok()) {
                note = "az odometria nem működik, így nem lehet mérni";
            } else if (wanted == 1 && (Math.hypot(odo.xCm - MainAuto.SPOT_X_CM[spot], odo.yCm - MainAuto.SPOT_Y_CM[spot]) > MAX_FROM_SPOT_CM
                    || Math.abs(AngleUnit.normalizeDegrees(odo.headingDeg - spotHeading)) > MAX_FROM_SPOT_DEG)) {
                note = "nem a lövési pozíción áll a robot. A POZ-ról indulj (INIT előtt odatéve), aztán NÉGYZET";
            } else if (wanted != 0) {
                measuring = wanted;
                measureStart = now;
                goingToSpot = false;
                rows.clear();
                note = "";
            }

            // ---- pictures
            List<AprilTagDetection> fresh = tagFinder.getFreshDetections();
            AprilTagClusterDetection seen = fresh == null ? null : TagPositionFix.find(fresh, group);
            if (seen != null) {
                last = seen;
                lastSeen = now;
            }
            double measureS = (now - measureStart) / 1e9;
            if (measuring != 0) {
                if (seen != null && measureS > 0.5) {   // the first half second: let the robot stop shaking
                    rows.add(new double[]{seen.ftcPose.x, seen.ftcPose.y, seen.ftcPose.z, odo.xCm, odo.yCm, odo.headingDeg});
                }
                if (rows.size() >= PICTURES || measureS > MEASURE_MAX_S) {
                    if (rows.size() < PICTURES / 4) {
                        note = "nem sikerült: csak " + rows.size() + " képen látszott a(z) " + group;
                    } else if (measuring == 1) {
                        first = average(rows);
                        second = null;
                        result = null;
                        note = "1. mérés kész. Most menj 20-25 cm-t EGYENESEN ELŐRE (a kameraszöghöz NE nyúlj), aztán O";
                    } else {
                        second = average(rows);
                        result = solve(first, second, spot);
                        note = result.problem != null ? "HIBA: " + result.problem : "KÉSZ, írd le az eredményt";
                        RobotLog.ii("CameraCalibration", "CAMERA_UP %.2f PITCH %.1f TAG_X %.1f TAG_Y %.1f, disagree %.1f cm",
                                cameraPos, result.pitchDeg, result.redNearX, result.redNearY, result.disagreeCm);
                    }
                    if (rows.size() >= PICTURES / 4) {   // the raw numbers, to work it out again later if needed
                        Measurement m = average(rows);
                        RobotLog.ii("CameraCalibration", "raw %d: camera x %.2f y %.2f z %.2f (FX %.0f, servo %.2f), robot %.2f %.2f %.2f deg, %d pictures, %d%% of the tags",
                                measuring, m.x, m.y, m.z, TagPositionFix.TAG_LENS_FX, cameraPos, m.robotX, m.robotY, m.heading,
                                m.pictures, last.percentClusterFound);
                    }
                    RobotLog.ii("CameraCalibration", "measurement %d (%s): %s", measuring, group, note);
                    measuring = 0;
                    gamepad1.rumble(300);
                }
            }

            // ---- driving (robot frame, slow). Nothing moves during a measurement.
            double forward = -gamepad1.left_stick_y * DRIVE_POWER;
            double right = gamepad1.left_stick_x * DRIVE_POWER;
            double clockwise = gamepad1.right_stick_x * DRIVE_POWER;
            if (Math.abs(forward) + Math.abs(right) + Math.abs(clockwise) > 0.05) {
                goingToSpot = false;
            }
            if (goingToSpot) {
                boolean arrived = controller.update(odo.xCm, odo.yCm, odo.headingDeg, odo.turnRateDegPerS,
                        MainAuto.SPOT_X_CM[spot], MainAuto.SPOT_Y_CM[spot], spotHeading);
                if (arrived || !odo.ok()) {
                    goingToSpot = false;
                    note = arrived ? "a helyén van. Állítsd be a kamerát (DPAD), aztán 1. mérés: X" : "az odometria elveszett";
                } else {
                    forward = controller.forwardPower;
                    right = controller.rightPower;
                    clockwise = controller.clockwisePower;
                }
            }
            if (measuring != 0) {
                forward = 0;
                right = 0;
                clockwise = 0;
            }
            MainAuto.drive(frontLeft, frontRight, rearLeft, rearRight, forward, right, clockwise);

            // ---- telemetry
            cameraExposure.update(visionPortal);
            showCameraProblem(cameraExposure);
            telemetry.addLine("NÉGYZET = lövési pozícióra megy, DPAD = kameraszög, X = 1. mérés, O = 2. mérés (20-25 cm-rel előrébb)");
            if (!note.isEmpty()) {
                telemetry.addLine(">> " + note);
            }
            if (measuring != 0) {
                telemetry.addLine(String.format(">> MÉR (%d.): %d / %d kép, ne nyúlj hozzá", measuring, rows.size(), PICTURES));
            }
            boolean visible = last != null && (now - lastSeen) < 0.5e9;
            telemetry.addData("kameraszög", String.format("%.2f (Main: %.2f)", cameraPos, MainTeleOp.CAMERA_UP));
            telemetry.addData(group, visible ? String.format("%d%% látszik, a tagek %.0f fokkal a kép közepe %s",
                    last.percentClusterFound, Math.abs(last.ftcPose.elevation),
                    last.ftcPose.elevation > 0 ? "FELETT (DPAD FEL)" : "ALATT (DPAD LE)") : "NEM LÁTSZIK");
            if (result != null && result.problem == null) {
                telemetry.addLine("---- EREDMÉNY (TagPositionFix.java) ----");
                telemetry.addLine(String.format("RED_NEAR_TAG_X_CM = %.1f", result.redNearX));
                telemetry.addLine(String.format("RED_NEAR_TAG_Y_CM = %.1f", result.redNearY));
                telemetry.addLine(String.format("CAMERA_PITCH_UP_DEG = %.1f", result.pitchDeg));

                telemetry.addLine(String.format("CAMERA_UP = %.2f  (MainTeleOp.java)", cameraPos));
                telemetry.addData("a két mérés eltérése", String.format("%.1f cm (jó: 3 alatt)", result.disagreeCm));
            }
            // The check: with the new numbers if there are any, else with the ones in the code (only at the code's camera angle).
            boolean newNumbers = result != null && result.problem == null;
            if (visible && (newNumbers || TagPositionFix.isCalibrated() && Math.abs(cameraPos - MainTeleOp.CAMERA_UP) < 0.001)) {
                double pitch = newNumbers ? result.pitchDeg : TagPositionFix.CAMERA_PITCH_UP_DEG;
                double redX = newNumbers ? result.redNearX : TagPositionFix.RED_NEAR_TAG_X_CM;
                double redY = newNumbers ? result.redNearY : TagPositionFix.RED_NEAR_TAG_Y_CM;
                double[] tag = TagPositionFix.toField(TagPositionFix.tagFromRobot(last.ftcPose.x, last.ftcPose.y,
                        last.ftcPose.z, pitch), odo.headingDeg);
                double tagX = spot < 2 ? redX : TagPositionFix.FIELD_CM - redX;
                double tagY = spot == 0 || spot == 2 ? redY : TagPositionFix.FIELD_CM - redY;
                telemetry.addData("ellenőrzés (kamera - odometria, " + (newNumbers ? "új" : "a kódban lévő") + " számokkal)",
                        String.format("X %+.1f  Y %+.1f cm (állva jó: 3 alatt)",
                                tagX - tag[0] - odo.xCm, tagY - tag[1] - odo.yCm));
            }
            telemetry.addData("pozíció", String.format("X %.1f  Y %.1f  %.1f fok%s", odo.xCm, odo.yCm, odo.headingDeg,
                    goingToSpot ? "  ODAMEGY" : ""));
            telemetry.addData("kamera", cameraExposure.statusText());
            telemetry.update();
        }

        cameraExposure.restoreCameraAuto(visionPortal);
        visionPortal.close();
    }

    private void setStart(PedroOdometry odo, int i) {
        odo.setFieldPoseCm(this, MainAuto.START_X_CM[i], MainAuto.START_Y_CM[i], MainAuto.START_HEADING_DEG[i]);
    }

    private void showCameraProblem(CameraAutoExposure exposure) {
        String problem = exposure.problemText();
        if (problem != null) {
            telemetry.addLine(problem);
        }
    }
}
