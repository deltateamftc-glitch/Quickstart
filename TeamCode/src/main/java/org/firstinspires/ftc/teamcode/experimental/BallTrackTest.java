package org.firstinspires.ftc.teamcode.experimental;

import android.graphics.Color;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.CameraAutoExposure;
import org.firstinspires.ftc.teamcode.ColorSampler;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.List;

// LABDAKÖVETÉS TESZT (Ball Track Test, 2026-12-11): an example of following a yellow ball (pollen) with the camera.
// Hold a ball up in front of the robot and move it around:
//   - the ROBOT TURNS on the spot (left / right) so the ball stays in the middle of the picture, side to side,
//   - the CAMERA SERVOS (s2L + s2R) TILT the camera up / down so the ball stays in the middle, top to bottom.
// The robot never drives forward / backward, it only turns. Nothing else moves (no intake, no shooter, no arm).
//
// INIT: the camera starts and its exposure settles (camera stream + telemetry already work). NOTHING MOVES during INIT
//       (rule): the camera servos get their first position at START.
// After START:
//   CROSS            = following ON / OFF (starts ON). OFF = the robot stands still, you can steer by hand:
//   RIGHT STICK left / right = turn by hand (only while following is OFF)
//   DPAD UP / DOWN   = camera tilt +/- 0.01 by hand (only while following is OFF)
//   CIRCLE           = camera back to its start tilt (TILT_START)
// Telemetry: is a ball seen, how far it is from the middle (pixels), the turn power, the camera tilt, and the color
// in the white box in the middle of the camera stream (to tune BALL_* if the ball is not found).
//
// Same camera setup as Main TeleOp: "Webcam 1", 320x240 MJPEG, our own exposure / white balance + the 180 deg picture
// turn (teamcode/CameraAutoExposure, added FIRST so the ball finder gets the corrected picture).
// Ball color: the YCrCb range from SecondaryTeleOp / BallDetectTeleOp, made for the OLD camera. The BRIO 105 may see
// the ball a little differently: if it is not found, put it in the white box and check "color in box" against BALL_*.
//
// UNTESTED: check on the robot first with the robot lifted or with lots of room, and:
//   - if the robot turns AWAY from the ball, flip TURN_SIGN (+1 <-> -1),
//   - if the camera tilts AWAY from the ball, flip TILT_SIGN (+1 <-> -1),
//   - if it swings back and forth around the ball, lower TURN_KP / TILT_SPEED; too slow = raise them.
@TeleOp(name = "Labdakövetés teszt", group = "Test")
public class BallTrackTest extends LinearOpMode {

    // ---------------------------------------------------------------- turning the robot (left / right)
    static final double TURN_KP = 0.0015;        // turn power per pixel off the middle (160 px = the edge -> 0.24)
    static final double TURN_MIN_POWER = 0.08;   // smallest turn power that still moves the robot (Main's AIM_MIN_POWER)
    static final double TURN_MAX_POWER = 0.35;   // never turns faster than this
    static final double TURN_TOLERANCE_PX = 12;  // this close to the middle = stop turning (no jitter)
    static final double TURN_SIGN = +1;          // +1: ball right of the middle -> turns clockwise (right). Wrong = -1
    static final double MANUAL_TURN_POWER = 0.4; // right stick, while following is OFF

    // ---------------------------------------------------------------- tilting the camera (up / down), servos s2L + s2R
    // Copies of Main TeleOp's camera servo numbers (Main's are not public). If they change in Main, change them here too.
    static final String CAMERA_S2L_NAME = "s2L";
    static final String CAMERA_S2R_NAME = "s2R";
    static final boolean CAMERA_S2L_REVERSED = true;
    static final double CAMERA_S2L_OFFSET = 0.03;   // s2L position = s2R position + this (they face each other)
    // Tilt numbers are s2R's position (s2L gets + CAMERA_S2L_OFFSET). Main: DOWN 0.0, UP 0.27 (bigger = more up).
    static final double TILT_START = 0.15;   // at START: between Main's DOWN and UP
    static final double TILT_MIN = 0.0;      // Main's CAMERA_DOWN
    static final double TILT_MAX = 0.40;     // 0.4 was used before (too far up for the tags, but the mount allows it)
    // How fast the camera follows: servo position per second when the ball is at the top / bottom edge of the picture
    // (half as fast when it is halfway to the edge, ...).
    static final double TILT_SPEED = 0.25;
    static final double TILT_TOLERANCE_PX = 12;   // this close to the middle = the camera stays where it is
    static final double TILT_SIGN = +1;           // +1: ball above the middle -> tilt number grows (camera up). Wrong = -1
    static final double MANUAL_TILT_STEP = 0.01;  // DPAD UP / DOWN while following is OFF

    // ---------------------------------------------------------------- camera + ball color
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_WIDTH = 320;
    static final int CAMERA_HEIGHT = 240;
    // Lime-yellow ball in YCrCb (Y = brightness, Cr = how red, Cb = how blue; 128 = neutral). The ball has very little
    // blue (low Cb). Same numbers as SecondaryTeleOp / BallDetectTeleOp.
    static final double BALL_MIN_Y = 80;
    static final double BALL_MAX_Y = 255;
    static final double BALL_MIN_CR = 105;
    static final double BALL_MAX_CR = 145;
    static final double BALL_MIN_CB = 0;
    static final double BALL_MAX_CB = 95;
    static final ColorRange BALL_COLOR = new ColorRange(ColorSpace.YCrCb,
            new Scalar(BALL_MIN_Y, BALL_MIN_CR, BALL_MIN_CB),
            new Scalar(BALL_MAX_Y, BALL_MAX_CR, BALL_MAX_CB));
    static final double BALL_MIN_AREA = 150;        // pixels (the whole picture is 76800); smaller = noise
    static final double BALL_MAX_AREA = 40000;      // a ball held right in front of the camera is big
    static final double BALL_MIN_CIRCULARITY = 0.4; // 1 = perfect circle; lower it if a real ball is missed

    @Override
    public void runOpMode() {
        // ---- drive motors (same names and directions as Main TeleOp)
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Plain power. mec0 MUST stay like this: its encoder port carries the shooter's encoder (see Main).
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // ---- camera servos (no position until START: nothing may move during INIT)
        Servo cameraL = hardwareMap.get(Servo.class, CAMERA_S2L_NAME);
        Servo cameraR = hardwareMap.get(Servo.class, CAMERA_S2R_NAME);
        cameraL.setDirection(CAMERA_S2L_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        cameraR.setDirection(Servo.Direction.FORWARD);

        // ---- camera: exposure fix FIRST (it also turns the picture 180 deg), then the color probe and the ball finder
        CameraAutoExposure cameraExposure = new CameraAutoExposure();
        ColorSampler colorProbe = new ColorSampler();   // the white box in the middle of the stream
        ColorBlobLocatorProcessor ballLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(BALL_COLOR)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setDrawContours(true)                      // outline of every yellow area in the stream
                .setBoxFitColor(0)                          // no rectangles
                .setCircleFitColor(Color.rgb(255, 0, 0))    // red circle around each blob
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .addProcessors(cameraExposure, colorProbe, ballLocator)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)   // our webcam offers 320x240 only in MJPEG
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .enableLiveView(false)
                .build();

        // ---- INIT: camera only
        while (opModeInInit()) {
            cameraExposure.update(visionPortal);
            addCameraLines(cameraExposure, visionPortal);
            ColorBlobLocatorProcessor.Blob ball = findBall(ballLocator);
            telemetry.addLine("LABDAKÖVETÉS TESZT: hold a yellow ball in front of the camera. Nothing moves until START.");
            telemetry.addData("ball", ball == null ? "not seen"
                    : String.format("seen, %.0f px right, %.0f px down of the middle",
                    ball.getCircle().getX() - CAMERA_WIDTH / 2.0, ball.getCircle().getY() - CAMERA_HEIGHT / 2.0));
            addColorLine(colorProbe);
            telemetry.update();
        }
        if (isStopRequested()) {
            cameraExposure.restoreCameraAuto(visionPortal);
            visionPortal.close();
            return;
        }

        // ---- START
        double tilt = TILT_START;
        setCameraTilt(cameraL, cameraR, tilt);
        boolean following = true;
        boolean lastCross = false, lastCircle = false, lastDpadUp = false, lastDpadDown = false;
        long lastNanos = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = Math.min(0.1, (now - lastNanos) / 1e9);   // seconds since the last loop
            lastNanos = now;
            cameraExposure.update(visionPortal);

            // Buttons (act once per press).
            if (gamepad1.cross && !lastCross) {
                following = !following;
            }
            if (gamepad1.circle && !lastCircle) {
                tilt = TILT_START;
            }
            if (!following && gamepad1.dpad_up && !lastDpadUp) {
                tilt += MANUAL_TILT_STEP;
            }
            if (!following && gamepad1.dpad_down && !lastDpadDown) {
                tilt -= MANUAL_TILT_STEP;
            }
            lastCross = gamepad1.cross;
            lastCircle = gamepad1.circle;
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            ColorBlobLocatorProcessor.Blob ball = findBall(ballLocator);
            double errorXPx = 0, errorYPx = 0;   // + = ball right of / below the middle
            double turn = 0;
            if (following) {
                if (ball != null) {
                    errorXPx = ball.getCircle().getX() - CAMERA_WIDTH / 2.0;
                    errorYPx = ball.getCircle().getY() - CAMERA_HEIGHT / 2.0;
                    // Turn the robot toward the ball (P + a minimum power so small errors still move it).
                    if (Math.abs(errorXPx) > TURN_TOLERANCE_PX) {
                        turn = TURN_SIGN * (TURN_KP * errorXPx + Math.signum(errorXPx) * TURN_MIN_POWER);
                        turn = Range.clip(turn, -TURN_MAX_POWER, TURN_MAX_POWER);
                    }
                    // Tilt the camera toward the ball: ball above the middle (errorY < 0) -> camera up.
                    // The farther from the middle, the faster (TILT_SPEED at the edge of the picture).
                    if (Math.abs(errorYPx) > TILT_TOLERANCE_PX) {
                        tilt -= TILT_SIGN * TILT_SPEED * (errorYPx / (CAMERA_HEIGHT / 2.0)) * dt;
                    }
                }
                // No ball in view: the robot stands still and the camera stays where it is (waits for the ball).
            } else {
                turn = gamepad1.right_stick_x * MANUAL_TURN_POWER;
            }
            tilt = Range.clip(tilt, TILT_MIN, TILT_MAX);
            setCameraTilt(cameraL, cameraR, tilt);

            // Turn on the spot: + turn = clockwise (same mecanum mix as Main TeleOp, with no driving part).
            frontLeft.setPower(turn);
            rearLeft.setPower(turn);
            frontRight.setPower(-turn);
            rearRight.setPower(-turn);

            // ---- telemetry
            addCameraLines(cameraExposure, visionPortal);
            telemetry.addData("following", following ? "ON (CROSS = off)"
                    : "OFF (CROSS = on, right stick = turn, DPAD UP / DOWN = tilt)");
            if (ball == null) {
                telemetry.addData("ball", "NOT SEEN (robot waits)");
            } else {
                // getContourArea() is an int in SDK 12: %d, not %.0f (that crashed the OpMode as soon as a ball was seen).
                telemetry.addData("ball", String.format("%.0f px right, %.0f px down of the middle, area %d, round %.2f",
                        ball.getCircle().getX() - CAMERA_WIDTH / 2.0, ball.getCircle().getY() - CAMERA_HEIGHT / 2.0,
                        ball.getContourArea(), ball.getCircularity()));
            }
            telemetry.addData("turn power", String.format("%.2f", turn));
            telemetry.addData("camera tilt", String.format("s2R %.3f, s2L %.3f (limits %.2f .. %.2f; CIRCLE = %.2f)",
                    tilt, tilt + CAMERA_S2L_OFFSET, TILT_MIN, TILT_MAX, TILT_START));
            if (tilt <= TILT_MIN || tilt >= TILT_MAX) {
                telemetry.addLine("camera at its limit: the robot can't tilt further");
            }
            addColorLine(colorProbe);
            telemetry.update();
        }

        frontLeft.setPower(0);
        frontRight.setPower(0);
        rearLeft.setPower(0);
        rearRight.setPower(0);
        cameraExposure.restoreCameraAuto(visionPortal);   // the next OpMode gets the camera's own automatic back
        visionPortal.close();
    }

    // The ball to follow: the biggest round yellow blob, or null if there is none.
    ColorBlobLocatorProcessor.Blob findBall(ColorBlobLocatorProcessor locator) {
        List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>(locator.getBlobs());
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, BALL_MIN_AREA, BALL_MAX_AREA, blobs);
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, BALL_MIN_CIRCULARITY, 1, blobs);
        ColorBlobLocatorProcessor.Blob best = null;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (best == null || blob.getContourArea() > best.getContourArea()) {
                best = blob;
            }
        }
        return best;
    }

    // Both camera servos together: s2R gets the tilt, s2L the same + CAMERA_S2L_OFFSET (they face each other).
    static void setCameraTilt(Servo left, Servo right, double tilt) {
        right.setPosition(Range.clip(tilt, 0.0, 1.0));
        left.setPosition(Range.clip(tilt + CAMERA_S2L_OFFSET, 0.0, 1.0));
    }

    void addCameraLines(CameraAutoExposure cameraExposure, VisionPortal visionPortal) {
        String problem = cameraExposure.problemText();
        if (problem != null) {
            telemetry.addLine(problem);
        }
        telemetry.addData("camera", String.format("%s, %.0f fps", cameraExposure.statusText(), visionPortal.getFps()));
    }

    void addColorLine(ColorSampler probe) {
        telemetry.addData("color in box", String.format("Y %.0f  Cr %.0f  Cb %.0f  (ball needs Y %.0f-%.0f, Cr %.0f-%.0f, Cb %.0f-%.0f)",
                probe.getY(), probe.getCr(), probe.getCb(),
                BALL_MIN_Y, BALL_MAX_Y, BALL_MIN_CR, BALL_MAX_CR, BALL_MIN_CB, BALL_MAX_CB));
    }
}
