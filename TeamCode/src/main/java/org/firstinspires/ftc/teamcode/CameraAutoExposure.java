package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import java.util.concurrent.TimeUnit;

// OUR OWN AUTOMATIC EXPOSURE + WHITE BALANCE for the webcam (2026-12-10).
//
// Why: the webcam's own automatic was fooled in our room. With the camera tilted UP it sees the ceiling lamps and the
// white walls, so it made the whole picture very dark (the AprilTags were too dark to be found), and the colors came
// out far too blue. (The webcam also REMEMBERS a manual setting from an earlier OpMode until it is unplugged.)
// Turning numbers up / down by hand would only work in this one room, so this measures every picture and corrects
// the camera's settings by itself, all the time, in any light:
//
// BRIGHTNESS: it takes the MEDIAN brightness of the picture (the middle value: half the pixels are darker, half are
//   brighter). A few very bright things (lamps, windows) or very dark things can't pull the median, unlike the
//   camera's average. If the median is darker than TARGET_BRIGHTNESS, it gives more light: first a longer exposure
//   (up to MAX_EXPOSURE_MS, longer would blur the picture while the robot moves), then more gain (amplification).
//   Too bright: first less gain, then a shorter exposure. Small steps, and always one picture taken with the new
//   setting is measured before the next step, so it doesn't swing.
//   WINDOWS AND LAMPS (2026-12-11): pixels that are already blown out (brighter than CLIP_LEVEL) are LEFT OUT of the
//   median. A window or a lamp is allowed to turn white; the exposure is set for everything else (the field, the
//   AprilTags). Only if almost the whole picture is blown out (MAX_CLIPPED_SHARE) does it count as "too bright".
//   A camera's own automatic does the opposite: the window pulls its average up and it darkens the tags.
//   Needs a camera whose exposure can be set: since 2026-12-11 a Logitech BRIO 105. The old no-name webcam
//   ("LSK Meeting Eye") could not (the SDK reported isExposureSupported() = false), so for it there was also:
// SOFTWARE BRIGHTNESS (2026-12-10c), works with ANY camera: every picture gets a brightness curve ("gamma") that moves
//   its median to TARGET_BRIGHTNESS, BEFORE the AprilTag finder and the DS Camera Stream see it. A curve, not a plain
//   multiplication: dark parts are lifted a lot, bright parts (the lamp, the window) only a little, so they don't
//   turn into one white blob. The curve follows the light smoothly (GAMMA_SMOOTHING). With a camera whose exposure
//   CAN be set, the camera part does most of the work and the curve stays near 1 (no change).
//   Limit: lifting a very dark picture also lifts its noise; a camera with real exposure control (e.g. Logitech
//   C270 / C920) gives a cleaner picture. This class then uses its exposure by itself.
// WHITE BALANCE: it looks only at the GRAYISH pixels (floor tiles, walls, metal; colored things like the red / blue
//   HIVE and the yellow balls are left out) and compares their blue with their red. Gray things should have equal
//   red and blue. Too blue = raise the camera's white balance temperature (kelvin), too red / yellow = lower it.
//
// Use (see Main TeleOp / Main Auto):
//   1) Add it to the VisionPortal FIRST: .addProcessor(cameraExposure).addProcessor(tagFinder). It measures the
//      picture as it comes from the camera, then brightens it in place, so the processors after it get the good one.
//   2) Call update(visionPortal) once per loop (also during INIT, so the picture is good by START). It does nothing
//      until the camera streams, and changes the camera at most every ADJUST_PERIOD_S.
//   3) Before visionPortal.close(): restoreCameraAuto(visionPortal), so the next OpMode gets the camera's own
//      automatic back (OpModes without this class would otherwise keep our last manual setting).
// If the webcam doesn't allow manual exposure / white balance, that part stays on the camera's own automatic
// (statusText() says so).
public class CameraAutoExposure implements VisionProcessor {

    // ---------------------------------------------------------------- settings
    // Picture orientation (2026-12-11, the BRIO 105 showed the picture upside down). Needs this processor to be added
    // FIRST to the VisionPortal (it is in Main and Main Auto).
    // true = turn every picture 180 deg (camera mounted upside down). If the picture is then right side up but
    // left / right are swapped (text reads backwards), set this false and PICTURE_MIRROR true.
    // 2026-12-16: false (was true): on the new mount the camera sits the other way up. CHECK in the DS Camera Stream.
    public static final boolean PICTURE_ROTATE_180 = false;
    public static final boolean PICTURE_MIRROR = false;     // only used if PICTURE_ROTATE_180 is false
    public static final double TARGET_BRIGHTNESS = 115;     // wanted median brightness, 0 (black) .. 255 (white)
    public static final double BRIGHTNESS_DEADBAND = 0.12;  // within 12 % of the target: leave it alone (no flicker)
    public static final double MAX_STEP = 1.8;              // one step changes the light by at most x1.8 (or /1.8)
    public static final double MAX_EXPOSURE_MS = 25;        // longer = blurry while moving: use gain beyond this
    public static final double START_EXPOSURE_MS = 10;      // first exposure if the camera doesn't say its own
    public static final double ADJUST_PERIOD_S = 0.15;      // at most this often a camera change
    public static final int FRAMES_AFTER_CHANGE = 2;        // pictures to wait after a change before measuring again
    // Windows / lamps (2026-12-11): pixels at least this bright (0..255) are "blown out" and not measured.
    public static final int CLIP_LEVEL = 235;
    // More of the picture blown out than this share = really too bright (darken), not just a window in view.
    public static final double MAX_CLIPPED_SHARE = 0.75;
    // The picture's brightness numbers are not proportional to the light (JPEG "gamma"): to make the median x1.4
    // brighter the camera needs about x1.4^2 = x2 more light. Makes it reach the target in fewer steps.
    public static final double PICTURE_GAMMA = 2.0;

    public static final boolean WHITE_BALANCE_ON = true;
    public static final double WB_DEADBAND = 0.05;          // blue / red within 5 %: leave it alone
    public static final double WB_KELVIN_PER_UNIT = 2500;   // kelvin change per unit of ln(blue / red)
    public static final int WB_MAX_STEP_K = 400;            // one step changes at most this many kelvin
    // A pixel counts as "grayish" if its colors differ by less than this share of its brightest color.
    static final double GRAYISH_MAX_SATURATION = 0.6;
    static final int GRAYISH_MIN = 40, GRAYISH_MAX = 245;   // too dark (noise) or clipped white: not measured
    static final double MIN_GRAYISH_SHARE = 0.05;           // fewer grayish pixels than this: use every mid pixel

    // Measured on a small copy of the picture (fast: 80 x 60 = 4800 pixels).
    static final int SMALL_W = 80, SMALL_H = 60;

    // Software brightness curve (2026-12-10c). out = 255 x (in / 255) ^ gamma; gamma < 1 = brighter, > 1 = darker.
    // SWITCHED OFF 2026-12-10d: on our webcam's very dark pictures it only lifted noise and turned everything RED
    // (the dark parts hold almost no detail after the camera's own exposure + JPEG). Kept for later / other cameras.
    // The real fix is a webcam whose exposure can be set (see the Vault note "Webcam").
    public static final boolean SOFTWARE_BRIGHTNESS_ON = false;
    public static final double MIN_GAMMA = 0.3;          // the most it brightens (median 20 -> about 120)
    public static final double MAX_GAMMA = 1.6;          // the most it darkens
    public static final double GAMMA_SMOOTHING = 0.25;   // 0..1 per picture: how fast the curve follows the light
    public static final double GAMMA_DEADBAND = 0.05;    // curve within 5 % of 1: leave the picture as it is
    public static final double LOG_PERIOD_S = 2.0;       // a status line in the robot log this often (for debugging)

    // ---------------------------------------------------------------- measurement (camera thread)
    private final Mat small = new Mat();
    private byte[] pixels;
    private final int[] histogram = new int[256];
    private volatile int frameCount = 0;
    private volatile double medianBrightness = -1;   // -1 = no picture yet; blown-out pixels left out
    private volatile double clippedShare = 0;        // share of the picture brighter than CLIP_LEVEL (window, lamp)
    private volatile double blueOverRed = 1;         // of the grayish pixels
    private volatile double grayishShare = 0;
    private volatile double gamma = 1.0;                 // the software brightness curve now in use
    private final Mat lut = new Mat(1, 256, CvType.CV_8UC1);
    private final byte[] lutBytes = new byte[256];
    private double lutGamma = Double.NaN;                // the gamma the lut was last built for

    // ---------------------------------------------------------------- control (OpMode thread)
    private boolean setUp = false;
    private ExposureControl exposure;
    private GainControl gain;
    private WhiteBalanceControl whiteBalance;
    private boolean manualExposure = false;
    private boolean manualWhiteBalance = false;
    private long exposureUs, minExposureUs, maxExposureUs;
    private int gainValue, minGain, maxGain;
    private int kelvin, minKelvin, maxKelvin;
    private int frameAtChange = -100;
    private long lastAdjustNanos = 0;
    private long lastLogNanos = 0;
    private String note = "waiting for the camera";

    // ---------------------------------------------------------------- CAMERA NOT WORKING warning (2026-12-10)
    // Found in the Control Hub's log on 2026-12-10: when the camera is stopped, the hub's USB 3.0 controller can LOCK
    // UP. From then on no camera is found on that port until the robot is switched fully OFF and ON (replugging the
    // camera or "Restart Robot" don't help). The USB 2.0 port shares an internal hub with the Wi-Fi chip, so a camera
    // there freezes the Wi-Fi. problemText() tells the drivers what to do.
    public static final double CAMERA_START_TIMEOUT_S = 6.0;   // not streaming this long after the first update = problem
    public static final double NO_PICTURE_TIMEOUT_S = 2.0;     // streaming, but no new picture this long = problem
    static final String POWER_CYCLE_HELP = "Turn the robot OFF with the MAIN SWITCH, wait 10 s, turn it ON "
            + "(Restart Robot or replugging the camera does NOT help: the hub's USB 3.0 port is locked up). "
            + "Camera only in the USB 3.0 (blue) port, never USB 2.0 (that freezes the Wi-Fi).";
    private long firstUpdateNanos = 0;
    private VisionPortal.CameraState cameraState = null;
    private int lastSeenFrameCount = -1;
    private long lastNewFrameNanos = 0;

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        // Camera mounted upside down (BRIO 105, 2026-12-11): turn the picture right side up FIRST, so the AprilTag
        // finder and the DS Camera Stream (both after this processor) get it the right way round.
        if (PICTURE_ROTATE_180) {
            Core.flip(frame, frame, -1);   // -1 = flip up-down AND left-right = turned 180 deg
        } else if (PICTURE_MIRROR) {
            Core.flip(frame, frame, 1);    // 1 = left-right only
        }
        Imgproc.resize(frame, small, new Size(SMALL_W, SMALL_H), 0, 0, Imgproc.INTER_AREA);
        int channels = small.channels();
        int count = (int) small.total();
        if (channels < 3 || count == 0) {
            return null;
        }
        if (pixels == null || pixels.length != count * channels) {
            pixels = new byte[count * channels];
        }
        small.get(0, 0, pixels);
        java.util.Arrays.fill(histogram, 0);
        long grayR = 0, grayB = 0, midR = 0, midB = 0;
        int grayN = 0, midN = 0;
        for (int i = 0; i < count; i++) {
            int o = i * channels;
            int r = pixels[o] & 0xFF;       // the frames come in R, G, B (, A) order
            int g = pixels[o + 1] & 0xFF;
            int b = pixels[o + 2] & 0xFF;
            histogram[(r * 299 + g * 587 + b * 114) / 1000]++;   // brightness as the eye sees it
            int max = Math.max(r, Math.max(g, b));
            int min = Math.min(r, Math.min(g, b));
            if (max > GRAYISH_MIN && max < GRAYISH_MAX) {
                midR += r;
                midB += b;
                midN++;
                if (max - min < GRAYISH_MAX_SATURATION * max) {
                    grayR += r;
                    grayB += b;
                    grayN++;
                }
            }
        }
        // Median of the pixels that are NOT blown out (window / lamp left out): walk the histogram until half of them
        // are counted. If (nearly) everything is blown out, the median is 255 = "too bright".
        int unclipped = 0;
        for (int v = 0; v < CLIP_LEVEL; v++) {
            unclipped += histogram[v];
        }
        int median = 255;
        if (unclipped > 0) {
            int half = (unclipped + 1) / 2, seen = 0;
            for (int v = 0; v < CLIP_LEVEL; v++) {
                seen += histogram[v];
                if (seen >= half) {
                    median = v;
                    break;
                }
            }
        }
        medianBrightness = median;
        clippedShare = (count - unclipped) / (double) count;
        grayishShare = grayN / (double) count;
        if (grayishShare >= MIN_GRAYISH_SHARE) {
            blueOverRed = (grayB + 1.0) / (grayR + 1.0);
        } else if (midN > 0) {
            blueOverRed = (midB + 1.0) / (midR + 1.0);   // almost nothing grayish: the whole picture ("gray world")
        }
        if (SOFTWARE_BRIGHTNESS_ON) {
            applyBrightnessCurve(frame, median);
        }
        frameCount++;
        return null;
    }

    // The software brightness curve: the gamma that moves this picture's median to the target, smoothed over
    // pictures, applied to every pixel (all colors the same way, so the colors stay) with a lookup table (fast).
    private void applyBrightnessCurve(Mat frame, int median) {
        double m = Math.max(2, Math.min(253, median)) / 255.0;
        double wanted = Math.log(TARGET_BRIGHTNESS / 255.0) / Math.log(m);
        wanted = Math.max(MIN_GAMMA, Math.min(MAX_GAMMA, wanted));
        double g = gamma + GAMMA_SMOOTHING * (wanted - gamma);
        gamma = g;
        if (Math.abs(g - 1) < GAMMA_DEADBAND) {
            return;   // close enough: the picture stays untouched
        }
        if (Double.isNaN(lutGamma) || Math.abs(g - lutGamma) > 0.005) {
            for (int v = 0; v < 256; v++) {
                lutBytes[v] = (byte) Math.round(255 * Math.pow(v / 255.0, g));
            }
            lut.put(0, 0, lutBytes);
            lutGamma = g;
        }
        Core.LUT(frame, lut, frame);   // the alpha channel (255) stays 255
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    // Once per loop. Takes over the camera's exposure / white balance once it streams, then corrects them.
    public void update(VisionPortal portal) {
        long nowNanos = System.nanoTime();
        if (firstUpdateNanos == 0) {
            firstUpdateNanos = nowNanos;
        }
        cameraState = portal.getCameraState();
        int frames = frameCount;
        if (frames != lastSeenFrameCount) {   // a new picture arrived since the last loop
            lastSeenFrameCount = frames;
            lastNewFrameNanos = nowNanos;
        }
        if (cameraState != VisionPortal.CameraState.STREAMING) {
            return;
        }
        if (!setUp) {
            setUp = true;
            takeControl(portal);
            return;
        }
        long now = System.nanoTime();
        if ((now - lastLogNanos) / 1e9 >= LOG_PERIOD_S) {
            // In the robot log (adb logcat, tag CameraAutoExposure), so Claude can see what happened after a test.
            lastLogNanos = now;
            RobotLog.dd("CameraAutoExposure", statusText() + String.format(" | frames %d, grayish %.0f%%",
                    frameCount, grayishShare * 100));
        }
        if ((now - lastAdjustNanos) / 1e9 < ADJUST_PERIOD_S || frameCount < frameAtChange + FRAMES_AFTER_CHANGE
                || medianBrightness < 0) {
            return;   // too soon, or no picture taken with the last setting yet
        }
        boolean changed = false;
        if (manualExposure) {
            changed |= adjustBrightness();
        }
        if (manualWhiteBalance && WHITE_BALANCE_ON) {
            changed |= adjustWhiteBalance();
        }
        if (changed) {
            frameAtChange = frameCount;
            lastAdjustNanos = now;
        }
    }

    private void takeControl(VisionPortal portal) {
        StringBuilder n = new StringBuilder();
        exposure = portal.getCameraControl(ExposureControl.class);
        gain = portal.getCameraControl(GainControl.class);
        logCapabilities();
        if (exposure != null && exposure.isExposureSupported() && exposure.isModeSupported(ExposureControl.Mode.Manual)
                && exposure.setMode(ExposureControl.Mode.Manual)) {
            manualExposure = true;
            minExposureUs = Math.max(1, exposure.getMinExposure(TimeUnit.MICROSECONDS));
            maxExposureUs = Math.min(exposure.getMaxExposure(TimeUnit.MICROSECONDS), (long) (MAX_EXPOSURE_MS * 1000));
            if (maxExposureUs < minExposureUs) {
                maxExposureUs = exposure.getMaxExposure(TimeUnit.MICROSECONDS);
            }
            long current = exposure.getExposure(TimeUnit.MICROSECONDS);
            exposureUs = clip(current > 0 ? current : (long) (START_EXPOSURE_MS * 1000), minExposureUs, maxExposureUs);
            exposure.setExposure(exposureUs, TimeUnit.MICROSECONDS);
            if (gain != null && gain.getMaxGain() > gain.getMinGain()) {
                minGain = gain.getMinGain();
                maxGain = gain.getMaxGain();
                gainValue = clipInt(gain.getGain(), minGain, maxGain);
            } else {
                gain = null;
            }
        } else {
            n.append(SOFTWARE_BRIGHTNESS_ON ? "exposure: this camera can't be set (its own auto), our curve corrects it. "
                    : "!! exposure: this camera can't be set, its own auto decides (a window / lamp will darken it). ");
        }
        whiteBalance = portal.getCameraControl(WhiteBalanceControl.class);
        if (WHITE_BALANCE_ON && whiteBalance != null && whiteBalance.getMaxWhiteBalanceTemperature() > whiteBalance.getMinWhiteBalanceTemperature()
                && whiteBalance.setMode(WhiteBalanceControl.Mode.MANUAL)) {
            manualWhiteBalance = true;
            minKelvin = whiteBalance.getMinWhiteBalanceTemperature();
            maxKelvin = whiteBalance.getMaxWhiteBalanceTemperature();
            int current = whiteBalance.getWhiteBalanceTemperature();
            kelvin = clipInt(current > 0 ? current : 4600, minKelvin, maxKelvin);
            whiteBalance.setWhiteBalanceTemperature(kelvin);
        } else if (whiteBalance != null) {
            whiteBalance.setMode(WhiteBalanceControl.Mode.AUTO);   // at least undo a manual setting from earlier
            n.append("white balance: camera's own auto. ");
        }
        note = n.toString();
        frameAtChange = frameCount;
        lastAdjustNanos = System.nanoTime();
    }

    // Once, when the camera starts: what the camera says it can do, into the robot log (adb logcat, tag
    // CameraAutoExposure). Tells us after a test whether this webcam's exposure can be set.
    private void logCapabilities() {
        StringBuilder s = new StringBuilder("camera can do:");
        if (exposure == null) {
            s.append(" no exposure control;");
        } else {
            s.append(" exposure supported ").append(exposure.isExposureSupported()).append(", modes");
            for (ExposureControl.Mode m : ExposureControl.Mode.values()) {
                if (m != ExposureControl.Mode.Unknown && exposure.isModeSupported(m)) {
                    s.append(' ').append(m);
                }
            }
            s.append(String.format(", now %s, exposure %d-%d us (now %d);", exposure.getMode(),
                    exposure.getMinExposure(TimeUnit.MICROSECONDS), exposure.getMaxExposure(TimeUnit.MICROSECONDS),
                    exposure.getExposure(TimeUnit.MICROSECONDS)));
        }
        s.append(gain == null ? " no gain control;"
                : String.format(" gain %d-%d (now %d);", gain.getMinGain(), gain.getMaxGain(), gain.getGain()));
        RobotLog.ii("CameraAutoExposure", s.toString());
    }

    // More light when the median is too dark, less when too bright. Returns true if the camera was changed.
    private boolean adjustBrightness() {
        double ratio;
        if (clippedShare > MAX_CLIPPED_SHARE) {
            ratio = 1 / MAX_STEP;   // almost all white: really too bright
        } else {
            ratio = TARGET_BRIGHTNESS / Math.max(2.0, medianBrightness);
            if (Math.abs(Math.log(ratio)) < Math.log(1 + BRIGHTNESS_DEADBAND)) {
                return false;
            }
            ratio = Math.pow(ratio, PICTURE_GAMMA);   // brightness ratio -> light ratio
        }
        ratio = Math.max(1 / MAX_STEP, Math.min(MAX_STEP, ratio));
        if (ratio > 1) {
            // Darker than wanted: longer exposure first, then gain.
            if (exposureUs < maxExposureUs) {
                return setExposureUs(clip((long) (exposureUs * ratio), minExposureUs, maxExposureUs));
            }
            if (gain != null && gainValue < maxGain) {
                int step = (int) Math.ceil((maxGain - minGain) * (ratio - 1) * 0.5);
                return setGain(clipInt(gainValue + Math.max(1, step), minGain, maxGain));
            }
        } else {
            // Brighter than wanted: less gain first (less noise), then a shorter exposure.
            if (gain != null && gainValue > minGain) {
                int step = (int) Math.ceil((maxGain - minGain) * (1 - ratio) * 0.5);
                return setGain(clipInt(gainValue - Math.max(1, step), minGain, maxGain));
            }
            if (exposureUs > minExposureUs) {
                return setExposureUs(clip((long) (exposureUs * ratio), minExposureUs, maxExposureUs));
            }
        }
        return false;   // already at the end of the range
    }

    // Grayish things too blue = raise the kelvin (the camera then takes blue out), too red / yellow = lower it.
    private boolean adjustWhiteBalance() {
        double error = Math.log(blueOverRed);
        if (Math.abs(error) < WB_DEADBAND) {
            return false;
        }
        int step = (int) Math.round(Math.max(-WB_MAX_STEP_K, Math.min(WB_MAX_STEP_K, error * WB_KELVIN_PER_UNIT)));
        int newKelvin = clipInt(kelvin + step, minKelvin, maxKelvin);
        if (newKelvin == kelvin) {
            return false;
        }
        if (whiteBalance.setWhiteBalanceTemperature(newKelvin)) {
            kelvin = newKelvin;
            return true;
        }
        return false;
    }

    private boolean setExposureUs(long us) {
        if (us == exposureUs) {
            return false;
        }
        if (exposure.setExposure(us, TimeUnit.MICROSECONDS)) {
            exposureUs = us;
            return true;
        }
        return false;
    }

    private boolean setGain(int g) {
        if (g == gainValue) {
            return false;
        }
        if (gain.setGain(g)) {
            gainValue = g;
            return true;
        }
        return false;
    }

    // Gives the camera its own automatic back (call before visionPortal.close()).
    public void restoreCameraAuto(VisionPortal portal) {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }
        if (manualExposure && exposure != null) {
            for (ExposureControl.Mode m : new ExposureControl.Mode[]{ExposureControl.Mode.AperturePriority,
                    ExposureControl.Mode.ContinuousAuto, ExposureControl.Mode.Auto}) {
                if (exposure.isModeSupported(m) && exposure.setMode(m)) {
                    break;
                }
            }
        }
        if (manualWhiteBalance && whiteBalance != null) {
            whiteBalance.setMode(WhiteBalanceControl.Mode.AUTO);
        }
    }

    // null = the camera works. Otherwise a warning with what to do (show it at the TOP of the telemetry).
    public String problemText() {
        if (firstUpdateNanos == 0) {
            return null;
        }
        long now = System.nanoTime();
        double sinceStart = (now - firstUpdateNanos) / 1e9;
        if (cameraState == VisionPortal.CameraState.ERROR) {
            return "!! CAMERA NOT WORKING (camera ERROR). " + POWER_CYCLE_HELP;
        }
        if (cameraState != VisionPortal.CameraState.STREAMING) {
            if (sinceStart > CAMERA_START_TIMEOUT_S) {
                return String.format("!! CAMERA NOT WORKING (no picture for %.0f s, state %s). %s",
                        sinceStart, cameraState, POWER_CYCLE_HELP);
            }
            return null;   // still starting up
        }
        double sincePicture = (now - lastNewFrameNanos) / 1e9;
        if (sincePicture > NO_PICTURE_TIMEOUT_S) {
            return String.format("!! CAMERA STOPPED SENDING PICTURES (%.0f s). %s", sincePicture, POWER_CYCLE_HELP);
        }
        return null;
    }

    // One telemetry line.
    public String statusText() {
        if (problemText() != null) {
            return "NOT WORKING (see the !! line at the top)";
        }
        if (!setUp) {
            return note;
        }
        StringBuilder s = new StringBuilder();
        if (SOFTWARE_BRIGHTNESS_ON) {
            double g = gamma;
            double after = medianBrightness < 0 ? -1
                    : 255 * Math.pow(Math.max(0, medianBrightness) / 255.0, Math.abs(g - 1) < GAMMA_DEADBAND ? 1 : g);
            s.append(String.format("brightness from camera %.0f -> after our curve %.0f (target %.0f, gamma %.2f)",
                    medianBrightness, after, TARGET_BRIGHTNESS, g));
        } else {
            s.append(String.format("brightness %.0f (target %.0f)", medianBrightness, TARGET_BRIGHTNESS));
        }
        // How much of the picture is blown out (window, lamp) and so left out of the measurement.
        s.append(String.format(", %.0f%% white (ignored)", clippedShare * 100));
        if (manualExposure) {
            s.append(String.format(", exposure %.1f ms", exposureUs / 1000.0));
            if (gain != null) {
                s.append(String.format(", gain %d (%d-%d)", gainValue, minGain, maxGain));
            }
        }
        if (manualWhiteBalance) {
            s.append(String.format(", WB %d K (blue/red %.2f)", kelvin, blueOverRed));
        }
        if (!note.isEmpty()) {
            s.append("  ").append(note);
        }
        return s.toString();
    }

    private static long clip(long v, long lo, long hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static int clipInt(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
