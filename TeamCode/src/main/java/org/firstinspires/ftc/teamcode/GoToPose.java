package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Drives the robot to a spot on the field (X / Y in cm, heading in degrees) using the odometry position.
// Used by Main TeleOp's go home (SQUARE) and by experimental/GoHomeTuner, so the numbers tuned there work the same
// in Main. (2026-12-07)
//
// Driving (X / Y together, straight at the target):
//   power = KP * distance still to go  -  KD * speed   (+ KS, a small extra push, while not there yet)
//   KP = how hard it pulls toward the target, KD = brakes it so it doesn't overshoot,
//   KS = the least power that still moves the robot, so it doesn't stall just short of the target.
//   Never more than MAX.
// Turning works the same way, in degrees and degrees per second.
// Arrived = closer than doneCm, straighter than doneDeg, and (almost) standing still.
//
// Directions: X = forward, Y = left, heading + = counterclockwise (the Pinpoint's way).
// Outputs are for our mecanum code: forwardPower (+ = forward), rightPower (+ = right),
// clockwisePower (+ = turns clockwise), all in the ROBOT's own frame.
public class GoToPose {

    // Gains (set them right after making the object).
    public double driveKp, driveKd, driveKs, driveMax;
    public double turnKp, turnKd, turnKs, turnMax;
    public double doneCm, doneDeg;
    public double doneSpeedCmPerS = 5;     // "standing still" for the arrived check
    public double doneTurnDegPerS = 10;

    // Results of the last update(), for the telemetry.
    public double forwardPower, rightPower, clockwisePower;
    public double distanceCm, headingErrorDeg, speedCmPerS;

    // Speed is worked out from how far the position moved since the last loop, smoothed a little.
    private static final double SPEED_SMOOTHING = 0.5;   // 1 = no smoothing, smaller = smoother but later
    private boolean haveLast = false;
    private double lastX, lastY;
    private long lastNanos;
    private double velX, velY;   // cm/s, field frame

    // Call when a new drive starts, so an old speed doesn't carry over.
    public void reset() {
        haveLast = false;
        velX = 0;
        velY = 0;
    }

    // One step. Position and target in the odometry frame (cm, degrees); turnRate in deg/s (+ = counterclockwise).
    // Returns true when arrived. Read forwardPower / rightPower / clockwisePower afterwards.
    public boolean update(double xCm, double yCm, double headingDeg, double turnRateDegPerS,
                          double targetXCm, double targetYCm, double targetHeadingDeg) {
        long now = System.nanoTime();
        if (haveLast) {
            double dt = (now - lastNanos) / 1e9;
            if (dt > 0.0005) {
                velX += SPEED_SMOOTHING * ((xCm - lastX) / dt - velX);
                velY += SPEED_SMOOTHING * ((yCm - lastY) / dt - velY);
            }
        }
        haveLast = true;
        lastX = xCm;
        lastY = yCm;
        lastNanos = now;
        speedCmPerS = Math.hypot(velX, velY);

        // ---- drive: a push toward the target, braked by the speed (field frame)
        double errX = targetXCm - xCm;
        double errY = targetYCm - yCm;
        distanceCm = Math.hypot(errX, errY);
        double ux = driveKp * errX - driveKd * velX;
        double uy = driveKp * errY - driveKd * velY;
        double u = Math.hypot(ux, uy);
        if (u > 1e-9) {
            double wanted = u;
            if (distanceCm > doneCm) {
                wanted += driveKs;   // not there yet: enough power to really move
            }
            wanted = Math.min(wanted, driveMax);
            ux *= wanted / u;
            uy *= wanted / u;
        }
        // Field frame -> the robot's own frame (the robot may be turned).
        double h = Math.toRadians(headingDeg);
        double forward = ux * Math.cos(h) + uy * Math.sin(h);
        double left = -ux * Math.sin(h) + uy * Math.cos(h);
        forwardPower = forward;
        rightPower = -left;

        // ---- turn (+ = counterclockwise here)
        headingErrorDeg = AngleUnit.normalizeDegrees(targetHeadingDeg - headingDeg);
        double t = turnKp * headingErrorDeg - turnKd * turnRateDegPerS;
        if (Math.abs(headingErrorDeg) > doneDeg && t != 0) {
            t += Math.signum(t) * turnKs;
        }
        t = Range.clip(t, -turnMax, turnMax);
        clockwisePower = -t;   // our drive code: + turn = clockwise

        return distanceCm < doneCm && Math.abs(headingErrorDeg) < doneDeg
                && speedCmPerS < doneSpeedCmPerS && Math.abs(turnRateDegPerS) < doneTurnDegPerS;
    }
}
