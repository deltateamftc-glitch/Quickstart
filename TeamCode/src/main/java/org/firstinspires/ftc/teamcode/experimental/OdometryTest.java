package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev9AxisImuOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Two-wheel odometry test: a plain mecanum drive plus position tracking with two odometry pods and the IMU.
//
// Hardware (seen from above, front of the robot = up):
//   - FORWARD pod: rolls when the robot drives forward / back. Plugged into ENCODER port 0 of the Control Hub.
//     8.5 cm LEFT of the robot center, 13 cm BEHIND it.
//   - SIDEWAYS pod: rolls when the robot strafes. Plugged into ENCODER port 1 of the Expansion Hub.
//     3.5 cm RIGHT of the robot center, 16 cm BEHIND it.
//   - IMU "imu" gives the heading (which way the robot faces).
//   Pods: REV 2 in (50.8 mm) omni wheel + REV Through Bore Encoder (8192 counts per wheel turn).
//
// The pods are read straight from the hub by hub + port number (like the "raw encoder ports" telemetry),
// NOT through a motor's config name. So renaming or moving motors in the DS config can't break the odometry.
// (In the DS config these encoder ports belong to motors "m1" (Control Hub port 0) and "m3" (Expansion Hub
// port 1). Those motors must never use RUN_USING_ENCODER / RUN_TO_POSITION: they would read the pods.)
//
// Coordinates (the usual FTC / Pedro Pathing way), measured from where the robot was at INIT (or the last reset):
//   X = forward (the way the robot faced at the start), Y = LEFT, heading = counter-clockwise is positive.
//
// Controls: left stick = drive / strafe, right stick = turn, OPTIONS = reset position and heading to 0.
// Tracking already runs during INIT, and the wheels are loose (FLOAT) until START, so you can push the robot
// by hand to check the pods. After START the wheels brake.
//
// HOW TO CHECK / CALIBRATE (see FEATURE_LIST.md for the same steps):
//   1) Signs: in INIT, push the robot forward -> X must go UP. Push it to the LEFT -> Y must go UP.
//      If one goes the wrong way, flip FORWARD_POD_REVERSED or SIDEWAYS_POD_REVERSED.
//   2) Distance: put the robot next to a tape measure, OPTIONS, push it exactly 100 cm straight forward.
//      Telemetry "forward pod" shows the ticks. FORWARD_TICKS_PER_CM = those ticks / 100.
//      Same sideways (push 100 cm to the left) for SIDEWAYS_TICKS_PER_CM.
//   3) Offsets: OPTIONS, then turn on the spot 5 full turns and stop. X and Y should stay near 0 (a few cm is
//      normal: the robot never turns perfectly around the wheel center).
//      If they drift a lot only while turning, the pod offsets (cm values below) need fixing.
@TeleOp(name = "Odometry Test", group = "Test")
public class OdometryTest extends LinearOpMode {

    // ---------------------------------------------------------------- odometry pods
    // Where each pod is plugged in: which hub, which ENCODER port (0-3).
    static final boolean FORWARD_POD_ON_CONTROL_HUB = true;    // true = Control Hub, false = Expansion Hub
    static final int FORWARD_POD_PORT = 0;
    static final boolean SIDEWAYS_POD_ON_CONTROL_HUB = false;
    static final int SIDEWAYS_POD_PORT = 1;

    // Estimate: 8192 counts per turn / (pi * 5.08 cm wheel) = about 513 ticks per cm. Replace with the measured value.
    static final double ENCODER_COUNTS_PER_REV = 8192;   // REV Through Bore Encoder (V1 and V2 both)
    static final double POD_WHEEL_DIAMETER_CM = 5.08;    // REV 2 in omni wheel
    static final double ESTIMATED_TICKS_PER_CM = ENCODER_COUNTS_PER_REV / (Math.PI * POD_WHEEL_DIAMETER_CM);
    static final double FORWARD_TICKS_PER_CM = ESTIMATED_TICKS_PER_CM;    // measure: ticks for 100 cm / 100
    static final double SIDEWAYS_TICKS_PER_CM = ESTIMATED_TICKS_PER_CM;   // measure: ticks for 100 cm / 100

    // Flip one of these if pushing forward makes X go down, or pushing left makes Y go down.
    static final boolean FORWARD_POD_REVERSED = false;
    static final boolean SIDEWAYS_POD_REVERSED = false;

    // Where the pods are, measured from the robot center = the middle of the four drive wheels.
    // X / Y on the screen is the position of exactly this point. Any point would work for the math, as long as
    // all distances are measured from the same one; the wheel center is best because a mecanum robot turns around it.
    // Only these two matter for the math (see updateOdometry); the other two are written down for reference.
    static final double FORWARD_POD_LEFT_CM = 8.5;         // forward pod: 8.5 cm LEFT of center (right = negative)
    static final double SIDEWAYS_POD_FORWARD_CM = -16.0;   // sideways pod: 16 cm BEHIND center (in front = positive)
    //               FORWARD_POD_FORWARD_CM  = -13.0;      // (not needed: moving the forward pod forward/back changes nothing)
    //               SIDEWAYS_POD_LEFT_CM    = -3.5;       // (not needed: same for the sideways pod left/right)

    // ---------------------------------------------------------------- driving
    static final double MAX_POWER = 0.6;   // gentle on purpose: less wheel slip, easier to check the numbers

    static final Rev9AxisImuOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            Rev9AxisImuOrientationOnRobot.LogoFacingDirection.UP;
    static final Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection I2C_PORT_DIRECTION =
            Rev9AxisImuOrientationOnRobot.I2cPortFacingDirection.FORWARD;

    // ---------------------------------------------------------------- odometry state
    LynxModule controlHub, expansionHub;          // null if not found
    LynxModule.BulkData controlData, expansionData;   // this loop's reading of each hub (null if the hub is missing)
    IMU imu;
    double x = 0, y = 0;            // cm, field coordinates (from the start / last reset)
    double lastHeading = 0;         // radians
    int lastForwardTicks = 0, lastSidewaysTicks = 0;
    int forwardTicksAtReset = 0, sidewaysTicksAtReset = 0;

    @Override
    public void runOpMode() {
        // Find the two hubs. The Control Hub is the "parent"; the Expansion Hub hangs off it.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.isParent()) controlHub = hub;
            else expansionHub = hub;
        }

        // ---- drive motors (goBILDA). No encoders used: plain power.
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "mec0");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "mec1");
        DcMotor rearLeft   = hardwareMap.get(DcMotor.class, "mec2");
        DcMotor rearRight  = hardwareMap.get(DcMotor.class, "mec3");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        rearLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] driveMotors = {frontLeft, frontRight, rearLeft, rearRight};
        for (DcMotor m : driveMotors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // loose during INIT: push by hand
        }

        // ---- IMU
        imu = hardwareMap.get(IMU.class, "imu");
        boolean imuOk = imu.initialize(new IMU.Parameters(
                new Rev9AxisImuOrientationOnRobot(LOGO_DIRECTION, I2C_PORT_DIRECTION)));

        // ---- set both pod encoders back to 0 on the hub
        String forwardPodReset = resetPodEncoder(FORWARD_POD_ON_CONTROL_HUB ? controlHub : expansionHub, FORWARD_POD_PORT);
        String sidewaysPodReset = resetPodEncoder(SIDEWAYS_POD_ON_CONTROL_HUB ? controlHub : expansionHub, SIDEWAYS_POD_PORT);

        readHubs();
        resetPosition();

        // ---- INIT: tracking already runs, so the pods can be checked by pushing the robot
        while (opModeInInit()) {
            readHubs();
            if (gamepad1.optionsWasPressed()) resetPosition();
            updateOdometry();
            telemetry.addLine("INIT: wheels are loose, push the robot by hand to test. OPTIONS = reset to 0.");
            telemetry.addData("IMU initialized", imuOk);
            telemetry.addData("forward pod encoder", forwardPodReset);
            telemetry.addData("sideways pod encoder", sidewaysPodReset);
            showTelemetry();
        }

        for (DcMotor m : driveMotors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        while (opModeIsActive()) {
            readHubs();
            if (gamepad1.optionsWasPressed()) resetPosition();

            // ---- plain robot-centric mecanum drive
            double drive  = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn   = gamepad1.right_stick_x;
            double denominator = Math.max(Math.abs(drive) + Math.abs(strafe) + Math.abs(turn), 1.0);
            frontLeft.setPower((drive + strafe + turn) / denominator * MAX_POWER);
            frontRight.setPower((drive - strafe - turn) / denominator * MAX_POWER);
            rearLeft.setPower((drive - strafe + turn) / denominator * MAX_POWER);
            rearRight.setPower((drive + strafe - turn) / denominator * MAX_POWER);

            updateOdometry();
            telemetry.addLine("Left stick = drive / strafe, right stick = turn, OPTIONS = reset to 0");
            showTelemetry();
        }
    }

    // Sets the hub's count on one encoder port back to 0. The hub can only do that through the motor that the
    // DS config puts on that port (now "m1" / "m3"), so this looks for whichever motor is configured there.
    // Even without a reset the odometry works: it always counts from the value it saw at the start.
    String resetPodEncoder(LynxModule hub, int port) {
        if (hub == null) return "NOT reset: hub not found";
        for (DcMotor m : hardwareMap.getAll(DcMotor.class)) {
            if (m.getPortNumber() == port
                    && m.getController().getConnectionInfo().equals(hub.getConnectionInfo())) {
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // this motor is not driven here anyway
                java.util.Set<String> names = hardwareMap.getNamesOf(m);
                return "reset to 0 (through motor " + (names.isEmpty() ? "?" : names.iterator().next()) + ")";
            }
        }
        return "NOT reset: no motor configured on that port (counting from the start value instead)";
    }

    // One fresh reading of everything on each hub (all 4 encoder ports at once), once per loop.
    void readHubs() {
        controlData = controlHub != null ? controlHub.getBulkData() : null;
        expansionData = expansionHub != null ? expansionHub.getBulkData() : null;
    }

    // One pod's count, straight from the hub (0 if that hub is missing; the telemetry then warns).
    int podTicks(boolean onControlHub, int port, boolean reversed) {
        LynxModule.BulkData data = onControlHub ? controlData : expansionData;
        if (data == null) return 0;
        int ticks = data.getMotorCurrentPosition(port);
        return reversed ? -ticks : ticks;
    }

    int forwardPodTicks() {
        return podTicks(FORWARD_POD_ON_CONTROL_HUB, FORWARD_POD_PORT, FORWARD_POD_REVERSED);
    }

    int sidewaysPodTicks() {
        return podTicks(SIDEWAYS_POD_ON_CONTROL_HUB, SIDEWAYS_POD_PORT, SIDEWAYS_POD_REVERSED);
    }

    void resetPosition() {
        imu.resetYaw();
        x = 0;
        y = 0;
        lastHeading = 0;   // resetYaw makes the IMU read 0 from now on
        lastForwardTicks = forwardPodTicks();
        lastSidewaysTicks = sidewaysPodTicks();
        forwardTicksAtReset = lastForwardTicks;
        sidewaysTicksAtReset = lastSidewaysTicks;
    }

    // Called every loop (after readHubs): adds the small move since the last loop to the position.
    void updateOdometry() {
        int forwardTicks = forwardPodTicks();
        int sidewaysTicks = sidewaysPodTicks();
        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // 1) How far each pod rolled since the last loop (cm), and how much the robot turned (radians).
        double forwardCm = (forwardTicks - lastForwardTicks) / FORWARD_TICKS_PER_CM;
        double sidewaysCm = (sidewaysTicks - lastSidewaysTicks) / SIDEWAYS_TICKS_PER_CM;
        double turned = AngleUnit.normalizeRadians(heading - lastHeading);   // handles the jump at +-180 deg

        // 2) Take out the part of the rolling that comes only from TURNING.
        //    When the robot turns left (counter-clockwise) on the spot, a pod that is LEFT of the center rolls
        //    backward by (its left distance * turn angle), and a pod BEHIND the center gets pushed to the right.
        //    Those moves are not real driving, so we add them back.
        double robotForward = forwardCm + FORWARD_POD_LEFT_CM * turned;
        double robotLeft = sidewaysCm - SIDEWAYS_POD_FORWARD_CM * turned;

        // 3) Turn the robot's own "forward / left" move into field X / Y, using the heading halfway through the move.
        double midHeading = lastHeading + turned / 2;
        x += robotForward * Math.cos(midHeading) - robotLeft * Math.sin(midHeading);
        y += robotForward * Math.sin(midHeading) + robotLeft * Math.cos(midHeading);

        lastForwardTicks = forwardTicks;
        lastSidewaysTicks = sidewaysTicks;
        lastHeading = heading;
    }

    void showTelemetry() {
        if (controlData == null) telemetry.addLine("!! Control Hub not found: no odometry !!");
        if (expansionData == null) telemetry.addLine("!! Expansion Hub not found: no sideways pod !!");
        telemetry.addData("X (forward)", "%.1f cm", x);
        telemetry.addData("Y (left)", "%.1f cm", y);
        telemetry.addData("heading", "%.1f deg", Math.toDegrees(lastHeading));
        int forwardSinceReset = lastForwardTicks - forwardTicksAtReset;
        int sidewaysSinceReset = lastSidewaysTicks - sidewaysTicksAtReset;
        telemetry.addData("forward pod since reset", "%d ticks = %.1f cm",
                forwardSinceReset, forwardSinceReset / FORWARD_TICKS_PER_CM);
        telemetry.addData("sideways pod since reset", "%d ticks = %.1f cm",
                sidewaysSinceReset, sidewaysSinceReset / SIDEWAYS_TICKS_PER_CM);
        // Diagnostic: the raw count of EVERY encoder port of every hub, whatever the DS config says.
        // Push the robot: the ports the pods are really plugged into are the ones whose numbers change.
        telemetry.addLine("--- raw encoder ports (pods: Control Hub p" + FORWARD_POD_PORT
                + ", Expansion Hub p" + SIDEWAYS_POD_PORT + ")");
        showRawPorts("Control Hub", controlData);
        showRawPorts("Expansion Hub", expansionData);
        telemetry.update();
    }

    void showRawPorts(String name, LynxModule.BulkData d) {
        if (d == null) return;
        telemetry.addData(name, "p0 %d | p1 %d | p2 %d | p3 %d",
                d.getMotorCurrentPosition(0), d.getMotorCurrentPosition(1),
                d.getMotorCurrentPosition(2), d.getMotorCurrentPosition(3));
    }
}
