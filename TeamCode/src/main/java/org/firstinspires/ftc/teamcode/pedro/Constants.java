package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.OptionalDouble;

// Pedro Pathing settings for OUR robot (2026-12-08). Pedro works in INCHES and RADIANS (heading 0 = facing +X,
// + = counterclockwise). Our own code (Main) works in cm / degrees and converts in one place: teamcode/PedroOdometry.
//
// The odometry: two goBILDA 4-Bar odometry pods (32 mm wheel) on a goBILDA Pinpoint, Expansion Hub I2C bus 1,
// DS config name "pinpoint". X pod = measures forward, Y pod = measures sideways. Forward = the intake side.
// All the numbers live HERE now (they used to be PINPOINT_* in MainTeleOp). Every OpMode that uses the Pinpoint
// (Main, Pinpoint Calibration, Go Home Tuner, Secondary) reads them from here, so there is only one place to change.
public class Constants {

    // ------------------------------------------------------------ Pinpoint odometry
    public static final String PINPOINT_NAME = "pinpoint";
    // Pod offsets from the turning center, from the CAD top view "odometria_felulnezet_v10" (Vault/Robot/images).
    // goBILDA's / Pedro's sign rule: X pod offset = how far LEFT of the center the X (forward) pod is (right = minus),
    // Y pod offset = how far FORWARD of the center the Y (sideways) pod is (behind = minus).
    //   X pod: 56.95 mm to the RIGHT  -> -56.95
    //   Y pod: 80.8 mm BEHIND          -> -80.8
    public static final double X_POD_OFFSET_MM = -56.95;
    public static final double Y_POD_OFFSET_MM = -80.8;
    // Encoder counts per mm of wheel travel. OUR PODS ARE goBILDA 4-BAR ODOMETRY PODS (32 mm wheel), from the same kit
    // as the Pinpoint (team, 2026-12-08). goBILDA's own number for them is 19.89436789 counts per mm (the same value
    // the SDK's GoBildaPinpointDriver uses for GoBildaOdometryPods.goBILDA_4_BAR_POD, and Pedro's default pod type).
    // Until 2026-12-08 this was 51.33 (a REV Through Bore guess), so every distance read about 2.6x too SHORT.
    // A Swingarm pod (35 mm wheel) would be 13.26291192. Check: push exactly 100 cm, "pods since reset" X ~100 cm
    // (about 19,900 counts).
    public static final double TICKS_PER_MM = 19.89436789;
    // Push forward (intake first): X must go UP. Push left (Control Hub side): Y must go UP. Wrong = flip it here.
    public static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    // REVERSED since 2026-12-07 (with FORWARD the Y reading went the wrong way on the robot).
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // Pedro's Pinpoint localizer, with the numbers above. Units: offsets in mm, encoder resolution in counts per mm,
    // positions out in INCHES (Pedro's standard).
    // resetMode NONE: we reset the Pinpoint ourselves first (teamcode/PinpointReset: it also checks that the robot
    // stood still while the gyro calibrated, and works around the SDK driver throwing away a reset).
    public static final PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(PINPOINT_NAME);
        c.xPodOffset.set(X_POD_OFFSET_MM);
        c.yPodOffset.set(Y_POD_OFFSET_MM);
        c.offsetUnits.set(DistanceUnit.MM);
        c.ticksPerUnit.set(OptionalDouble.of(TICKS_PER_MM));
        c.encoderResolutionUnit.set(DistanceUnit.MM);
        c.xPodDirection.set(X_POD_DIRECTION);
        c.yPodDirection.set(Y_POD_DIRECTION);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.resetMode.set(PinpointLocalizer.ResetMode.NONE);
    });

    public static PinpointLocalizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    // ------------------------------------------------------------ drivetrain (for Pedro's tuners / tests only;
    // Main drives the wheels with its own field-centric code)
    // mec0 = front-left, mec1 = front-right, mec2 = rear-left, mec3 = rear-right; the left side is reversed.
    public static final MecanumConfig driveConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("mec0");
        c.frontRightName.set("mec1");
        c.backLeftName.set("mec2");
        c.backRightName.set("mec3");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, driveConfig);
    }

    // ------------------------------------------------------------ follower (path following)
    // NOT SET UP YET: Pedro's path following ("Foresight") must be tuned on the robot first (Foresight Tuner on the
    // Pedro tuning page, http://192.168.43.1:10158), after the odometry is proven right. Until then this returns null
    // and Main drives to the shooting spot with our own GoToPose controller, using Pedro's position.
    public static Follower create(HardwareMap h) {
        // return new Follower(createLocalizer(h), createDrivetrain(h), new Foresight(foresightConfig));
        return null;
    }
}
