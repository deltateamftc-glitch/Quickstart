package org.firstinspires.ftc.teamcode.experimental;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// AUTO KAMERA NÉLKÜL (2026-12-10h): the same autonomous as "Auto kamerával" (MainAuto), but the camera is not used
// at all (our webcam is not reliable): only the odometry.
//   1) drives to the first shooting spot and shoots into the cell that starts UP,
//   2) picks up the 4 pollen of our GARDEN (the row along the audience wall, from the A1 / F6 corner),
//   3) PARKS in our LOADING ZONE (5 points, counts toward the SWARM ranking point). No second shot: without the camera
//      we can't know whether the HIVE has tipped.
// Everything (numbers, path, safety) lives in MainAuto; this class only switches the camera off.
@Autonomous(name = "Auto kamera nélkül", group = "Auto", preselectTeleOp = "Main TeleOp")
public class MainAutoNoCamera extends MainAuto {
    @Override
    protected boolean useCamera() {
        return false;
    }
}
