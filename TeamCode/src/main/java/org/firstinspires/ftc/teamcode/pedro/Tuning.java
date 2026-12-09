package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;

// Pedro's tuners that show up on the Pedro tuning page (2026-12-08): on the robot's Wi-Fi open
// http://192.168.43.1:10158 on the computer. Each one walks you through its steps there.
public class Tuning {

    // Checks the Pinpoint pod directions and measures the pod offsets (and, with "Custom" pods, the counts per inch:
    // our REV pods are "Custom"; the push distance is in INCHES).
    @Tuner
    static Procedure pinpoint() {
        return new PinpointTuner();
    }

    // Finds which way each drive wheel spins.
    @Tuner
    static Procedure mecanum() {
        return new MecanumTuner();
    }
}
