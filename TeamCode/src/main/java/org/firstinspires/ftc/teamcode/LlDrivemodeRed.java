package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** The main teleop for the RED alliance: LlDrivemode, aiming at the red hive. */
@TeleOp(name = "TELEOP RED", group = "!match")
public class LlDrivemodeRed extends LlDrivemode {
    public LlDrivemodeRed() {
        alliance = true;
    }
}
