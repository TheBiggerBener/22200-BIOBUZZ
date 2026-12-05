package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** The main teleop for the BLUE alliance: LlDrivemode, aiming at the blue hive. */
@TeleOp(name = "TELEOP BLUE", group = "!match")
public class LlDrivemodeBlue extends LlDrivemode {
    public LlDrivemodeBlue() {
        alliance = false;
    }
}
