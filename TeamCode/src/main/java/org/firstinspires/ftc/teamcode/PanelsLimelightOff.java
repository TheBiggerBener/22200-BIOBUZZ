package org.firstinspires.ftc.teamcode;

import com.bylazar.limelightproxy.LimelightProxyConfig;

/**
 * Turns OFF Panels' Limelight pass-through.
 *
 * Why: FTC Dashboard 0.6.0 and Panels each forward the Limelight's web pages through the Control
 * Hub, and both claim the same ports (5800, 5801, 5805, 5807). With both on, the Robot Controller
 * app crashes at startup with "Address already in use". Only one may run. For now FTC Dashboard
 * does the forwarding, so the Limelight view is in FTC Dashboard (http://192.168.43.1:8080/dash).
 *
 * To give the Limelight view back to Panels instead: delete this file AND put FTC Dashboard back
 * to 0.5.1 in TeamCode/build.gradle (0.6.0 has no switch to turn its own forwarding off).
 *
 * Panels finds this class by itself; nothing needs to call it.
 */
public class PanelsLimelightOff extends LimelightProxyConfig {
    public PanelsLimelightOff() {
        setEnabled(false);
    }
}
