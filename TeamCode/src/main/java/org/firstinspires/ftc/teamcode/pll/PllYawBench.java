package org.firstinspires.ftc.teamcode.pll;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.Servo;

/** Isolated positional-servo exercise. No automatic sweep; no flywheels or drivetrain. */
@Disabled
@TeleOp(name="PLL 2: Calibrated yaw bench",group="Power Potatoes")
public final class PllYawBench extends LinearOpMode {
    private static final boolean COACH_APPROVED_UNLOADED_TEST=false;
    // Fill only after checking the actual servo mode, linkage, cable limits and pulse mapping.
    private static final double LOW=Double.NaN,CENTER=Double.NaN,HIGH=Double.NaN;
    @Override public void runOpMode() {
        if(!COACH_APPROVED_UNLOADED_TEST||!Double.isFinite(LOW)||!Double.isFinite(CENTER)||
           !Double.isFinite(HIGH)||LOW<0||HIGH>1||!(LOW<CENTER&&CENTER<HIGH))
            throw new IllegalStateException("Calibrate safe PWM positions and approve the unloaded test first");
        Servo yaw=hardwareMap.get(Servo.class,"yaw");
        telemetry.addLine("No command during INIT. START commands calibrated CENTER.");
        telemetry.addLine("Hold right bumper and D-pad to jog; B exits. Keep mechanism unloaded.");
        telemetry.update();waitForStart();if(isStopRequested())return;
        double command=CENTER,last=System.nanoTime()*1e-9;
        yaw.setPosition(command);
        while(opModeIsActive()&&!gamepad1.b) {
            double now=System.nanoTime()*1e-9,dt=Math.min(.05,Math.max(0,now-last));last=now;
            // 0.08 position units/s is a MODELED gentle bench rate, not a turret speed specification.
            if(gamepad1.right_bumper) {
                double direction=(gamepad1.dpad_right?1:0)-(gamepad1.dpad_left?1:0);
                command=Math.max(LOW,Math.min(HIGH,command+direction*.08*dt));
                yaw.setPosition(command);
            }
            telemetry.addData("Command, NOT measured angle",command);telemetry.update();idle();
        }
        // No blind recenter on exit: that could sweep an unknown obstruction.
    }
}
