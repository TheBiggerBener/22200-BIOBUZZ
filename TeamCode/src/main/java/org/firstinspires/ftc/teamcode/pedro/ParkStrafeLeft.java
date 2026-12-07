package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Dead-reckoning park: strafe left for a fixed number of seconds, then stop.
 *
 * No Pedro Pathing, no Pinpoint odometry, no Limelight, no intakeOuttake.
 * Nothing but the four drive motors and a stopwatch, so none of the path
 * tuning that is currently unreliable can affect it. The trade-off is that it
 * has no idea where the robot actually is -- it just pushes left for a moment
 * and hopes that is enough to clear the starting tile. Battery voltage changes
 * how far it goes, so a fresh battery travels noticeably further than a low one.
 *
 * Motor names and directions are copied from the existing drivetrain setup
 * (LlDrivemode and pedro/Constants agree): left side FORWARD, right side
 * REVERSE. The strafe mix below is the teleop mecanum formula with x negative,
 * which is the left direction on this robot.
 *
 * Everything here is public on purpose, so another autonomous can reuse the
 * pieces (see strafeLeft / stopDriving) instead of copying the mix by hand.
 */
@Autonomous(name = "ParkStrafeLeft", group = "auto")
public class ParkStrafeLeft extends LinearOpMode {

    /** How long to drive. Short on purpose -- this only needs to clear the tile. */
    public static final double STRAFE_SECONDS = 1.25;

    /**
     * How hard to drive. Strafing is the weakest direction on a mecanum
     * drivetrain (the rollers waste a lot of it), so this is higher than you
     * would use to drive forward. Raise or lower THIS to change how far it
     * goes, and leave STRAFE_SECONDS alone -- power is the safer knob, because
     * a longer timer compounds any drift.
     */
    public static final double STRAFE_POWER = 0.4;

    /** Seconds to sit still before moving, so you can let a partner clear out. */
    public static final double START_DELAY_SECONDS = 0.0;

    public DcMotorEx frontLeft, backLeft, frontRight, backRight;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
        backLeft.setDirection(DcMotorEx.Direction.FORWARD);
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);

        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        setZeroPower(DcMotorEx.ZeroPowerBehavior.BRAKE);
        stopDriving();

        telemetry.addLine("Timed park - strafes LEFT, no odometry or vision");
        telemetry.addData("seconds", STRAFE_SECONDS);
        telemetry.addData("power", STRAFE_POWER);
        telemetry.addData("start delay", START_DELAY_SECONDS);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < START_DELAY_SECONDS) {
            telemetry.addData("waiting", "%.2f s", START_DELAY_SECONDS - timer.seconds());
            telemetry.update();
        }

        timer.reset();
        while (opModeIsActive() && timer.seconds() < STRAFE_SECONDS) {
            strafeLeft(STRAFE_POWER);
            telemetry.addData("strafing left", "%.2f / %.2f s", timer.seconds(), STRAFE_SECONDS);
            telemetry.update();
        }

        stopDriving();
        telemetry.addLine("parked - motors stopped");
        telemetry.update();
    }

    /**
     * Mecanum mix for a pure left strafe, straight out of the teleop formula
     * (y = 0, rx = 0, x = -power): the diagonals pull against each other so
     * the robot slides sideways instead of turning.
     */
    public void strafeLeft(double power) {
        frontLeft.setPower(-power);
        backLeft.setPower(power);
        frontRight.setPower(power);
        backRight.setPower(-power);
    }

    public void stopDriving() {
        frontLeft.setPower(0.0);
        backLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backRight.setPower(0.0);
    }

    public void setMode(DcMotor.RunMode mode) {
        frontLeft.setMode(mode);
        backLeft.setMode(mode);
        frontRight.setMode(mode);
        backRight.setMode(mode);
    }

    public void setZeroPower(DcMotorEx.ZeroPowerBehavior behavior) {
        frontLeft.setZeroPowerBehavior(behavior);
        backLeft.setZeroPowerBehavior(behavior);
        frontRight.setZeroPowerBehavior(behavior);
        backRight.setZeroPowerBehavior(behavior);
    }
}
