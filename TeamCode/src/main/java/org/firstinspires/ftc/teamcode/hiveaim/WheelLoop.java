package org.firstinspires.ftc.teamcode.hiveaim;

/**
 * OUR OWN SHOOTER WHEEL SPEED CONTROL (12-12).
 *
 * The competition logs (12-06) showed balls leaving with the wheels at 70-85% of the wanted
 * speed, worst when the robot was being pushed. The hub's built-in speed control does not know
 * the battery voltage and recovers slowly after a ball. This replaces it, the way most strong
 * DECODE teams did:
 *
 *   power = (KS + KV * wanted speed) * (12 V / battery now)      enough power to hold the speed
 *         + KP * (how far below the wanted speed it is)          push harder when it is slow
 *   and FULL POWER while it is more than BOOST_TPS too slow        get back fast after a ball
 *
 * Pure arithmetic: the OpMode reads the speeds and the battery and sends the answer to the motor
 * (motor mode RUN_WITHOUT_ENCODER - the encoder still reports the speed).
 * Numbers in {@link HiveShotTuning} (WHEEL_...).
 */
public final class WheelLoop {
    private WheelLoop() { }

    /**
     * @param wanted   wanted wheel speed, ticks per second (0 = off)
     * @param measured wheel speed now, ticks per second (sign does not matter)
     * @param volts    battery voltage now (0 or nonsense = assume 12 V)
     * @return motor power 0..1
     */
    public static double power(double wanted, double measured, double volts) {
        if (wanted <= 0) return 0;
        double error = wanted - Math.abs(measured);
        if (error > HiveShotTuning.WHEEL_BOOST_TPS) return 1.0;
        double scale = (volts > 6 && volts < 16) ? HiveShotTuning.WHEEL_NOMINAL_V / volts : 1.0;
        double p = (HiveShotTuning.WHEEL_KS + HiveShotTuning.WHEEL_KV * wanted) * scale
                + HiveShotTuning.WHEEL_KP * error;
        return Math.max(0.0, Math.min(1.0, p));
    }
}
