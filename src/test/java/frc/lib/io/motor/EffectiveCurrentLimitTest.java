package frc.lib.io.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import frc.lib.util.Device;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class EffectiveCurrentLimitTest {
    // CAN IDs and alert names cannot be reused, so every motor gets its own
    private static int nextId = 1;

    @BeforeAll
    static void initializeHal() {
        HAL.initialize();
    }

    private static double limitFor(TalonFXConfiguration config) {
        int id = nextId++;
        try (MotorIOTalonFX io = new MotorIOTalonFX("LimitTest" + id, config, new Device.CAN(id, "can_s0"))) {
            return io.getEffectiveCurrentLimit();
        }
    }

    private static TalonFXConfiguration config(double stator, double forward, double reverse) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimit = stator;
        config.TorqueCurrent.PeakForwardTorqueCurrent = forward;
        config.TorqueCurrent.PeakReverseTorqueCurrent = reverse;
        return config;
    }

    @Test
    void usesTorqueLimitWhenLowerThanStator() {
        assertEquals(40.0, limitFor(config(120.0, 40.0, -40.0)), 1e-9);
    }

    @Test
    void usesStatorLimitWhenLowerThanTorque() {
        assertEquals(30.0, limitFor(config(30.0, 80.0, -80.0)), 1e-9);
    }

    @Test
    void usesSmallerMagnitudeOfTorqueLimits() {
        assertEquals(50.0, limitFor(config(120.0, 80.0, -50.0)), 1e-9);
    }

    @Test
    void ignoresDisabledStatorLimit() {
        TalonFXConfiguration config = config(30.0, 80.0, -80.0);
        config.CurrentLimits.StatorCurrentLimitEnable = false;
        assertEquals(80.0, limitFor(config), 1e-9);
    }
}
