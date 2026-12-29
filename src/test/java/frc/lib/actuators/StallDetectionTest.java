package frc.lib.actuators;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.ControlType;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;

class StallDetectionTest {
    /** Reports whatever the test sets, in place of a real motor */
    private static final class FakeMotorIO implements MotorIO {
        double amps = 0.0;
        double radsPerSec = 0.0;
        double currentLimit = 40.0; // Default stall threshold is therefore 36 A
        ControlType controlType = ControlType.CURRENT;

        @Override
        public void updateInputs(MotorIOInputs inputs) {
            inputs.torqueCurrent = Amps.of(amps);
            inputs.velocity = RadiansPerSecond.of(radsPerSec);
            inputs.effectiveCurrentLimit = currentLimit;
            inputs.controlType = controlType;
        }
    }

    private FakeMotorIO io;
    private Actuator<FakeMotorIO> actuator;

    @BeforeEach
    void setUp() {
        HAL.initialize();
        SimHooks.pauseTiming();
        io = new FakeMotorIO();
        actuator = new Actuator<>("StallTest", io) {};
    }

    @AfterEach
    void tearDown() {
        SimHooks.resumeTiming();
    }

    /** Runs 20 ms robot loops for the given number of loops */
    private void runLoops(int loops) {
        for (int i = 0; i < loops; i++) {
            actuator.periodic();
            Scheduler.getDefault().run();
            SimHooks.stepTiming(0.02);
        }
    }

    /** 0.5 s, comfortably longer than the 0.25 s debounce */
    private boolean stalledAfterSettling() {
        runLoops(25);
        return actuator.isStalled.getAsBoolean();
    }

    @Test
    void stalledWhenHighCurrentAndSlow() {
        io.amps = 38.0;
        assertTrue(stalledAfterSettling());
    }

    @Test
    void usesMagnitudeOfCurrentAndVelocity() {
        io.amps = -38.0;
        io.radsPerSec = -1.0;
        assertTrue(stalledAfterSettling());
    }

    @Test
    void notStalledBelowDefaultCurrentThreshold() {
        io.amps = 35.0;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void notStalledWhenMovingFast() {
        io.amps = 38.0;
        io.radsPerSec = 7.0; // Above the default of 1 RPS (about 6.28 rad/s)
        assertFalse(stalledAfterSettling());
    }

    @Test
    void notStalledInCoast() {
        io.amps = 38.0;
        io.controlType = ControlType.COAST;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void notStalledInBrake() {
        io.amps = 38.0;
        io.controlType = ControlType.BRAKE;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void notStalledWithoutACurrentLimit() {
        io.currentLimit = -1.0;
        io.amps = 1000.0;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void explicitThresholdOverridesDefault() {
        actuator.withStallThreshold(Amps.of(10.0), RadiansPerSecond.of(2.0));
        io.amps = 12.0;
        io.radsPerSec = 1.5;
        assertTrue(stalledAfterSettling());
    }

    @Test
    void explicitVelocityThresholdIsUsed() {
        actuator.withStallThreshold(Amps.of(10.0), RadiansPerSecond.of(2.0));
        io.amps = 12.0;
        io.radsPerSec = 3.0;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void ignoresSpikesShorterThanDebounce() {
        runLoops(5);
        io.amps = 38.0;
        runLoops(5); // 0.1 s
        assertFalse(actuator.isStalled.getAsBoolean());
        io.amps = 0.0;
        assertFalse(stalledAfterSettling());
    }

    @Test
    void clearsAsSoonAsStallEnds() {
        io.amps = 38.0;
        assertTrue(stalledAfterSettling());
        io.amps = 0.0;
        runLoops(1);
        assertFalse(actuator.isStalled.getAsBoolean());
    }
}
