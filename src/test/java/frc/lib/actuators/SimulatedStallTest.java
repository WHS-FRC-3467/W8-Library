package frc.lib.actuators;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import frc.lib.io.motor.MotorIOTalonFXSim;
import frc.lib.util.Device;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;

/**
 * Stall detection against Phoenix 6's simulated TalonFX, with no hand-written sensor readings.
 * Phoenix simulates on the system clock, so these tests run in real time.
 */
class SimulatedStallTest {
    private static final double TORQUE_LIMIT_AMPS = 40.0; // Stall threshold is therefore 36 A

    // CAN IDs and alert names cannot be reused, so every motor gets its own
    private static int nextId = 30;

    private MotorIOTalonFXSim io;
    private Actuator<TalonFXConfiguration> actuator;

    @BeforeEach
    void setUp() {
        HAL.initialize();
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.TorqueCurrent.PeakForwardTorqueCurrent = TORQUE_LIMIT_AMPS;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -TORQUE_LIMIT_AMPS;

        int id = nextId++;
        io = new MotorIOTalonFXSim(
                "SimStall" + id, MotorType.KrakenX60, DCMotor.getKrakenX60Foc(1), config, new Device.CAN(id, "can_s0"));
        actuator = new Actuator<>("SimStall" + id, io) {};
    }

    @AfterEach
    void tearDown() {
        io.close();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** Commands a torque current for one second while the mechanism moves at a fixed speed */
    private void drive(double amps, double mechanismRotationsPerSec) throws InterruptedException {
        for (int i = 0; i < 50; i++) {
            Unmanaged.feedEnable(100);
            actuator.runCurrent(Amps.of(amps));
            io.setMechanismVelocity(RotationsPerSecond.of(mechanismRotationsPerSec));
            actuator.periodic();
            Scheduler.getDefault().run();
            Thread.sleep(20);
        }
    }

    private String readings() {
        return "torqueCurrent=" + actuator.inputs.torqueCurrent + ", velocity=" + actuator.inputs.velocity + ", limit="
                + actuator.inputs.effectiveCurrentLimit;
    }

    @Test
    void jammedMotorAtFullCurrentIsStalled() throws InterruptedException {
        drive(TORQUE_LIMIT_AMPS, 0.0);
        assertTrue(actuator.isStalled.getAsBoolean(), readings());
    }

    @Test
    void jammedMotorAtLowCurrentIsNotStalled() throws InterruptedException {
        drive(20.0, 0.0);
        assertEquals(20.0, actuator.inputs.torqueCurrent.in(Amps), 2.0, readings());
        assertFalse(actuator.isStalled.getAsBoolean(), readings());
    }

    @Test
    void spinningMotorAtFullCurrentIsNotStalled() throws InterruptedException {
        drive(TORQUE_LIMIT_AMPS, 10.0);
        // The current is over the threshold, so only the speed keeps this from being a stall
        assertTrue(actuator.inputs.torqueCurrent.in(Amps) > 36.0, readings());
        assertFalse(actuator.isStalled.getAsBoolean(), readings());
    }
}
