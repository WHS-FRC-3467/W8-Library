/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.lib.actuators;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.lib.actuators.flywheel.FlywheelActuatorSim;
import frc.lib.actuators.linear.LinearActuator.LinearMechCharacteristics;
import frc.lib.actuators.linear.LinearActuatorSim;
import frc.lib.actuators.rotary.RotaryActuator.RotaryAxis;
import frc.lib.actuators.rotary.RotaryActuator.RotaryMechCharacteristics;
import frc.lib.actuators.rotary.RotaryActuatorSim;
import frc.lib.io.motor.MotorIOTalonFXSim;
import frc.lib.util.Device;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;

/** Verifies that simulated actuators accept a gear ratio change made through reconfigure. */
class ActuatorSimReconfigureTest {
    private static final double INITIAL_RATIO = 10.0;
    private static final double NEW_RATIO = 25.0;

    /** CAN IDs are globally unique per bus, so use a range no other test uses. */
    // Kept clear of the IDs in Ports, since the same ID can only be used once per run
    private static int nextId = 5;

    private Actuator<TalonFXConfiguration> actuator;

    @BeforeAll
    static void setUpHal() {
        assertTrue(HAL.initialize());
    }

    @AfterEach
    void tearDown() {
        if (actuator != null) {
            actuator.close();
            actuator = null;
        }
    }

    private static MotorIOTalonFXSim createIO() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.Feedback.SensorToMechanismRatio = INITIAL_RATIO;
        int id = nextId++;
        return new MotorIOTalonFXSim(
                "sim_reconfigure_test_" + id,
                MotorType.KrakenX60,
                DCMotor.getKrakenX60Foc(1),
                config,
                new Device.CAN(id, Device.ONBOARD_CAN_BUS));
    }

    private static FlywheelActuatorSim<TalonFXConfiguration> createFlywheel(double simRatio) {
        return new FlywheelActuatorSim<>(
                "flywheel",
                createIO(),
                DCMotor.getKrakenX60Foc(1),
                simRatio,
                1,
                KilogramSquareMeters.of(0.01),
                RadiansPerSecond.of(1.0));
    }

    private static LinearActuatorSim<TalonFXConfiguration> createLinear() {
        return new LinearActuatorSim<>(
                "linear",
                createIO(),
                DCMotor.getKrakenX60Foc(1),
                INITIAL_RATIO,
                1,
                Kilograms.of(2.0),
                false,
                new LinearMechCharacteristics(
                        Meters.zero(), Meters.of(1.0), Meters.of(0.5), Meters.of(0.02), new Rotation3d()));
    }

    private static RotaryActuatorSim<TalonFXConfiguration> createRotary() {
        return new RotaryActuatorSim<>(
                "rotary",
                createIO(),
                DCMotor.getKrakenX60Foc(1),
                INITIAL_RATIO,
                1,
                KilogramSquareMeters.of(0.1),
                false,
                Optional.of(new RotaryMechCharacteristics(
                        Meters.of(0.5), Radians.of(-1.0), Radians.of(1.0), Radians.zero(), RotaryAxis.PITCH)),
                Optional.empty(),
                "encoder");
    }

    private void changeRatio() {
        actuator.reconfigure(c -> c.Feedback.SensorToMechanismRatio = NEW_RATIO);
    }

    /** Reads a private field, since the sim actuators don't expose their physics models. */
    @SuppressWarnings("unchecked")
    private static <T> T readField(Object target, String name) throws ReflectiveOperationException {
        var field = target.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return (T) field.get(target);
    }

    private void assertAcceptsNewRatio() {
        actuator.periodic();
        changeRatio();

        assertDoesNotThrow(actuator::periodic);
        assertDoesNotThrow(actuator::periodic);
        assertEquals(NEW_RATIO, actuator.getRotorToMechanismRatio(), 1e-6);
    }

    @Test
    void flywheelAcceptsNewRatio() {
        actuator = createFlywheel(INITIAL_RATIO);
        assertAcceptsNewRatio();
    }

    @Test
    void linearAcceptsNewRatio() {
        actuator = createLinear();
        assertAcceptsNewRatio();
    }

    @Test
    void rotaryAcceptsNewRatio() {
        actuator = createRotary();
        assertAcceptsNewRatio();
    }

    @Test
    void flywheelRebuildKeepsPositionAndVelocity() throws ReflectiveOperationException {
        actuator = createFlywheel(INITIAL_RATIO);
        FlywheelSim before = readField(actuator, "sim");
        before.setAngularVelocity(50.0);
        actuator.setEncoderPosition(Radians.of(3.0));

        changeRatio();

        FlywheelSim after = readField(actuator, "sim");
        assertNotSame(before, after);
        assertEquals(50.0, after.getAngularVelocity(), 1e-6);
        // Flywheel position is tracked by the actuator, outside the rebuilt model.
        Angle position = readField(actuator, "simPosition");
        assertEquals(3.0, position.in(Radians), 1e-6);
    }

    @Test
    void linearRebuildKeepsPositionAndVelocity() throws ReflectiveOperationException {
        actuator = createLinear();
        ElevatorSim before = readField(actuator, "sim");
        before.setState(0.7, 0.3);

        changeRatio();

        ElevatorSim after = readField(actuator, "sim");
        assertNotSame(before, after);
        assertEquals(0.7, after.getPosition(), 1e-6);
        assertEquals(0.3, after.getVelocity(), 1e-6);
    }

    @Test
    void rotaryRebuildKeepsAngleAndVelocity() throws ReflectiveOperationException {
        actuator = createRotary();
        SingleJointedArmSim before = readField(actuator, "sim");
        before.setState(0.4, 1.5);

        changeRatio();

        SingleJointedArmSim after = readField(actuator, "sim");
        assertNotSame(before, after);
        assertEquals(0.4, after.getAngle(), 1e-6);
        assertEquals(1.5, after.getVelocity(), 1e-6);
    }

    @Test
    void mismatchedConstructorRatioStillThrows() {
        actuator = createFlywheel(NEW_RATIO);
        assertThrows(IllegalStateException.class, actuator::periodic);
    }
}
