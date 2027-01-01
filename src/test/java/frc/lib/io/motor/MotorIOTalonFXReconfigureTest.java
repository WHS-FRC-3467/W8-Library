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

package frc.lib.io.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.io.motor.MotorIOTalonFX.TalonFXFollower;
import frc.lib.util.Device;
import frc.lib.util.PID;
import java.util.function.Predicate;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;

/**
 * Verifies that {@link MotorIOTalonFX#reconfigure} applies arbitrary configuration changes to the
 * (simulated) devices, without losing earlier changes or desynchronizing cached state.
 */
class MotorIOTalonFXReconfigureTest {
    /** How long to wait for the asynchronous config apply to land on the device. */
    private static final long APPLY_TIMEOUT_MS = 15000; // Long, because Phoenix is slow on a busy computer

    private static final double EPSILON = 1e-6;

    /** CAN IDs are globally unique per bus, so hand out fresh ones from the top of the range. */
    private static int nextId = 50;

    private MotorIOTalonFXSim io;

    @BeforeAll
    static void setUpHal() {
        assertTrue(HAL.initialize());
    }

    @AfterEach
    void tearDown() {
        if (io != null) {
            io.close();
            io = null;
        }
    }

    private static Device.CAN nextCan() {
        return new Device.CAN(nextId++, Device.ONBOARD_CAN_BUS);
    }

    private static TalonFXConfiguration baseConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 40.0;
        config.MotionMagic.MotionMagicCruiseVelocity = 10.0;
        config.MotionMagic.MotionMagicAcceleration = 20.0;
        return config;
    }

    private static MotorIOTalonFXSim create(TalonFXConfiguration config, TalonFXFollower... followers) {
        return new MotorIOTalonFXSim(
                "reconfigure_test_" + nextId,
                MotorType.KrakenX60,
                DCMotor.getKrakenX60Foc(1),
                config,
                nextCan(),
                followers);
    }

    /**
     * Polls the device's live configuration until it satisfies the predicate, failing after
     * {@link #APPLY_TIMEOUT_MS}. Configs are applied on a background thread, so a single read
     * straight after a call would race the apply.
     */
    private static TalonFXConfiguration awaitDeviceConfig(TalonFX device, Predicate<TalonFXConfiguration> condition)
            throws InterruptedException {
        long deadline = System.currentTimeMillis() + APPLY_TIMEOUT_MS;
        TalonFXConfiguration readBack = new TalonFXConfiguration();
        while (System.currentTimeMillis() < deadline) {
            if (device.getConfigurator().refresh(readBack).isOK() && condition.test(readBack)) {
                return readBack;
            }
            Thread.sleep(10);
        }
        fail("Device configuration did not reach the expected state within " + APPLY_TIMEOUT_MS + " ms");
        return readBack;
    }

    @Test
    void reconfigureAppliesArbitraryChangesToDevice() throws InterruptedException {
        io = create(baseConfig());

        io.reconfigure(c -> {
            c.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
            c.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            c.CurrentLimits.StatorCurrentLimit = 25.0;
            c.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
            c.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 3.5;
        });

        TalonFXConfiguration applied =
                awaitDeviceConfig(io.motor, c -> c.MotorOutput.Inverted == InvertedValue.Clockwise_Positive);
        assertEquals(NeutralModeValue.Brake, applied.MotorOutput.NeutralMode);
        assertEquals(25.0, applied.CurrentLimits.StatorCurrentLimit, EPSILON);
        assertTrue(applied.CurrentLimits.StatorCurrentLimitEnable);
        assertTrue(applied.SoftwareLimitSwitch.ForwardSoftLimitEnable);
        assertEquals(3.5, applied.SoftwareLimitSwitch.ForwardSoftLimitThreshold, EPSILON);
    }

    @Test
    void successiveReconfigurationsAccumulate() throws InterruptedException {
        io = create(baseConfig());

        io.reconfigure(c -> c.CurrentLimits.StatorCurrentLimit = 30.0);
        io.reconfigure(c -> c.MotorOutput.NeutralMode = NeutralModeValue.Brake);

        // The second change must not revert the first (each call modifies the cached config).
        TalonFXConfiguration applied =
                awaitDeviceConfig(io.motor, c -> c.MotorOutput.NeutralMode == NeutralModeValue.Brake);
        assertEquals(30.0, applied.CurrentLimits.StatorCurrentLimit, EPSILON);
        // Untouched fields from the constructor config survive too.
        assertEquals(InvertedValue.CounterClockwise_Positive, applied.MotorOutput.Inverted);
    }

    @Test
    void reconfigureDoesNotMutateConstructorConfig() throws InterruptedException {
        TalonFXConfiguration original = baseConfig();
        io = create(original);

        io.reconfigure(c -> c.CurrentLimits.StatorCurrentLimit = 15.0);
        awaitDeviceConfig(io.motor, c -> Math.abs(c.CurrentLimits.StatorCurrentLimit - 15.0) < EPSILON);

        // Constants classes share config objects, so the caller's instance must be left alone.
        assertEquals(40.0, original.CurrentLimits.StatorCurrentLimit, EPSILON);
    }

    @Test
    void reconfigureIsAppliedToFollowers() throws InterruptedException {
        io = create(baseConfig(), new TalonFXFollower(nextCan(), false));

        io.reconfigure(c -> c.CurrentLimits.StatorCurrentLimit = 22.0);

        awaitDeviceConfig(io.motor, c -> Math.abs(c.CurrentLimits.StatorCurrentLimit - 22.0) < EPSILON);
        awaitDeviceConfig(io.followers[0], c -> Math.abs(c.CurrentLimits.StatorCurrentLimit - 22.0) < EPSILON);
    }

    @Test
    void setPIDOnlyChangesRequestedSlot() throws InterruptedException {
        TalonFXConfiguration config = baseConfig();
        config.Slot0.kP = 1.0;
        config.Slot2.kP = 3.0;
        io = create(config);

        // Gains are binary fractions because the device stores them in fixed point.
        io.setPID(PIDSlot.SLOT_1, new PID(7.0, 0.5, 0.25, 0.125, 0.375, 0.75, 0.0625));

        TalonFXConfiguration applied = awaitDeviceConfig(io.motor, c -> Math.abs(c.Slot1.kP - 7.0) < EPSILON);
        assertEquals(0.5, applied.Slot1.kI, EPSILON);
        assertEquals(0.25, applied.Slot1.kD, EPSILON);
        assertEquals(0.125, applied.Slot1.kA, EPSILON);
        assertEquals(0.375, applied.Slot1.kV, EPSILON);
        assertEquals(0.75, applied.Slot1.kG, EPSILON);
        assertEquals(0.0625, applied.Slot1.kS, EPSILON);
        assertEquals(1.0, applied.Slot0.kP, EPSILON);
        assertEquals(3.0, applied.Slot2.kP, EPSILON);
    }

    @Test
    void setPIDPreservesEarlierReconfiguration() throws InterruptedException {
        io = create(baseConfig());

        io.reconfigure(c -> c.CurrentLimits.StatorCurrentLimit = 33.0);
        io.setPID(PIDSlot.SLOT_0, new PID(5.0, 0.0, 0.0));

        TalonFXConfiguration applied = awaitDeviceConfig(io.motor, c -> Math.abs(c.Slot0.kP - 5.0) < EPSILON);
        assertEquals(33.0, applied.CurrentLimits.StatorCurrentLimit, EPSILON);
    }

    @Test
    void reconfiguringMotionMagicResyncsProfileCache() throws InterruptedException {
        io = create(baseConfig());

        // Request a profile that differs from the config, so the cache now holds 15/30.
        io.runPosition(
                Rotations.of(1.0), PIDSlot.SLOT_0, RotationsPerSecond.of(15.0), RotationsPerSecondPerSecond.of(30.0));
        awaitDeviceConfig(io.motor, c -> Math.abs(c.MotionMagic.MotionMagicCruiseVelocity - 15.0) < EPSILON);

        // Reconfigure the profile back to 10/20 directly.
        io.reconfigure(c -> {
            c.MotionMagic.MotionMagicCruiseVelocity = 10.0;
            c.MotionMagic.MotionMagicAcceleration = 20.0;
        });
        awaitDeviceConfig(io.motor, c -> Math.abs(c.MotionMagic.MotionMagicCruiseVelocity - 10.0) < EPSILON);

        // Requesting 15/30 again must be re-applied; a stale cache would skip it as unchanged.
        io.runPosition(
                Rotations.of(1.0), PIDSlot.SLOT_0, RotationsPerSecond.of(15.0), RotationsPerSecondPerSecond.of(30.0));
        TalonFXConfiguration applied =
                awaitDeviceConfig(io.motor, c -> Math.abs(c.MotionMagic.MotionMagicCruiseVelocity - 15.0) < EPSILON);
        assertEquals(30.0, applied.MotionMagic.MotionMagicAcceleration, EPSILON);
    }
}
