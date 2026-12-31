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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;
import static org.wpilib.units.Units.Amps;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.lib.io.motor.MotorIOTalonFX.TalonFXFollower;
import frc.lib.util.Device;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;

/** Checks both ways that {@link MotorIOTalonFX#setSupplyCurrentLimit} can change the limit. */
class DynamicCurrentLimitTest {
    private static final double CONFIGURED_LIMIT = 40.0;

    private static int nextId = 41;

    /** A motor that lets the test choose whether dynamic limits are supported. */
    private static class TestMotor extends MotorIOTalonFXSim {
        private boolean dynamicSupported = true;

        TestMotor(TalonFXConfiguration config) {
            super(
                    "dynamic_limit_test_" + nextId,
                    MotorType.KrakenX60,
                    DCMotor.getKrakenX60Foc(1),
                    config,
                    new Device.CAN(nextId++, Device.ONBOARD_CAN_BUS),
                    new TalonFXFollower(new Device.CAN(nextId++, Device.ONBOARD_CAN_BUS), false));
        }

        @Override
        protected boolean supportsDynamicCurrentLimits() {
            return dynamicSupported;
        }
    }

    private TestMotor io;

    @BeforeAll
    static void setUpHal() {
        assertTrue(HAL.initialize());
    }

    @BeforeEach
    void setUp() throws InterruptedException {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.SupplyCurrentLimit = CONFIGURED_LIMIT;
        io = new TestMotor(config);
        awaitConfiguredLimit(CONFIGURED_LIMIT);
    }

    @AfterEach
    void tearDown() {
        io.close();
    }

    /** Configs are applied in the background and reads can fail, so keep trying until one matches. */
    private void awaitConfiguredLimit(double amps) throws InterruptedException {
        TalonFXConfiguration readBack = new TalonFXConfiguration();
        for (int i = 0; i < 200; i++) {
            if (io.motor.getConfigurator().refresh(readBack).isOK()
                    && Math.abs(readBack.CurrentLimits.SupplyCurrentLimit - amps) < 1e-6) {
                return;
            }
            Thread.sleep(10);
        }
        fail("Configured limit is " + readBack.CurrentLimits.SupplyCurrentLimit + " A, expected " + amps + " A");
    }

    private TorqueCurrentFOC leaderRequest() {
        return assertInstanceOf(TorqueCurrentFOC.class, io.motor.getAppliedControl());
    }

    @Test
    void dynamicLimitIsSentWithTheRunningRequest() {
        // Commands often send one request and then park, so changing the limit has to update it
        io.runCurrent(Amps.of(60.0));
        io.setSupplyCurrentLimit(Amps.of(20.0));

        TorqueCurrentFOC request = leaderRequest();
        assertEquals(60.0, request.Output, 1e-9, "the output must not change");
        assertTrue(request.FDCurrentLimits.EnableDynamicSupplyCurrentLimit);
        assertTrue(request.FDCurrentLimits.SupplyCurrentLimitEnable);
        assertEquals(20.0, request.FDCurrentLimits.SupplyCurrentLimit, 1e-9);
        assertEquals(20.0, request.FDCurrentLimits.SupplyCurrentLowerLimit, 1e-9);

        // Every motor limits its own current
        Follower follower = assertInstanceOf(Follower.class, io.followers[0].getAppliedControl());
        assertTrue(follower.FDCurrentLimits.EnableDynamicSupplyCurrentLimit);
        assertEquals(20.0, follower.FDCurrentLimits.SupplyCurrentLimit, 1e-9);
    }

    @Test
    void dynamicLimitAppliesToLaterRequestsAndLeavesTheConfigAlone() throws InterruptedException {
        io.setSupplyCurrentLimit(Amps.of(20.0));
        io.runCurrent(Amps.of(60.0));

        assertTrue(leaderRequest().FDCurrentLimits.EnableDynamicSupplyCurrentLimit);
        assertEquals(20.0, leaderRequest().FDCurrentLimits.SupplyCurrentLimit, 1e-9);

        Thread.sleep(200);
        awaitConfiguredLimit(CONFIGURED_LIMIT);
    }

    @Test
    void fallsBackToTheConfigWhenUnsupported() throws InterruptedException {
        io.runCurrent(Amps.of(60.0));
        io.setSupplyCurrentLimit(Amps.of(20.0));

        // Must also turn off the earlier override, or it would win over the config
        io.dynamicSupported = false;
        io.setSupplyCurrentLimit(Amps.of(25.0));

        awaitConfiguredLimit(25.0);
        assertFalse(leaderRequest().FDCurrentLimits.EnableDynamicSupplyCurrentLimit);
        assertEquals(60.0, leaderRequest().Output, 1e-9);
    }

    @Test
    void healthyMotorsReportNoFaults() throws InterruptedException {
        MotorIO.MotorIOInputs inputs = new MotorIOInputsAutoLogged();
        io.runCurrent(Amps.of(5.0));
        for (int i = 0; i < 50; i++) {
            io.updateInputs(inputs);
            Thread.sleep(20);
        }
        assertTrue(inputs.canGood);
        assertFalse(inputs.followerMissingLeader);
    }
}
