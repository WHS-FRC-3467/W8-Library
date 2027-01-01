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
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.lib.io.motor.MotorIO.MotorIOInputs;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.util.Device;
import java.util.Arrays;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.AlertSim;

/** Checks that motors which don't accept their config get it later, and that an alert says so until then. */
class ConfigRetryTest {
    private static final double TIMEOUT_SECONDS = 15.0; // Long, because Phoenix is slow on a busy computer

    // IDs can only be used once per bus, and the robot and other tests use most of the first one
    private static final String CAN_BUS = "can_s1";

    private static int nextId = 1;

    // Static because the constructor already sends a config
    private static final Set<Integer> refusing = ConcurrentHashMap.newKeySet();
    private static final Map<Integer, Integer> attempts = new ConcurrentHashMap<>();

    private final MotorIOInputs inputs = new MotorIOInputs() {};
    private final int leader = nextId++;
    private final int follower = nextId++;
    private final String name = "config_retry_test_" + leader;
    private RefusingMotor io;

    /** Motors that don't accept configs while their ID is in {@link #refusing}. */
    private static class RefusingMotor extends MotorIOTalonFXSim {
        RefusingMotor(String name, TalonFXConfiguration config, int leader, int follower) {
            super(
                    name,
                    MotorType.KrakenX60,
                    DCMotor.getKrakenX60Foc(1),
                    config,
                    new Device.CAN(leader, CAN_BUS),
                    new TalonFXFollower(new Device.CAN(follower, CAN_BUS), false));
        }

        @Override
        StatusCode configure(TalonFX device, Function<TalonFXConfigurator, StatusCode> change) {
            attempts.merge(device.getDeviceID(), 1, Integer::sum);
            return refusing.contains(device.getDeviceID()) ? StatusCode.RxTimeout : super.configure(device, change);
        }
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        refusing.clear();
        attempts.clear();
    }

    @AfterEach
    void tearDown() {
        io.close();
    }

    private void create() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimit = 40.0;
        io = new RefusingMotor(name, config, leader, follower);
    }

    private boolean alertIsShown() {
        io.updateInputs(inputs);
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.startsWith(name + " hasn't accepted"));
    }

    private static double statorLimit(TalonFX device) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        return device.getConfigurator().refresh(config).isOK() ? config.CurrentLimits.StatorCurrentLimit : Double.NaN;
    }

    private static void await(String what, BooleanSupplier condition) throws InterruptedException {
        long deadline = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
        while (!condition.getAsBoolean()) {
            assertTrue(System.nanoTime() < deadline, "never happened: " + what);
            Thread.sleep(20);
        }
    }

    private static int attempts(int id) {
        return attempts.getOrDefault(id, 0);
    }

    @Test
    void sendsTheNewestConfigOnceTheMotorAnswers() throws InterruptedException {
        refusing.add(leader);
        create();
        await("alert", this::alertIsShown);

        // Trying again must not bring back the 40 A that failed first
        io.reconfigure(c -> c.CurrentLimits.StatorCurrentLimit = 25.0);
        int before = attempts(leader);
        await("more attempts than one request makes", () -> attempts(leader) >= before + 7);
        assertTrue(alertIsShown(), "alert went away too early");

        refusing.clear();
        await("newest config on the leader", () -> statorLimit(io.motor) == 25.0);
        await("newest config on the follower", () -> statorLimit(io.followers[0]) == 25.0);
        await("alert going away", () -> !alertIsShown());
    }

    @Test
    void leavesMotorsAloneThatHaveTheirConfig() throws InterruptedException {
        refusing.add(follower);
        create();
        await("alert", this::alertIsShown);
        await("config on the leader", () -> statorLimit(io.motor) == 40.0);

        int leaderBefore = attempts(leader);
        int followerBefore = attempts(follower);
        await("attempts for the follower", () -> attempts(follower) >= followerBefore + 2);
        assertEquals(leaderBefore, attempts(leader), "configured the leader again");

        refusing.clear();
        await("config on the follower", () -> statorLimit(io.followers[0]) == 40.0);
        await("alert going away", () -> !alertIsShown());
    }

    @Test
    void sendsMotionMagicLimitsAgain() throws InterruptedException {
        create();
        await("first config", () -> statorLimit(io.motor) == 40.0 && statorLimit(io.followers[0]) == 40.0);
        assertFalse(alertIsShown());

        refusing.add(leader);
        io.runPosition(
                Rotations.of(1.0), PIDSlot.SLOT_0, RotationsPerSecond.of(15.0), RotationsPerSecondPerSecond.of(30.0));
        await("alert", this::alertIsShown);

        refusing.clear();
        TalonFXConfiguration config = new TalonFXConfiguration();
        await(
                "Motion Magic limits on the leader",
                () -> io.motor.getConfigurator().refresh(config).isOK()
                        && config.MotionMagic.MotionMagicCruiseVelocity == 15.0
                        && config.MotionMagic.MotionMagicAcceleration == 30.0);
        await("alert going away", () -> !alertIsShown());
    }

    @Test
    void stopsTryingWhenClosed() throws InterruptedException {
        refusing.add(leader);
        create();
        await("alert", this::alertIsShown);
        io.close();
        Thread.sleep(200); // For an attempt that was already running
        int before = attempts(leader);
        Thread.sleep(1500);
        assertEquals(before, attempts(leader));
    }
}
