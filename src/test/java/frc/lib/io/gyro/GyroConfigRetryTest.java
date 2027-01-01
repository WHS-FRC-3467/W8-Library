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

package frc.lib.io.gyro;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.lib.io.gyro.GyroIO.GyroIOInputs;
import frc.lib.swerve.PhoenixOdometryThread;
import frc.lib.util.Device;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.AlertSim;

/** Checks that a Pigeon which does not accept its config gets it later, with an alert until then. */
class GyroConfigRetryTest {
    private static final String CAN_BUS = "can_s1"; // The robot doesn't use this one
    private static final int ID = 23;

    // Static because the constructor already sends the config
    private static volatile boolean refusing = true;
    private static final AtomicInteger attempts = new AtomicInteger();

    private static class Refusing extends GyroIOPigeon2 {
        Refusing(Pigeon2Configuration config) {
            super(
                    new Device.CAN(ID, CAN_BUS),
                    config,
                    new PhoenixOdometryThread(false, 100.0, new ReentrantLock()),
                    50.0);
        }

        @Override
        StatusCode sendConfig(Pigeon2Configuration config) {
            attempts.incrementAndGet();
            return refusing ? StatusCode.RxTimeout : super.sendConfig(config);
        }
    }

    private static boolean alertIsShown(Refusing io) {
        io.updateInputs(new GyroIOInputs());
        return Arrays.stream(AlertSim.getActive())
                .anyMatch(alert -> alert.text.contains(ID + " on " + CAN_BUS + " hasn't accepted its settings"));
    }

    private static void await(String what, BooleanSupplier condition) throws InterruptedException {
        long deadline = System.nanoTime() + 15_000_000_000L; // Long, because Phoenix is slow on a busy computer
        while (!condition.getAsBoolean()) {
            assertTrue(System.nanoTime() < deadline, "never happened: " + what);
            Thread.sleep(20);
        }
    }

    @Test
    void keepsSendingItsConfig() throws InterruptedException {
        assertTrue(HAL.initialize());
        Pigeon2Configuration config = new Pigeon2Configuration();
        config.MountPose.MountPoseYaw = 90.0;
        Refusing io = new Refusing(config);
        config.MountPose.MountPoseYaw = 0.0; // Must not change what is sent later

        await("alert", () -> alertIsShown(io));
        await("more attempts than one request makes", () -> attempts.get() >= 7);
        refusing = false;
        await("alert going away", () -> !alertIsShown(io));

        try (Pigeon2 device = new Pigeon2(ID, new CANBus(CAN_BUS))) {
            Pigeon2Configuration applied = new Pigeon2Configuration();
            await(
                    "reading the config",
                    () -> device.getConfigurator().refresh(applied).isOK());
            assertEquals(90.0, applied.MountPose.MountPoseYaw, 0.01);
        }
    }
}
