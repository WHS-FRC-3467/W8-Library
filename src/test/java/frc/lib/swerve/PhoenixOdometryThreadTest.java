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

package frc.lib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Checks how {@link PhoenixOdometryThread} works out when a sample was measured. */
class PhoenixOdometryThreadTest {
    @Test
    void usesNowWithoutAnySignals() {
        assertEquals(12.5, PhoenixOdometryThread.sampleTimestamp(new BaseStatusSignal[0], 12.5), 1e-9);
    }

    @Test
    void signalTimestampsShareOurTimebase() throws InterruptedException {
        assertTrue(HAL.initialize());
        try (TalonFX motor = new TalonFX(29, new CANBus("OdometryTest"))) {
            BaseStatusSignal[] signals = {motor.getPosition(), motor.getVelocity()};
            for (int i = 0; i < 100 && !BaseStatusSignal.refreshAll(signals).isOK(); i++) {
                Thread.sleep(20);
            }
            assertTrue(BaseStatusSignal.isAllGood(signals), "never received the signals");

            // Pass a wrong "now" so that falling back to it would fail the test
            double timestamp = PhoenixOdometryThread.sampleTimestamp(signals, -100.0);
            // WPILib's clock is the system clock, except that other tests may have stepped it forward in
            // simulation. Phoenix doesn't see those steps, so compare against the system clock itself.
            double now = System.nanoTime() / 1e9;
            assertTrue(timestamp <= now, "sample is from the future");
            assertEquals(now, timestamp, 0.25, "sample is not on the robot's clock");
        }
    }
}
