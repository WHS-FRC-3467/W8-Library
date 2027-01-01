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

package frc.lib.physics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/** Doesn't need MuJoCo, so it always runs. */
class BatteryTest {
    private static final double STEP = 0.001;

    private final Battery battery = new Battery(12.0, 0.01, 0.2, 5.0);

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize());
    }

    private void run(double amps, double seconds) {
        for (int i = 0; i < Math.round(seconds / STEP); i++) {
            battery.update(amps, STEP);
        }
    }

    @Test
    void voltageDropsUnderLoadAndRecovers() {
        run(200.0, 0.2);
        assertEquals(10.0, battery.getVoltage(), 0.02);
        run(0.0, 0.2);
        assertEquals(12.0, battery.getVoltage(), 0.02);
    }

    @Test
    void otherLoadsCount() {
        battery.setOtherLoad(100.0);
        run(100.0, 0.2);
        assertEquals(10.0, battery.getVoltage(), 0.02);
    }

    @Test
    void emptiesOnlySoFar() {
        run(100.0, 72.0); // 2 Ah
        assertEquals(2.0, battery.getUsedAmpHours(), 0.01);
        run(0.0, 0.2);
        assertEquals(11.6, battery.getVoltage(), 0.02);
        run(100.0, 360.0);
        assertEquals(5.0, battery.getUsedAmpHours(), 0.01);
    }

    @Test
    void replaysVoltage() {
        battery.replayVoltage(9.0);
        run(200.0, 0.2);
        assertEquals(9.0, battery.getVoltage());
        battery.replayVoltage(Double.NaN);
        run(200.0, 0.2);
        assertEquals(10.0, battery.getVoltage(), 0.02);
    }

    @Test
    void brownoutTurnsMotorsOffForAMoment() {
        run(600.0, 0.05);
        assertTrue(battery.isBrownedOut());
        assertTrue(battery.areMotorsEnabled(), "it takes longer than this for motors to notice");
        run(600.0, 0.1);
        assertFalse(battery.areMotorsEnabled());

        run(0.0, 0.03);
        assertFalse(battery.isBrownedOut());
        assertFalse(battery.areMotorsEnabled(), "it takes longer than this for motors to notice");
        run(0.0, 0.1);
        assertTrue(battery.areMotorsEnabled());
    }
}
