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

package frc.robot.subsystems.battery;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class BatteryUsageTest {
    @Test
    void testTracksOneMatch() {
        BatteryUsage usage = new BatteryUsage();

        usage.update(false, 12.9, 0.0);
        usage.update(false, 12.8, 1.0);
        assertFalse(usage.hasBeenEnabled());

        assertFalse(usage.update(true, 11.0, 2.0));
        usage.update(true, 8.5, 3.0);
        usage.update(true, 10.0, 4.0);
        assertTrue(usage.update(false, 12.3, 5.0), "Being disabled should be reported");
        assertFalse(usage.update(false, 6.0, 9.0), "Being disabled should be reported only once");

        assertEquals(12.8, usage.getRestingVolts(), "Resting voltage should be the last one before enabling");
        assertEquals(8.5, usage.getMinVolts(), "Minimum voltage should only count while enabled");
        assertEquals(3.0, usage.getEnabledSeconds(), 1e-9, "Only enabled time should count");
    }
}
