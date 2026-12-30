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

import frc.lib.io.serial.SerialIOPepperC1Sim;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.AlertSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

class BatteryTest {
    static final String UID = "04A2B3C4D5E680";

    /** A history kept in memory. */
    static class FakeHistory implements BatteryHistoryIO {
        final List<Entry> entries = new ArrayList<>();
        String lastUid = "";
        double lastEnabledSeconds = 0.0;

        @Override
        public void updateInputs(BatteryHistoryInputs inputs) {
            inputs.lastUid = lastUid;
            inputs.lastEnabledSeconds = lastEnabledSeconds;
        }

        @Override
        public void append(Entry entry) {
            entries.add(entry);
        }
    }

    final FakeHistory history = new FakeHistory();
    Battery battery;

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        setEnabled(false);
        battery = new Battery(new SerialIOPepperC1Sim(() -> UID, () -> "Battery 7"), history, () -> 2.5);
    }

    @AfterEach
    void cleanup() {
        setEnabled(false);
        battery.close();
        SimHooks.resumeTiming();
    }

    static void setEnabled(boolean enabled) {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    void run(double seconds) {
        for (int i = 0; i < seconds / 0.02; i++) {
            battery.periodic();
            SimHooks.stepTiming(0.02);
        }
    }

    static boolean reusedAlertActive() {
        return Arrays.stream(AlertSim.getAll())
                .anyMatch(alert -> alert.isActive() && alert.text.contains("not swapped"));
    }

    @Test
    void testRecordsBootAndDisable() {
        run(1.0);
        setEnabled(true);
        run(2.0);
        setEnabled(false);
        run(1.0);

        assertEquals(
                List.of(BatteryHistoryIO.Event.BOOT, BatteryHistoryIO.Event.DISABLED),
                history.entries.stream().map(BatteryHistoryIO.Entry::event).toList());
        BatteryHistoryIO.Entry last = history.entries.get(1);
        assertEquals("Battery 7", last.name());
        assertEquals(UID, last.uid());
        assertEquals(2.5, last.energyWattHours());
        assertEquals(2.0, last.enabledSeconds(), 0.05);
    }

    @Test
    void testWarnsAboutReusedBatteryUntilEnabled() {
        history.lastUid = UID;
        history.lastEnabledSeconds = 150.0;
        run(1.0);
        assertTrue(reusedAlertActive(), "The same battery after a match should warn");

        setEnabled(true);
        run(0.1);
        assertFalse(reusedAlertActive(), "The warning should clear once it is too late to swap");
    }

    @Test
    void testNoWarningForFreshOrBarelyUsedBattery() {
        history.lastUid = "0102030405060708";
        history.lastEnabledSeconds = 150.0;
        run(1.0);
        assertFalse(reusedAlertActive(), "A different battery should not warn");

        history.lastUid = UID;
        history.lastEnabledSeconds = 10.0;
        run(0.1);
        assertFalse(reusedAlertActive(), "A battery that was only tested briefly should not warn");
    }
}
