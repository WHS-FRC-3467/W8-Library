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
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.battery.BatteryHistoryIO.BatteryHistoryInputs;
import frc.robot.subsystems.battery.BatteryHistoryIO.Entry;
import frc.robot.subsystems.battery.BatteryHistoryIO.Event;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.hardware.hal.HAL;

class BatteryHistoryIOFileTest {
    @TempDir
    Path directory;

    Path file;

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize());
        file = directory.resolve("logs").resolve("history.csv"); // the folder doesn't exist yet
    }

    static Entry entry(Event event, String uid, double enabledSeconds) {
        return new Entry(event, uid, "Bat, \"7\"", "", 12.7, Double.NaN, 1.5, enabledSeconds);
    }

    /** Writes entries as one boot of the robot would. */
    void boot(Entry... entries) {
        BatteryHistoryIOFile history = new BatteryHistoryIOFile(file);
        for (Entry entry : entries) {
            history.append(entry);
        }
        history.close();
    }

    BatteryHistoryInputs read() {
        BatteryHistoryInputs inputs = new BatteryHistoryInputsAutoLogged();
        BatteryHistoryIOFile history = new BatteryHistoryIOFile(file);
        history.updateInputs(inputs);
        history.close();
        return inputs;
    }

    @Test
    void testNoHistory() {
        assertEquals("", read().lastUid);
    }

    @Test
    void testWritesCsv() throws IOException {
        boot(entry(Event.BOOT, "AA", 0.0));

        List<String> lines = Files.readAllLines(file);
        assertEquals(2, lines.size());
        assertEquals("Time,Event,UID,Name,Match,RestingVolts,MinVolts,EnergyWattHours,EnabledSeconds", lines.get(0));
        assertTrue(lines.get(1).endsWith(",BOOT,AA,Bat   7 ,,12.70,,1.50,0.00"), lines.get(1));
    }

    @Test
    void testAddsUpBootsOnTheSameBattery() {
        boot(entry(Event.BOOT, "BB", 0.0), entry(Event.DISABLED, "BB", 500.0));
        boot(entry(Event.BOOT, "AA", 0.0), entry(Event.DISABLED, "AA", 15.0), entry(Event.DISABLED, "AA", 150.0));
        boot(entry(Event.BOOT, "AA", 0.0)); // rebooted without driving
        boot(entry(Event.BOOT, "AA", 0.0), entry(Event.DISABLED, "AA", 10.0));

        assertEquals("AA", read().lastUid);
        assertEquals(160.0, read().lastEnabledSeconds, "Usage should add up across boots but not across batteries");
    }

    @Test
    void testSurvivesLineCutOffByPowerLoss() throws IOException {
        boot(entry(Event.BOOT, "AA", 0.0), entry(Event.DISABLED, "AA", 150.0));
        Files.writeString(file, "\n2027-03-01T12:00:00Z,BOOT,BB,Ba", StandardOpenOption.APPEND);
        assertEquals("AA", read().lastUid, "The damaged line should be skipped");

        boot(entry(Event.BOOT, "CC", 0.0));
        assertEquals("CC", read().lastUid, "The next line should not be joined to the damaged one");
    }
}
