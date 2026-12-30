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

package frc.lib.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import frc.lib.io.serial.PepperC1Protocol;
import frc.lib.io.serial.SerialIO;
import frc.lib.io.serial.SerialIOPepperC1Sim;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;

class BatteryReaderTest {
    static final String UID = "04A2B3C4D5E680";

    /** What the simulated reader has in range; tests change these. */
    String tagInRange = "";

    String nameOnTag = "Battery 7";

    /** The reader made by the current test, closed afterwards so its alert IDs can be reused. */
    BatteryReader reader;

    @BeforeEach
    void setup() {
        assertTrue(HAL.initialize()); // initialize the HAL, crash if failed
        SimHooks.pauseTiming(); // tests step time themselves, so they run fast and never flake
    }

    @AfterEach
    void cleanup() {
        reader.close();
        SimHooks.resumeTiming();
    }

    SerialIOPepperC1Sim newSim() {
        return new SerialIOPepperC1Sim(() -> tagInRange, () -> nameOnTag);
    }

    void start(SerialIO io) {
        reader = new BatteryReader("TestBattery", io, Seconds.of(10.0));
    }

    /** Runs the reader's periodic on a 20 ms loop for the given time. */
    void run(double seconds) {
        for (int i = 0; i < seconds / 0.02; i++) {
            reader.periodic();
            SimHooks.stepTiming(0.02);
        }
    }

    @Test
    void testReadsUidAndName() {
        tagInRange = UID.toLowerCase(Locale.ROOT); // the reader reports uppercase
        start(newSim());

        run(0.6);

        assertEquals(Optional.of(UID), reader.getUid(), "The tag's UID should be read");
        assertEquals(Optional.of("Battery 7"), reader.getBatteryName(), "The name on the tag should be read");
        assertTrue(reader.isFinished());
    }

    @Test
    void testBlankTagHasUidButNoName() {
        tagInRange = UID;
        nameOnTag = "";
        start(newSim());

        run(0.6);

        assertEquals(Optional.of(UID), reader.getUid(), "The tag's UID should be read");
        assertTrue(reader.getBatteryName().isEmpty(), "A blank tag should have no name");
        assertTrue(reader.isFinished());
    }

    @Test
    void testTagArrivesLate() {
        start(newSim());
        run(1.0);
        assertTrue(reader.getUid().isEmpty(), "No UID should be read when no tag is in range");
        assertFalse(reader.isFinished());

        tagInRange = UID;
        run(1.0);
        assertEquals(Optional.of("Battery 7"), reader.getBatteryName(), "It should keep looking until a tag appears");
    }

    @Test
    void testFirstReadIsLockedIn() {
        tagInRange = UID;
        start(newSim());
        run(0.6);

        tagInRange = "01020304"; // tag "changes" without a reboot
        run(0.6);

        assertEquals(Optional.of(UID), reader.getUid(), "The first tag read after boot should stay locked in");
    }

    @Test
    void testCommandOrder() {
        tagInRange = UID;
        List<Integer> commands = new ArrayList<>();
        start(new FilteredIO(newSim()) {
            @Override
            boolean allow(int command) {
                commands.add(command);
                return true;
            }
        });

        run(1.0);

        assertEquals(
                List.of(
                        PepperC1Protocol.SET_POLLING,
                        PepperC1Protocol.GET_TAG_COUNT,
                        PepperC1Protocol.GET_TAG_UID,
                        PepperC1Protocol.READ_PAGES,
                        PepperC1Protocol.HALT),
                commands,
                "Each command should be sent once, in order, ending with the radio field off");
    }

    @Test
    void testSelectsFirstOfSeveralTags() {
        List<Integer> commands = new ArrayList<>();
        start(new SerialIO() {
            byte[] reply = new byte[0];

            @Override
            public void updateInputs(SerialInputs inputs) {
                inputs.connected = true;
                inputs.received = reply;
                reply = new byte[0];
            }

            @Override
            public void write(byte[] data) {
                byte command = data[1 + PepperC1Protocol.LENGTH_BYTES];
                commands.add((int) command);
                // Say "OK" to everything, and report 2 tags when asked for the count
                reply = command == PepperC1Protocol.GET_TAG_COUNT
                        ? PepperC1Protocol.encode((byte) 0, command, (byte) 2)
                        : PepperC1Protocol.encode((byte) 0, command);
            }
        });

        run(0.3);

        assertEquals(
                List.of(
                        PepperC1Protocol.SET_POLLING,
                        PepperC1Protocol.GET_TAG_COUNT,
                        PepperC1Protocol.ACTIVATE_TAG,
                        PepperC1Protocol.GET_TAG_UID),
                commands.subList(0, 4),
                "With several tags in range, one has to be selected before reading it");
    }

    @Test
    void testRecoversFromLostReplies() {
        tagInRange = UID;
        // The reader misses the first 3 commands, as if it boots slower than the robot
        start(new FilteredIO(newSim()) {
            int seen = 0;

            @Override
            boolean allow(int command) {
                return ++seen > 3;
            }
        });

        run(5.0);

        assertEquals(Optional.of("Battery 7"), reader.getBatteryName(), "It should start over until it gets answers");
    }

    @Test
    void testKeepsUidWhenMemoryCannotBeRead() {
        tagInRange = UID;
        start(new FilteredIO(newSim()) {
            @Override
            boolean allow(int command) {
                return command != PepperC1Protocol.READ_PAGES;
            }
        });

        run(10.0);

        assertEquals(Optional.of(UID), reader.getUid(), "The UID should still identify the battery");
        assertTrue(reader.isFinished(), "It should give up on the name eventually");
    }

    @Test
    void testIgnoresReportsFromReadersOwnPolling() {
        // The manual's example of a report nobody asked for (section 9.1.5)
        byte[] report = HexFormat.of().parseHex("F50A00F5FFFE03010854D4F82A7364");
        start(new SerialIO() {
            @Override
            public void updateInputs(SerialInputs inputs) {
                inputs.connected = true;
                inputs.received = report;
            }
        });

        run(1.0);

        assertTrue(reader.getUid().isEmpty(), "Unrequested frames should not be mistaken for answers");
    }

    @Test
    void testReplayNoOpIoDoesNotCrash() {
        start(new SerialIO() {});

        run(1.0);

        assertTrue(reader.getUid().isEmpty(), "A no-op IO should never produce a UID");
    }

    /** Passes commands on to another IO, except the ones a test wants to lose. */
    abstract static class FilteredIO implements SerialIO {
        private final SerialIO io;

        FilteredIO(SerialIO io) {
            this.io = io;
        }

        abstract boolean allow(int command);

        @Override
        public void updateInputs(SerialInputs inputs) {
            io.updateInputs(inputs);
        }

        @Override
        public void write(byte[] data) {
            if (allow(data[1 + PepperC1Protocol.LENGTH_BYTES] & 0xFF)) {
                io.write(data);
            }
        }
    }
}
