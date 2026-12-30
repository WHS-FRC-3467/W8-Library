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

package frc.lib.io.serial;

import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.HexFormat;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.tunable.Tunables;

/**
 * Pretends to be a Pepper C1 RFID reader on a serial port, with an NTAG tag in front of it. It
 * answers the same binary commands the real reader does, so the code talking to it runs exactly as
 * it would on the robot. Like the real one, it starts out polling by itself and refuses tag
 * commands until told to stop.
 *
 * <p>In simulation, type a tag UID in hex (e.g. {@code 04A2B3C4D5E680}) into the dashboard field
 * {@code <name>/SimUID} to "insert" that battery, and its name into {@code <name>/SimName}. Leave
 * the UID blank for no tag.
 */
public class SerialIOPepperC1Sim implements SerialIO {
    /** Tag type the sim reports: MIFARE Ultralight, the family NTAG belongs to (section 10.1.5). */
    private static final int SIM_TAG_TYPE = 0x01;

    /** SAK byte for an NTAG or MIFARE Ultralight tag. */
    private static final int SIM_TAG_SAK = 0x00;

    /** An NTAG213 has 45 pages; the user can write to pages 4 to 39. */
    private static final int TAG_PAGES = 45;

    private static final int FIRST_USER_PAGE = 4;

    private final Supplier<String> uidSupplier;
    private final Supplier<String> nameSupplier;
    private final PepperC1Protocol.FrameReader commandReader = new PepperC1Protocol.FrameReader();
    private final ByteArrayOutputStream pendingReplies = new ByteArrayOutputStream();

    private boolean polling = true;

    /**
     * Constructs a sim reader whose tag is set from the dashboard.
     *
     * @param name A human readable name for this reader, used as the dashboard key prefix
     */
    public SerialIOPepperC1Sim(String name) {
        this(Tunables.addValue(name + "/SimUID", ""), Tunables.addValue(name + "/SimName", ""));
    }

    /**
     * Constructs a sim reader whose tag comes from code. Useful in unit tests.
     *
     * @param uidSupplier Supplies the UID in range as hex, or "" for no tag
     * @param nameSupplier Supplies the text written on the tag, or "" for a blank tag
     */
    public SerialIOPepperC1Sim(Supplier<String> uidSupplier, Supplier<String> nameSupplier) {
        this.uidSupplier = uidSupplier;
        this.nameSupplier = nameSupplier;
    }

    @Override
    public void updateInputs(SerialInputs inputs) {
        inputs.connected = true;
        inputs.received = pendingReplies.toByteArray();
        pendingReplies.reset();
    }

    @Override
    public void write(byte[] data) {
        commandReader.add(data);
        for (Optional<byte[]> command = commandReader.next(); command.isPresent(); command = commandReader.next()) {
            respondTo(command.get());
        }
    }

    private void respondTo(byte[] command) {
        if (command.length == 0) {
            return;
        }
        int id = command[0] & 0xFF;
        if (id == PepperC1Protocol.SET_POLLING) {
            polling = command[1] != 0;
            acknowledge(id);
            return;
        }

        Optional<byte[]> uid = currentUid();
        if (polling) {
            fail(id);
        } else if (id == PepperC1Protocol.GET_TAG_COUNT) {
            acknowledge(id, (byte) (uid.isPresent() ? 1 : 0));
        } else if (id == PepperC1Protocol.HALT) {
            acknowledge(id);
        } else if (uid.isEmpty()) {
            fail(id); // everything below needs a tag
        } else if (id == PepperC1Protocol.GET_TAG_UID) {
            byte[] info = new byte[2 + uid.get().length];
            info[0] = SIM_TAG_TYPE;
            info[1] = SIM_TAG_SAK;
            System.arraycopy(uid.get(), 0, info, 2, uid.get().length);
            acknowledge(id, info);
        } else if (id == PepperC1Protocol.READ_PAGES) {
            int start = (command[1] & 0xFF) * PepperC1Protocol.PAGE_BYTES;
            int length = (command[2] & 0xFF) * PepperC1Protocol.PAGE_BYTES;
            acknowledge(id, Arrays.copyOfRange(tagMemory(), start, start + length));
        } else {
            fail(id);
        }
    }

    private void acknowledge(int command, byte... data) {
        byte[] body = new byte[2 + data.length];
        body[0] = (byte) PepperC1Protocol.ACK;
        body[1] = (byte) command;
        System.arraycopy(data, 0, body, 2, data.length);
        pendingReplies.writeBytes(PepperC1Protocol.encode(body));
    }

    private void fail(int command) {
        // The last two bytes are the error's layer and number (manual section 10.1.2)
        pendingReplies.writeBytes(
                PepperC1Protocol.encode((byte) PepperC1Protocol.ERROR, (byte) command, (byte) 0x02, (byte) 0x01));
    }

    /** The tag's memory, with the name stored the way a phone NFC app writes a text record. */
    private byte[] tagMemory() {
        byte[] memory = new byte[TAG_PAGES * PepperC1Protocol.PAGE_BYTES];
        byte[] text = nameSupplier.get().getBytes(StandardCharsets.UTF_8);
        if (text.length == 0) {
            return memory;
        }
        int payloadLength = 3 + text.length; // status byte + "en" + text
        byte[] header = {
            0x03,
            (byte) (4 + payloadLength), // block: NDEF message and its length
            (byte) 0xD1,
            0x01,
            (byte) payloadLength,
            'T', // record: one short text record
            0x02,
            'e',
            'n' // payload: UTF-8 with a 2-letter language code
        };
        int start = FIRST_USER_PAGE * PepperC1Protocol.PAGE_BYTES;
        System.arraycopy(header, 0, memory, start, header.length);
        System.arraycopy(text, 0, memory, start + header.length, text.length);
        memory[start + header.length + text.length] = (byte) 0xFE; // end of data
        return memory;
    }

    /** The UID from the supplier as bytes, or empty if it is blank or not valid hex. */
    private Optional<byte[]> currentUid() {
        String hex = uidSupplier.get().trim();
        if (hex.isEmpty()) {
            return Optional.empty();
        }
        try {
            return Optional.of(HexFormat.of().parseHex(hex));
        } catch (IllegalArgumentException e) {
            return Optional.empty(); // half-typed or odd-length text on the dashboard
        }
    }
}
