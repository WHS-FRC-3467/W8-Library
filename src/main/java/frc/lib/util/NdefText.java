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

package frc.lib.util;

import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Optional;
import lombok.AccessLevel;
import lombok.NoArgsConstructor;

/**
 * Reads the text that a phone's NFC app wrote on a tag.
 *
 * <p>Phones store data in a standard format called NDEF. The tag's memory is a list of blocks, each
 * with a type, a length and a value ("TLV"). One block holds the NDEF message, which is a list of
 * records. We want the first record of type "T" (text).
 */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public final class NdefText {
    // Block types in tag memory
    private static final int TLV_PADDING = 0x00;
    private static final int TLV_NDEF_MESSAGE = 0x03;
    private static final int TLV_END = 0xFE;

    /** A block length of 0xFF means the real length is in the next two bytes. */
    private static final int LONG_LENGTH = 0xFF;

    // Bits in a record's first byte
    private static final int SHORT_RECORD = 0x10;
    private static final int HAS_ID = 0x08;
    private static final int TYPE_FORMAT_MASK = 0x07;
    private static final int WELL_KNOWN_TYPE = 0x01;

    // Bits in a text record's first payload byte
    private static final int TEXT_IS_UTF16 = 0x80;
    private static final int LANGUAGE_LENGTH_MASK = 0x3F;

    /**
     * Finds the first text record in a tag's user memory.
     *
     * @param memory tag memory, starting at the first user page (page 4 on an NTAG)
     * @return the text, or empty if there is none, it is blank, or it doesn't fit in {@code memory}
     */
    public static Optional<String> parse(byte[] memory) {
        try {
            return findMessage(memory).flatMap(NdefText::findText).filter(text -> !text.isEmpty());
        } catch (IndexOutOfBoundsException e) {
            return Optional.empty(); // a length pointed past the end: cut off or not really NDEF
        }
    }

    /** Walks the blocks in tag memory until it finds the NDEF message. */
    private static Optional<byte[]> findMessage(byte[] memory) {
        int i = 0;
        while (i < memory.length) {
            int type = memory[i++] & 0xFF;
            if (type == TLV_PADDING) {
                continue; // padding has no length or value
            }
            if (type == TLV_END) {
                return Optional.empty();
            }
            int length = memory[i++] & 0xFF;
            if (length == LONG_LENGTH) {
                length = ((memory[i++] & 0xFF) << 8) | (memory[i++] & 0xFF);
            }
            if (type == TLV_NDEF_MESSAGE) {
                return Optional.of(slice(memory, i, length));
            }
            i += length;
        }
        return Optional.empty();
    }

    /** Walks the records in an NDEF message until it finds a text record. */
    private static Optional<String> findText(byte[] message) {
        int i = 0;
        while (i < message.length) {
            int header = message[i++] & 0xFF;
            int typeLength = message[i++] & 0xFF;

            // Payload length is 1 byte in a short record, otherwise 4
            int payloadLength = 0;
            for (int n = (header & SHORT_RECORD) != 0 ? 1 : 4; n > 0; n--) {
                payloadLength = (payloadLength << 8) | (message[i++] & 0xFF);
            }
            int idLength = (header & HAS_ID) != 0 ? message[i++] & 0xFF : 0;

            byte[] type = slice(message, i, typeLength);
            byte[] payload = slice(message, i + typeLength + idLength, payloadLength);
            i += typeLength + idLength + payloadLength;

            boolean isText = (header & TYPE_FORMAT_MASK) == WELL_KNOWN_TYPE && type.length == 1 && type[0] == 'T';
            if (isText) {
                return Optional.of(decodeText(payload));
            }
        }
        return Optional.empty();
    }

    /** A text payload is a status byte, a language code such as "en", then the text. */
    private static String decodeText(byte[] payload) {
        int status = payload[0] & 0xFF;
        int start = 1 + (status & LANGUAGE_LENGTH_MASK);
        var charset = (status & TEXT_IS_UTF16) != 0 ? StandardCharsets.UTF_16 : StandardCharsets.UTF_8;
        return new String(slice(payload, start, payload.length - start), charset).trim();
    }

    /** Copies part of an array, throwing if any of it is out of bounds instead of padding with 0. */
    private static byte[] slice(byte[] data, int start, int length) {
        if (length < 0 || start + length > data.length) {
            throw new IndexOutOfBoundsException();
        }
        return Arrays.copyOfRange(data, start, start + length);
    }
}
