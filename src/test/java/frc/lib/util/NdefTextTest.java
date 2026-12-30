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

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import java.util.HexFormat;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class NdefTextTest {
    /** Text record "Bat 7" in English: status 02, "en", then the text. */
    static final String TEXT_RECORD = "D1010854" + "02656E" + "4261742037";

    static Optional<String> parse(String hex) {
        return NdefText.parse(HexFormat.of().parseHex(hex));
    }

    @Test
    void testTextRecord() {
        assertEquals(Optional.of("Bat 7"), parse("030C" + TEXT_RECORD + "FE0000"));
    }

    @Test
    void testSkipsBlocksBeforeTheMessage() {
        // New NTAG213 tags start with a "lock control" block, and there can be padding
        assertEquals(Optional.of("Bat 7"), parse("0103A00C34" + "00" + "030C" + TEXT_RECORD + "FE"));
    }

    @Test
    void testSkipsOtherRecords() {
        // A web link record (type "U") comes first
        assertEquals(Optional.of("Bat 7"), parse("0312" + "910102550061" + "51" + TEXT_RECORD.substring(2) + "FE"));
    }

    @Test
    void testLongLengths() {
        // 3-byte block length, and a record with a 4-byte payload length
        assertEquals(Optional.of("Bat 7"), parse("03FF000F" + "C1010000000854" + "02656E" + "4261742037" + "FE"));
    }

    @Test
    void testUtf16() {
        assertEquals(Optional.of("B7"), parse("030B" + "D1010754" + "82656E" + "00420037" + "FE"));
    }

    @Test
    void testTagWithoutText() {
        assertEquals(Optional.empty(), parse(""), "no memory");
        assertEquals(Optional.empty(), parse("00000000"), "blank tag");
        assertEquals(Optional.empty(), parse("0300FE00"), "formatted but empty tag");
        assertEquals(Optional.empty(), parse("0307" + "D1010354" + "02656E" + "FE"), "text record with no text");
        assertEquals(Optional.empty(), parse("FFFFFFFF"), "not NDEF");
    }

    @Test
    void testCutOffAnywhereIsEmptyAndDoesNotCrash() {
        byte[] whole = HexFormat.of().parseHex("030C" + TEXT_RECORD);
        for (int length = 0; length < whole.length; length++) {
            assertEquals(Optional.empty(), NdefText.parse(Arrays.copyOf(whole, length)), "first " + length + " bytes");
        }
    }
}
