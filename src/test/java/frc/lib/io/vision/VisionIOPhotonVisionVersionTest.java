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
package frc.lib.io.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.io.vision.VisionIO.VisionIOInputs;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;
import org.wpilib.simulation.AlertSim;

/** Checks that a coprocessor running the wrong PhotonVision version cannot crash the robot. */
class VisionIOPhotonVisionVersionTest {
    private static final String MATCHING_UUID = PhotonPipelineResult.photonStruct.getInterfaceUUID();
    private static final String OLD_UUID = "4b2ff16a964b5e2bf04be0c1454d91c4"; // PhotonVision v2026.3.4

    private final VisionIOInputs inputs = new VisionIOInputs();
    private RawPublisher resultPublisher;
    private IntegerPublisher heartbeatPublisher;
    private VisionIOPhotonVision io;
    private long heartbeat = 0;

    @BeforeAll
    static void setUpHal() {
        assertTrue(HAL.initialize());
    }

    @BeforeEach
    void setUp() {
        NetworkTable table = NetworkTableInstance.getDefault()
                .getTable("photonvision")
                .getSubTable(VisionConstants.FRONT_LEFT.name());
        resultPublisher = table.getRawTopic("rawBytes")
                .publish(
                        PhotonPipelineResult.photonStruct.getTypeString(),
                        PubSubOption.SEND_ALL,
                        PubSubOption.KEEP_DUPLICATES);
        heartbeatPublisher = table.getIntegerTopic("heartbeat").publish();
        io = new VisionIOPhotonVision(VisionConstants.FRONT_LEFT);
    }

    @AfterEach
    void tearDown() {
        io.photonCamera.close();
        resultPublisher.close();
        heartbeatPublisher.close();
    }

    /** Sends one frame using the given message format, then reads the camera. */
    private void sendFrameAndRead(String uuid) {
        resultPublisher.getTopic().setProperty("message_uuid", "\"" + uuid + "\"");
        Packet packet = new Packet(512);
        // A new sequence number each time, because NetworkTables can drop repeated values
        PhotonPipelineResult.photonStruct.pack(packet, new PhotonPipelineResult(heartbeat, 0, 0, 0, List.of()));
        resultPublisher.set(packet.getWrittenDataCopy());
        heartbeatPublisher.set(heartbeat++);
        io.updateInputs(inputs);
        assertTrue(inputs.connected);
    }

    private static boolean mismatchAlertActive() {
        return Arrays.stream(AlertSim.getActive()).anyMatch(alert -> alert.text.contains("does not match PhotonLib"));
    }

    @Test
    void matchingVersionIsRead() {
        sendFrameAndRead(MATCHING_UUID);

        assertEquals(1, inputs.rawResults.length);
        assertEquals(false, mismatchAlertActive());
    }

    @Test
    void mismatchedVersionIsIgnoredUntilItIsUpdated() {
        for (int i = 0; i < 3; i++) {
            sendFrameAndRead(OLD_UUID);
            assertEquals(0, inputs.rawResults.length);
            assertTrue(mismatchAlertActive());
        }

        sendFrameAndRead(MATCHING_UUID); // Drops the frames queued during the mismatch
        assertEquals(0, inputs.rawResults.length);
        assertEquals(false, mismatchAlertActive());

        sendFrameAndRead(MATCHING_UUID);
        assertEquals(1, inputs.rawResults.length);
    }
}
