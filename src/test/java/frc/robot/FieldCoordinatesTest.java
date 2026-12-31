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

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import frc.lib.util.FieldUtil;
import frc.robot.FieldConstants.AprilTagLayoutType;
import java.io.IOException;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.driverstation.Alliance;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;

/** Checks that everything about the field uses the same origin: its center, with +X toward blue. */
class FieldCoordinatesTest {
    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize());
    }

    @AfterEach
    void resetAlliance() {
        setAlliance(AllianceStationID.RED_1);
    }

    private static void setAlliance(AllianceStationID station) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    @ParameterizedTest
    @CsvSource({
        "andymark, 2026-official, 32",
        "andymark, 2026-notrench, 24",
        "welded, 2026-official, 32",
        "welded, 2026-notrench, 24"
    })
    void tagLayoutsMatchWpilib(String folder, String file, int tagCount) throws IOException {
        Field ours = Field.loadFromFile(Path.of("src/main/deploy/apriltags", folder, file + ".json"));
        Field wpilib = Field.loadFromResource("/org/wpilib/fields/frc/2026-rebuilt-" + folder + ".json");

        assertEquals(tagCount, ours.getTags().size());
        for (FieldTag tag : ours.getTags()) {
            Pose3d expected = wpilib.getTagPose(tag.getID()).orElseThrow();
            Pose3d actual = ours.getTagPose(tag.getID()).orElseThrow();
            assertEquals(
                    0.0, expected.getTranslation().getDistance(actual.getTranslation()), 1e-6, "tag " + tag.getID());
            assertEquals(
                    0.0,
                    expected.getRotation().relativeTo(actual.getRotation()).getAngle(),
                    1e-6,
                    "tag " + tag.getID());
        }
    }

    @Test
    void constantsDescribeTheRedHalf() {
        assertEquals(0.0, FieldConstants.Hub.TOP_CENTER_POINT.getY(), 1e-9);
        assertTrue(FieldConstants.Hub.TOP_CENTER_POINT.getX() < 0.0);
        assertTrue(FieldConstants.Tower.CENTER_POINT.getX() < FieldConstants.Hub.NEAR_FACE.getX());
        assertTrue(FieldConstants.Hub.NEAR_FACE.getX() < FieldConstants.Hub.FAR_FACE.getX());
        assertTrue(FieldConstants.Hub.RIGHT_FACE.getY() < FieldConstants.Hub.LEFT_FACE.getY());
        // Every tag on a hub face is as far from its center as the face is
        assertEquals(
                FieldConstants.Hub.WIDTH,
                FieldConstants.Hub.FAR_FACE.getX() - FieldConstants.Hub.NEAR_FACE.getX(),
                0.02);
    }

    @Test
    void onlyBlueIsFlipped() {
        Translation2d redHub = FieldConstants.Hub.TOP_CENTER_POINT.toTranslation2d();

        setAlliance(AllianceStationID.RED_1);
        assertFalse(FieldUtil.shouldFlip(), Alliance.RED + " should not flip");
        assertEquals(redHub, FieldUtil.apply(redHub));

        setAlliance(AllianceStationID.BLUE_1);
        assertTrue(FieldUtil.shouldFlip(), Alliance.BLUE + " should flip");
        // Tag 26 is the blue hub's version of tag 10
        Translation2d blueNearFace = AprilTagLayoutType.OFFICIAL
                .getLayout()
                .getTagPose(26)
                .orElseThrow()
                .getTranslation()
                .toTranslation2d();
        Translation2d flipped = FieldUtil.apply(FieldConstants.Hub.NEAR_FACE.getTranslation());
        assertEquals(0.0, flipped.getDistance(blueNearFace), 0.01);
    }

    @Test
    void fieldBoundsAreCentered() {
        double halfLength = FieldConstants.FIELD_LENGTH / 2.0;
        double halfWidth = FieldConstants.FIELD_WIDTH / 2.0;

        assertTrue(FieldUtil.isPoseInField(Translation2d.ZERO, Meters.zero()));
        assertTrue(FieldUtil.isPoseInField(new Translation2d(-halfLength + 0.1, -halfWidth + 0.1), Meters.zero()));
        assertTrue(FieldUtil.isPoseInField(new Translation2d(halfLength - 0.1, halfWidth - 0.1), Meters.zero()));
        assertFalse(FieldUtil.isPoseInField(new Translation2d(halfLength + 0.1, 0.0), Meters.zero()));
        assertFalse(FieldUtil.isPoseInField(new Translation2d(0.0, -halfWidth - 0.1), Meters.zero()));
        assertFalse(FieldUtil.isPoseInField(new Translation2d(halfLength - 0.1, 0.0), Meters.of(0.5)));
    }
}
