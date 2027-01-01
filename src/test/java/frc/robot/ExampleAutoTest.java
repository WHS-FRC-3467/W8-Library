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
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.AutoConstants;
import frc.robot.commands.autos.AutoUtil;
import frc.robot.commands.autos.Example;
import java.util.Set;
import java.util.TreeSet;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;

/**
 * Checks that the example auto, which others get copied from, gets where it should without hitting anything.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class ExampleAutoTest {
    private static final Set<String> OBSTACLES = Set.of("hub", "trench", "tower", "guardrail", "allianceWall");

    private static SimulatedRobot robot;

    @BeforeAll
    static void setUp() {
        robot = new SimulatedRobot();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void getsToTheShootingSpotWithoutHittingAnything(boolean mirrored) {
        Scheduler scheduler = Scheduler.getDefault();
        robot.stopEverything();
        Example auto = new Example("Example", mirrored);
        Pose2d start = auto.getPoses().first();
        robot.startAt(start.getX(), start.getY(), start.getRotation().getDegrees());
        // The example auto only uses the drive-to-pose controller from its context
        Command command = auto.create(new AutoUtil.AutoCtx(
                robot.drive,
                null,
                null,
                null,
                null,
                new DriveToPose(robot.drive, AutoConstants.DEFAULT_DRIVE_TO_POSE_CONFIG)));
        scheduler.schedule(command);

        Set<String> hits = new TreeSet<>();
        double began = robot.world.getTime();
        // Not robot.run(), because that also tells the drive what to do
        while (robot.world.getTime() - began < AutoTrial.AUTO_SECONDS) {
            scheduler.run();
            if (!scheduler.isScheduledOrRunning(command)) {
                break;
            }
            robot.world.advance(SimulatedRobot.LOOP_SECONDS);
            robot.world.getThingsTouchingRobot().stream()
                    .filter(OBSTACLES::contains)
                    .forEach(hits::add);
        }

        assertTrue(!scheduler.isScheduledOrRunning(command), "never finished");
        assertEquals(Set.of(), hits, "hit something");
        Pose2d real = robot.world.getRobotPose().toPose2d();
        double distance =
                real.getTranslation().getDistance(auto.getPoses().getLast().getTranslation());
        assertTrue(distance < 0.3, "ended " + distance + " m from the shooting spot, at " + real);
    }
}
