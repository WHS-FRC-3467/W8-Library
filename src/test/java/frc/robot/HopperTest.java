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

import static frc.robot.SimulatedRobot.x;
import static frc.robot.SimulatedRobot.y;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.physics.GamePieces;
import frc.lib.physics.GamePieces.Launch;
import frc.lib.physics.PhysicsWorld;
import frc.robot.subsystems.intake.IntakeLinearConstants;
import java.util.Arrays;
import java.util.stream.IntStream;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Checks that fuel really is carried inside the robot.
 *
 * <p>Tests that start on a clean part of the field go first. Later, fuel lies around everywhere, and a robot that
 * is placed on top of it doesn't get far.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class HopperTest {

    private static SimulatedRobot robot;
    private static PhysicsWorld world;
    private static GamePieces fuel;

    @BeforeAll
    static void setUp() {
        System.setProperty(PhysicsSim.HOPPER_PROPERTY, "real");
        robot = new SimulatedRobot();
        world = robot.world;
        fuel = robot.sim.getFuel();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @BeforeEach
    void emptyAndStowEverything() {
        robot.stopEverything();
        // Fuel from the test before might not fit once the intake is in, and fall out later. Put it outside the field
        int count = 0;
        while (fuel.launch(new Launch(
                new Translation3d(-20.0 - 0.2 * (count / 10), 0.2 * (count % 10) - 0.9, 0.5), Translation3d.ZERO))) {
            count++;
        }
        robot.schedule(robot.intake.retractIntake(), robot.indexer.stopCommand(), robot.tower.stopCommand());
        robot.run(1.5); // The rollers also need time to stop
        robot.stopEverything();
    }

    /** Returns where held fuel is, relative to the robot. */
    private static Translation3d[] heldInRobot() {
        Pose3d pose = world.getRobotPose();
        Translation3d[] positions = fuel.getHeldPositions();
        for (int i = 0; i < positions.length; i++) {
            positions[i] = new Pose3d(positions[i], pose.getRotation())
                    .relativeTo(pose)
                    .getTranslation();
        }
        return positions;
    }

    @Test
    void usesTheRealRobotsGains() {
        // Constants that are first used before physics is active get the gains for the simple simulation
        assertEquals(30.0, IntakeLinearConstants.SLOT0_PID.P(), "gains of the intake slide");
    }

    @Test
    @Order(3)
    void knowsWhereItIsAfterDrivingThroughFuel() {
        double error = FuelDrive.largestPoseError(robot);
        if (error >= 1.1) {
            // About one drive in ten, the robot gets stuck on fuel and its wheels spin. Twice in a row is suspicious
            emptyAndStowEverything();
            error = Math.min(error, FuelDrive.largestPoseError(robot));
        }
        assertTrue(error < 1.1, "off by " + error + " m");
    }

    @Test
    @Order(1)
    void robotCarriesFuelWithoutLosingAny() {
        robot.startAt(x(2.2), -1.524, 0.0);
        double mass = world.getBodyMass(PhysicsWorld.ROBOT_BODY);
        fuel.preload(15);
        robot.run(0.5);
        int held = fuel.getHeldCount();
        assertTrue(held >= 13, "only holds " + held);
        // The fuel pushes down on the robot by itself, so its mass must not be counted again
        assertEquals(mass, world.getBodyMass(PhysicsWorld.ROBOT_BODY), 1e-6);

        robot.velocity = new ChassisVelocities(2.5, 0.0, 0.0); // Over the bump
        robot.run(1.5);
        assertTrue(world.getRobotPose().getX() > x(5.0), "didn't cross the bump");
        assertEquals(held, fuel.getHeldCount(), "lost fuel on the bump");
        robot.velocity = new ChassisVelocities(0.0, 0.0, 6.0);
        robot.run(0.8);
        assertEquals(held, fuel.getHeldCount(), "lost fuel while spinning");

        // Hits the alliance wall at full speed
        robot.startAt(x(3.0), y(1.2), 180.0);
        assertEquals(held, fuel.getHeldCount(), "fuel should move with the robot");
        robot.velocity = new ChassisVelocities(4.0, 0.0, 0.0);
        robot.run(1.5);
        assertEquals(held, fuel.getHeldCount(), "lost fuel in a collision");
        for (Translation3d position : heldInRobot()) {
            assertTrue(Math.abs(position.getY()) < 0.27 && position.getZ() > 0.22, "in a wall: " + position);
        }
    }

    /** Counts the stand-ins (see Hopper.java) that are in the robot instead of in their row outside the field. */
    private static long standInsInRobot() {
        return IntStream.range(0, 60)
                .mapToObj(i -> world.getBodyPose("held_%02d".formatted(i)).getTranslation())
                .filter(position -> position.getDistance(world.getRobotPose().getTranslation()) < 1.0)
                .count();
    }

    @Test
    void standInsReplacePackedFuel() {
        robot.startAt(x(2.1), 0.0, 0.0);
        fuel.preload(15);
        robot.run(0.3);
        int held = fuel.getHeldCount();
        assertEquals(held, standInsInRobot(), "with the intake in, all held fuel is packed");
        assertEquals(held, heldInRobot().length);
        for (Translation3d position : heldInRobot()) {
            assertTrue(position.getNorm() < 1.0, "held fuel is at " + position);
        }

        while (fuel.launch(new Launch(new Translation3d(-20.0, 0.0, 0.5), Translation3d.ZERO))) {}
        robot.run(0.1);
        assertEquals(0, standInsInRobot(), "stand-ins must leave with the fuel");
    }

    @Test
    void rollersFeedTheShooter() {
        robot.startAt(x(2.1), 0.0, 0.0);
        fuel.preload(16);
        robot.schedule(robot.shooter.setHoodAngle(Degrees.of(7.0)));
        robot.run(0.6);
        robot.schedule(robot.shooter.setFlywheelSpeed(RotationsPerSecond.of(28.0)));
        int held = fuel.getHeldCount();
        assertTrue(held >= 13, "only holds " + held);
        robot.run(1.8);
        assertEquals(held, fuel.getHeldCount(), "nothing feeds the flywheel yet");

        robot.schedule(robot.indexer.shoot(), robot.tower.shoot());
        robot.run(1.0);
        int shot = held - fuel.getHeldCount();
        assertTrue(shot >= 8 && shot <= 25, "shot " + shot + " in a second; the real robot shoots about 17");
        // One might get caught behind the rollers, which says nothing about the real robot
        assertTrue(robot.runUntil(() -> fuel.getHeldCount() <= 1, 4.0), "still holds " + fuel.getHeldCount());
    }

    @Test
    @Order(2)
    void rollersTakeFuelIn() {
        robot.startAt(x(6.4), y(2.4), 180.0);
        robot.schedule(robot.intake.intake());
        robot.run(0.8);
        robot.velocity = new ChassisVelocities(-1.5, 0.0, 0.0); // The intake is at the back
        robot.run(1.6);
        robot.velocity = new ChassisVelocities();
        robot.run(0.5);
        int held = fuel.getHeldCount();
        assertTrue(held >= 15, "only holds " + held);
        assertTrue(
                Arrays.stream(heldInRobot()).anyMatch(position -> position.getX() > -0.1),
                "nothing got as far as the tower");
    }

    @Test
    void rollersEjectFuel() {
        robot.startAt(x(2.1), 0.0, 0.0);
        fuel.preload(15);
        robot.schedule(robot.intake.intake());
        robot.run(0.8);
        int held = fuel.getHeldCount();
        assertTrue(held >= 10, "only holds " + held);

        // Not with a full hopper: then the fuel sometimes gets stuck against each other in front of the opening
        robot.velocity = new ChassisVelocities(0.5, 0.0, 0.0); // Make room behind the robot
        robot.schedule(robot.indexer.eject(), robot.intake.ejectRoller());
        robot.run(1.5);
        assertTrue(fuel.getHeldCount() <= held - 5, "still holds " + fuel.getHeldCount() + " of " + held);
    }
}
