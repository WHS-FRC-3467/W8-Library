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
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.physics.GamePieces;
import frc.lib.physics.PhysicsWorld;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Checks the simple way of holding fuel, in which it disappears into the robot.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class SimpleHopperTest {
    private static SimulatedRobot robot;
    private static PhysicsWorld world;
    private static GamePieces fuel;

    @BeforeAll
    static void setUp() {
        System.setProperty(PhysicsSim.HOPPER_PROPERTY, "simple");
        robot = new SimulatedRobot();
        world = robot.world;
        fuel = robot.sim.getFuel();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @Test
    void knowsWhereItIsAfterDrivingThroughFuel() {
        double error = FuelDrive.largestPoseError(robot);
        assertTrue(error < 0.9, "off by " + error + " m");
    }

    @Test
    void collectsShootsAndEjects() {
        double emptyMass = world.getBodyMass(PhysicsWorld.ROBOT_BODY) - fuel.getHeldCount() * 0.215;

        robot.startAt(x(6.4), y(5.2), 180.0);
        robot.schedule(robot.intake.intake());
        robot.run(0.8);
        robot.velocity = new ChassisVelocities(-1.5, 0.0, 0.0);
        robot.run(1.5);
        robot.velocity = new ChassisVelocities();
        robot.run(0.3);
        int held = fuel.getHeldCount();
        assertTrue(held >= 18, "only holds " + held);
        assertEquals(emptyMass + held * 0.215, world.getBodyMass(PhysicsWorld.ROBOT_BODY), 1e-6);

        robot.velocity = new ChassisVelocities(1.0, 0.0, 0.0);
        robot.schedule(robot.indexer.eject(), robot.intake.ejectRoller());
        robot.run(0.8);
        int ejected = held - fuel.getHeldCount();
        assertTrue(ejected >= 5, "only ejected " + ejected);

        robot.stopEverything();
        robot.schedule(robot.shooter.setFlywheelSpeed(RotationsPerSecond.of(28.0)));
        robot.run(1.8);
        robot.schedule(robot.indexer.shoot(), robot.tower.shoot());
        assertTrue(robot.runUntil(() -> fuel.getHeldCount() == 0, 5.0), "still holds " + fuel.getHeldCount());
        assertEquals(emptyMass, world.getBodyMass(PhysicsWorld.ROBOT_BODY), 1e-6);
    }
}
