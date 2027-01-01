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
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.physics.OtherRobot;
import frc.lib.physics.OtherRobotBehaviors;
import frc.lib.physics.PhysicsWorld;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Has our own simulated robot, with its real drive code, push against other robots.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class DefenseTest {
    private static SimulatedRobot robot;
    private static PhysicsWorld world;
    private static OtherRobots others;

    @BeforeAll
    static void setUp() {
        robot = new SimulatedRobot();
        world = robot.world;
        others = robot.sim.getOtherRobots();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @AfterEach
    void clearField() {
        others.removeAll();
        robot.stopEverything();
    }

    @Test
    void ourRobotCanPushAParkedRobot() {
        robot.startAt(x(1.6), y(0.65), 0.0);
        OtherRobot parked = others.add(new Pose2d(x(2.8), y(0.65), Rotation2d.ZERO), OtherRobotBehaviors.standStill());
        robot.run(0.3);
        robot.rampTo(2.0, 0.0, 0.0);
        double force = 0.0; // On average, because its tires jerk while they slide
        for (int i = 0; i < 20; i++) {
            robot.run(0.05);
            force += parked.getTireForce() / 20;
        }
        double gap = parked.getPose().getX() - world.getRobotPose().getX();
        assertTrue(gap > 0.85, "drove through it: " + gap);
        assertTrue(world.getThingsTouchingRobot().contains("otherRobot"), "touching it wasn't noticed");
        assertTrue(force > 350.0, "should resist with its brakes: " + force + " N");
        assertTrue(parked.getPose().getX() > x(2.9), "should be pushed: " + parked.getPose());
        assertTrue(world.getRobotVelocity().getX() < 1.7, "should slow us down: " + world.getRobotVelocity());
    }

    @Test
    void defenderKeepsUsFromTheHub() {
        robot.startAt(x(1.9), 0.0, 0.0);
        robot.velocity = new ChassisVelocities(1.5, 0.0, 0.0);
        robot.run(1.5);
        double undefended = world.getRobotPose().getX();
        assertTrue(undefended > x(3.0), "the way should be clear: " + undefended);

        robot.stopEverything();
        robot.startAt(x(1.9), 0.0, 0.0);
        others.addDefender(new Pose2d(x(3.2), 0.0, Rotation2d.PI));
        robot.velocity = new ChassisVelocities(1.5, 0.0, 0.0);
        robot.run(1.5);
        double defended = world.getRobotPose().getX();
        assertTrue(defended < undefended - 0.5, "defender did not help: " + defended + ", without " + undefended);
    }
}
