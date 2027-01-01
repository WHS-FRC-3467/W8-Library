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
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.physics.OtherRobot;
import frc.lib.physics.OtherRobotBehaviors;
import frc.lib.physics.PhysicsWorld;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/**
 * Checks how defenders and partners move on the real field. Steps the world itself, so results don't
 * depend on how fast the computer is. {@link DefenseTest} has our own robot push against them.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class OtherRobotsTest {
    private static final double GRAVITY = 9.81;
    private static final double BUMP_Y = -1.524;

    private PhysicsSim sim;
    private PhysicsWorld world;
    private OtherRobots others;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        sim = PhysicsSim.createIfRequested().orElseThrow();
        world = sim.getWorld();
        others = sim.getOtherRobots();
        world.setRobotPose(new Pose2d(x(1.5), y(1.0), Rotation2d.ZERO)); // Out of the way
    }

    @AfterEach
    void tearDown() {
        DriverStationSim.resetData();
        DriverStationSim.notifyNewData();
        sim.close();
    }

    private void simulate(double seconds) {
        for (long i = Math.round(seconds / world.getTimestep()); i > 0; i--) {
            world.step();
        }
    }

    private static Pose2d facingBlue(double x, double y) {
        return new Pose2d(x, y, Rotation2d.ZERO);
    }

    @Test
    void nobodyIsOnTheFieldUntilAsked() {
        List<String> names = world.findFreeBodies("other_robot");
        assertEquals(3, names.size());
        simulate(0.5);
        others.periodic();
        simulate(0.5);
        for (String name : names) {
            Translation3d position = world.getBodyPose(name).getTranslation();
            assertTrue(position.getX() < x(-5.0), name + " should wait outside, but is at " + position);
            assertEquals(0.0, position.getZ(), 0.01);
        }

        OtherRobot robot = others.add(facingBlue(x(2.8), y(6.0)), OtherRobotBehaviors.standStill());
        assertTrue(robot.isOnField());
        simulate(0.5);
        assertEquals(x(2.8), robot.getPose().getX(), 0.01);
        others.removeAll();
        assertFalse(robot.isOnField());
        simulate(0.5);
        assertTrue(robot.getPose().getX() < x(-5.0));
    }

    @Test
    void neverAcceleratesHarderThanItsTiresGrip() {
        OtherRobot robot = others.add(facingBlue(x(6.2), y(0.6)), OtherRobotBehaviors.standStill());
        simulate(0.5);
        robot.setBehavior(pose -> new ChassisVelocities(100.0, 0.0, 0.0));
        simulate(0.15); // Below about 2.3 m/s its motors are strong enough to use all the grip
        double acceleration = robot.getVelocity().getX() / 0.15;
        assertEquals(0.8 * GRAVITY, acceleration, 0.5, "should be limited by a grip of 0.8");
        simulate(0.8);
        double speed = robot.getVelocity().getX();
        assertTrue(speed > 3.0 && speed < 5.0, "should be near its top speed, but does " + speed);

        // It can't stop instantly either
        robot.setBehavior(OtherRobotBehaviors.standStill());
        simulate(0.1);
        assertEquals(speed - 0.1 * 0.8 * GRAVITY, robot.getVelocity().getX(), 0.15);
    }

    @Test
    void canNotDriveInTheAir() {
        OtherRobot robot = others.add(facingBlue(x(6.2), y(0.6)), pose -> new ChassisVelocities(3.0, 0.0, 0.0));
        String name = world.findFreeBodies("other_robot").get(0);
        world.setFreeBody(
                name, new Pose3d(new Translation3d(x(6.2), y(0.6), 1.0), Rotation3d.ZERO), Translation3d.ZERO);
        simulate(0.3);
        assertTrue(robot.getPose().getZ() > 0.4);
        assertEquals(0.0, robot.getVelocity().getX(), 0.01);
    }

    @Test
    void crossesTheBumpAndCanParkOnIt() {
        OtherRobot robot = others.add(
                facingBlue(x(2.8), BUMP_Y),
                OtherRobotBehaviors.loop(List.of(facingBlue(x(6.4), BUMP_Y), facingBlue(x(2.8), BUMP_Y)), 2.5));
        double highest = 0.0;
        double steepest = 0.0;
        double furthest = x(0.0);
        for (int i = 0; i < 600 && !(furthest > x(6.0) && robot.getPose().getX() < x(3.2)); i++) {
            simulate(0.01);
            Pose3d pose = robot.getPose();
            highest = Math.max(highest, pose.getZ());
            steepest = Math.max(steepest, Math.abs(pose.getRotation().getY()));
            furthest = Math.max(furthest, pose.getX());
        }
        assertTrue(furthest > x(6.2), "never got across, only to x = " + furthest);
        assertTrue(robot.getPose().getX() < x(3.2), "never came back: " + robot.getPose());
        assertEquals(BUMP_Y, robot.getPose().getY(), 0.1);
        assertTrue(highest > 0.1 && highest < 0.35, "went " + highest + " m up");
        assertTrue(steepest > Math.toRadians(8.0) && steepest < Math.toRadians(30.0), "tilted " + steepest);

        // Parked halfway up a ramp, its brakes must hold
        robot.setBehavior(pose -> new ChassisVelocities(1.0, 0.0, 0.0));
        for (int i = 0; i < 400 && robot.getPose().getX() < x(4.32); i++) {
            simulate(0.01);
        }
        robot.setBehavior(OtherRobotBehaviors.standStill());
        simulate(0.5);
        Pose3d parked = robot.getPose();
        assertTrue(Math.abs(parked.getRotation().getY()) > Math.toRadians(8.0), "not on the ramp: " + parked);
        simulate(2.0);
        assertEquals(0.0, parked.getTranslation().getDistance(robot.getPose().getTranslation()), 0.02);
    }

    @Test
    void robotsPushFuelAndEachOther() {
        OtherRobot parked = others.add(facingBlue(x(6.2), y(2.2)), OtherRobotBehaviors.standStill());
        OtherRobot pusher = others.add(facingBlue(x(6.2), y(0.7)), pose -> new ChassisVelocities(0.0, 3.0, 0.0));
        simulate(1.0);
        double gap = parked.getPose().getY() - pusher.getPose().getY();
        assertTrue(gap > 0.85, "they went through each other: " + gap);
        assertTrue(parked.getPose().getY() > y(2.25), "a moving robot should shove a parked one");

        others.removeAll();
        Translation3d[] before = sim.getFuel().getFieldPositions();
        others.add(facingBlue(x(6.2), y(5.0)), pose -> new ChassisVelocities(2.0, 0.0, 0.0));
        simulate(1.0);
        Translation3d[] after = sim.getFuel().getFieldPositions();
        int moved = 0;
        for (int i = 0; i < before.length; i++) {
            moved += before[i].getDistance(after[i]) > 0.1 ? 1 : 0;
        }
        assertTrue(moved > 20, "only moved " + moved + " fuel");
    }

    @Test
    void defenderGetsBetweenTheRobotAndTheHub() {
        Translation2d hub = new Translation2d(-3.6475, 0.0);
        world.setRobotPose(facingBlue(x(2.6), y(2.4)));
        OtherRobot defender = others.addDefender(facingBlue(x(1.4), y(1.2))); // On the wrong side of our robot
        Translation2d start = world.getRobotPose().toPose2d().getTranslation();
        simulate(2.5);
        Translation2d robot = world.getRobotPose().toPose2d().getTranslation();
        Translation2d other = defender.getPose().toPose2d().getTranslation();
        assertTrue(
                hub.getDistance(other) < hub.getDistance(robot) - 0.6,
                "not between: robot " + robot + ", defender " + other);
        // Nothing holds our robot's wheels here, so a defender that pushes moves it easily
        assertTrue(hub.getDistance(robot) > hub.getDistance(start) + 0.2, "was not pushed away: " + robot);
    }

    @Test
    void robotsFromTheDashboardGetTheirOwnPlaces() {
        others.choose(0, OtherRobots.Choice.STAND_STILL);
        others.choose(1, OtherRobots.Choice.STAND_STILL);
        others.choose(2, OtherRobots.Choice.STAND_STILL);
        simulate(0.5);
        for (int i = 0; i < 3; i++) {
            Translation3d place = others.get(i).getPose().getTranslation();
            assertTrue(place.getDistance(world.getRobotPose().getTranslation()) > 1.3, "on top of us: " + place);
            assertTrue(
                    place.getDistance(others.get((i + 1) % 3).getPose().getTranslation()) > 1.3, "too close: " + place);
        }
    }

    @Test
    void robotsThatStoodStillForLongCanStillStart() {
        OtherRobot robot = others.add(facingBlue(x(6.2), y(0.6)), OtherRobotBehaviors.standStill());
        simulate(3.0); // MuJoCo stops simulating it by now
        robot.setBehavior(pose -> new ChassisVelocities(1.0, 0.0, 0.0));
        simulate(0.5);
        assertEquals(1.0, robot.getVelocity().getX(), 0.05);
    }

    @Test
    void secondControllerDrivesOnlyWhenConnectedAndEnabled() {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        others.choose(0, OtherRobots.Choice.CONTROLLER);
        OtherRobot robot = others.get(0);
        assertTrue(robot.isOnField());
        double start = robot.getPose().getX();
        others.updateInputs();
        simulate(0.5);
        assertEquals(start, robot.getPose().getX(), 0.01, "no controller is connected");

        XboxControllerSim controller = new XboxControllerSim(OtherRobots.CONTROLLER_PORT);
        controller.setAxesMaximumIndex(6);
        controller.setLeftY(1.0); // Toward the driver
        controller.notifyNewData();
        others.updateInputs();
        simulate(0.5);
        assertTrue(robot.getPose().getX() < start - 0.4, "should have driven: " + robot.getPose());

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        others.updateInputs();
        simulate(1.0);
        assertEquals(0.0, robot.getVelocity().getNorm(), 0.02, "should stop when disabled");

        others.choose(0, OtherRobots.Choice.OFF);
        assertFalse(robot.isOnField());
    }
}
