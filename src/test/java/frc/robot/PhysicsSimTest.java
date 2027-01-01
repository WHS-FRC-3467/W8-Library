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
import frc.lib.physics.PhysicsWorld;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.autos.Example;
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

/**
 * Runs the real subsystems in the physics simulation and checks what the robot really does, not
 * just what its sensors say.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class PhysicsSimTest {
    private static final double HUB_X = -3.6475;

    private static SimulatedRobot robot;
    private static PhysicsWorld world;
    private static GamePieces fuel;

    @BeforeAll
    static void setUp() {
        robot = new SimulatedRobot();
        world = robot.world;
        fuel = robot.sim.getFuel();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @BeforeEach
    void stopEverything() {
        robot.stopEverything();
    }

    @Test
    void drivesWhereItIsToldAndOdometryAgrees() {
        robot.startAt(x(1.5), y(1.2), 90.0);
        // Robot forward is field +y here, and robot left is field -x
        robot.rampTo(1.5, 0.0, 0.0);
        robot.run(0.5);
        assertEquals(1.5, world.getRobotVelocity().getY(), 0.1);
        robot.rampTo(0.0, -1.0, 1.0);
        robot.run(0.2);
        Rotation2d before = world.getRobotPose().toPose2d().getRotation();
        double start = world.getTime();
        robot.run(0.5);
        Rotation2d turned = world.getRobotPose().toPose2d().getRotation().minus(before);
        assertEquals(1.0, turned.getRadians() / (world.getTime() - start), 0.15);
        robot.rampTo(0.0, 0.0, 0.0);
        robot.run(0.5);
        assertEquals(0.0, world.getRobotVelocity().getNorm(), 0.05);

        Pose2d real = world.getRobotPose().toPose2d();
        Pose2d estimated = GlobalPoseEstimator.getInstance().getEstimatedPose();
        assertTrue(real.getY() > y(2.0), "never moved: " + real);
        assertEquals(
                0.0,
                real.getTranslation().getDistance(estimated.getTranslation()),
                0.15,
                "real " + real + ", estimated " + estimated);
        assertEquals(0.0, real.getRotation().minus(estimated.getRotation()).getDegrees(), 1.0);
    }

    @Test
    void wallsStopTheRobotButOdometryDoesNotNotice() {
        robot.startAt(x(2.0), y(1.0), 180.0);
        robot.velocity = new ChassisVelocities(3.0, 0.0, 0.0);
        robot.run(2.0);
        double fromWall = world.getRobotPose().getX() - x(0.0);
        assertTrue(
                fromWall > 0.4 && fromWall < 0.6, "should be against the alliance wall, not " + fromWall + " m away");
        assertTrue(world.getThingsTouchingRobot().contains("allianceWall"), "touching the wall wasn't noticed");
        double estimated = GlobalPoseEstimator.getInstance().getEstimatedPose().getX() - x(0.0);
        assertTrue(estimated < fromWall - 0.2, "the wheels should have slipped, but odometry says " + estimated + " m");
    }

    @Test
    void robotFitsUnderTheTrench() {
        robot.startAt(x(3.0), y(0.64), 0.0);
        robot.rampTo(2.0, 0.0, 0.0);
        assertTrue(robot.runUntil(() -> world.getRobotPose().getX() > x(5.8), 3.0), "stuck at " + world.getRobotPose());
        robot.rampTo(0.0, 0.0, 0.0);
    }

    @Test
    void driverIsNotReversedAfterAnAuto() {
        for (AllianceStationID station : List.of(AllianceStationID.RED_1, AllianceStationID.BLUE_1)) {
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.notifyNewData();
            Pose2d pose = new Example("Example", false).getPoses().getLast();
            robot.startAt(pose.getX(), pose.getY(), pose.getRotation().getDegrees());

            robot.schedule(DriveCommands.joystickDrive(robot.drive, () -> 0.5, () -> 0.0, () -> 0.0));
            robot.run(0.5);
            double awayFromRedWall = world.getRobotVelocity().getX();
            robot.stopEverything();
            robot.run(0.3);
            double awayFromOurWall = station == AllianceStationID.RED_1 ? awayFromRedWall : -awayFromRedWall;
            assertTrue(awayFromOurWall > 0.5, station + " drove at " + awayFromOurWall + " m/s");
        }
    }

    @Test
    void bumpTiltsTheRobot() {
        robot.startAt(x(3.2), -1.524, 0.0);
        robot.velocity = new ChassisVelocities(1.5, 0.0, 0.0);
        assertTrue(
                robot.runUntil(() -> world.getRobotPose().getRotation().getY() < Math.toRadians(-8.0), 2.0), "no tilt");
        robot.run(0.04);
        assertTrue(robot.drive.isAngled(), "the gyro should have noticed");
    }

    @Test
    void intakeCollectsFuel() {
        robot.startAt(x(6.4), y(5.2), 180.0);
        robot.schedule(robot.intake.intake());
        robot.run(0.8);
        int before = fuel.getHeldCount();
        robot.velocity = new ChassisVelocities(-1.5, 0.0, 0.0); // The intake is at the back
        robot.run(1.5);
        assertTrue(fuel.getHeldCount() >= before + 10, "only held " + fuel.getHeldCount());
    }

    @Test
    void shotsScoreAndSlowTheFlywheel() {
        double distance = 2.5; // Speed and angle for this distance are from the real robot's shot map
        robot.startAt(HUB_X - distance, 0.0, 0.0);
        fuel.preload(8);
        int held = fuel.getHeldCount();
        int scored = fuel.getScore("RedHub");

        // The hood stays where it was left after its command ends
        robot.schedule(robot.shooter.setHoodAngle(Degrees.of(7.0)));
        robot.run(0.6);
        robot.schedule(robot.shooter.setFlywheelSpeed(RotationsPerSecond.of(28.0)));
        robot.run(1.8);
        double speed = world.getMotorVelocity("Flywheel");
        assertEquals(28.0, speed / (2.0 * Math.PI), 1.5);

        robot.schedule(robot.indexer.shoot(), robot.tower.shoot());
        double[] slowest = {speed};
        robot.runUntil(
                () -> {
                    slowest[0] = Math.min(slowest[0], world.getMotorVelocity("Flywheel"));
                    return fuel.getHeldCount() == 0;
                },
                5.0);
        robot.run(1.5); // Let the last one land
        assertEquals(0, fuel.getHeldCount());
        assertTrue(slowest[0] < speed - 2.0, "shooting should slow the flywheel");
        int made = fuel.getScore("RedHub") - scored;
        assertTrue(made >= 0.8 * held, "only " + made + " of " + held + " went in");
    }

    @Test
    void robotCanSitStill() {
        robot.startAt(x(2.0), y(1.5), 30.0);
        robot.run(0.5);
        Pose3d before = world.getRobotPose();
        robot.run(1.5);
        Pose3d after = world.getRobotPose();
        assertEquals(0.0, before.getTranslation().getDistance(after.getTranslation()), 0.005);
        assertEquals(
                0.0,
                before.getRotation()
                        .toRotation2d()
                        .minus(after.getRotation().toRotation2d())
                        .getDegrees(),
                0.3);
    }
}
