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
import static org.wpilib.units.Units.Meters;

import frc.lib.physics.PhysicsWorld;
import frc.lib.physics.PhysicsWorld.MotorPort;
import frc.robot.subsystems.intake.IntakeLinearConstants;
import frc.robot.subsystems.intake.IntakeRollerConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Checks that the robot rides up on fuel like the real one did in 2026, but isn't held in place by it.
 *
 * <p>Steps the world itself with motors made for this test, so results don't depend on how fast the computer is.
 * Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class StuckOnFuelTest {
    private static final String[] MODULES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};
    private static final double MODULE_XY = 0.2794;
    private static final double WHEEL_RADIUS = 0.05136;
    private static final double TILTED_DEGREES = 4.0; // The same limit as for the match logs

    /** A motor that holds a speed, or with {@code perRad}, a position. */
    private static final class TestMotor implements MotorPort {
        final double perRad;
        final double perRadPerSec;
        final double maxTorque;
        double goalPosition = 0.0;
        double goalVelocity = 0.0;
        double position = 0.0;
        double velocity = 0.0;

        TestMotor(double perRad, double perRadPerSec, double maxTorque) {
            this.perRad = perRad;
            this.perRadPerSec = perRadPerSec;
            this.maxTorque = maxTorque;
        }

        @Override
        public double getMechanismTorqueNewtonMeters() {
            double torque = perRad * (goalPosition - position) + perRadPerSec * (goalVelocity - velocity);
            return Math.clamp(torque, -maxTorque, maxTorque);
        }

        @Override
        public void setMechanismState(double positionRad, double velocityRadPerSec, double accelerationRadPerSecSq) {
            position = positionRad;
            velocity = velocityRadPerSec;
        }
    }

    private final TestMotor[] drive = new TestMotor[4];
    private final TestMotor[] steer = new TestMotor[4];
    private String hopperBefore;
    private PhysicsSim sim;
    private PhysicsWorld world;
    private double tiltedSeconds;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        hopperBefore = System.getProperty(PhysicsSim.HOPPER_PROPERTY);
        System.setProperty(PhysicsSim.HOPPER_PROPERTY, "real");
        sim = PhysicsSim.createIfRequested().orElseThrow();
        world = sim.getWorld();
        for (int i = 0; i < 4; i++) {
            drive[i] = new TestMotor(0.0, 0.6, 10.9); // The torque limit is the real robot's 94 A
            steer[i] = new TestMotor(60.0, 0.8, 20.0);
            world.connectMotor("Drive/Module" + MODULES[i] + "/Drive", drive[i]);
            world.connectMotor("Drive/Module" + MODULES[i] + "/Steer", steer[i]);
        }
        TestMotor slide = new TestMotor(1.0, 0.05, 6.0);
        slide.goalPosition = 0.3 / IntakeLinearConstants.DRUM_RADIUS.in(Meters);
        world.connectMotor(IntakeLinearConstants.NAME, slide);
        TestMotor roller = new TestMotor(0.0, 0.05, 2.5);
        roller.goalVelocity = 220.0;
        world.connectMotor(IntakeRollerConstants.NAME, roller);
        tiltedSeconds = 0.0;
    }

    @AfterEach
    void tearDown() {
        sim.close();
        if (hopperBefore == null) {
            System.clearProperty(PhysicsSim.HOPPER_PROPERTY);
        } else {
            System.setProperty(PhysicsSim.HOPPER_PROPERTY, hopperBefore);
        }
    }

    /**
     * Drives with the intake first until it gets there.
     *
     * @return seconds it took, or {@code timeout}
     */
    private double driveTo(double x, double y, double metersPerSecond, double timeout) {
        for (double time = 0.0; time < timeout; time += 0.02) {
            Pose3d robot = world.getRobotPose();
            Translation2d toGoal = new Translation2d(x - robot.getX(), y - robot.getY());
            if (toGoal.getNorm() < 0.4) {
                return time;
            }
            double yaw = robot.getRotation().getZ();
            double direction = Math.atan2(toGoal.getY(), toGoal.getX());
            double turn = 5.0 * Math.IEEEremainder(direction + Math.PI - yaw, 2.0 * Math.PI);
            setSpeeds(new Translation2d(metersPerSecond, new Rotation2d(direction - yaw)), Math.clamp(turn, -6.0, 6.0));
            for (int step = 0; step < 20; step++) {
                world.step();
            }
            double upright = new Translation3d(0.0, 0.0, 1.0)
                    .rotateBy(robot.getRotation())
                    .getZ();
            if (Math.toDegrees(Math.acos(Math.min(1.0, upright))) > TILTED_DEGREES) {
                tiltedSeconds += 0.02;
            }
        }
        return timeout;
    }

    /** Sets wheel speeds, relative to the robot. */
    private void setSpeeds(Translation2d velocity, double radiansPerSecond) {
        for (int i = 0; i < 4; i++) {
            double moduleX = i < 2 ? MODULE_XY : -MODULE_XY;
            double moduleY = i % 2 == 0 ? MODULE_XY : -MODULE_XY;
            double vx = velocity.getX() - radiansPerSecond * moduleY;
            double vy = velocity.getY() + radiansPerSecond * moduleX;
            double speed = Math.hypot(vx, vy);
            double change = Math.IEEEremainder(Math.atan2(vy, vx) - steer[i].position, 2.0 * Math.PI);
            if (Math.abs(change) > Math.PI / 2.0) { // Shorter to turn the other way and drive in reverse
                change = Math.IEEEremainder(change + Math.PI, 2.0 * Math.PI);
                speed = -speed;
            }
            steer[i].goalPosition = steer[i].position + change;
            drive[i].goalVelocity = speed * Math.cos(change) / WHEEL_RADIUS;
        }
    }

    @Test
    void drivesThroughTheMiddleFuel() {
        // The same way as the auto that used to sit still here for 5 to 8 seconds
        world.setRobotPose(new Pose2d(x(6.35), y(6.9), Rotation2d.k180deg));
        double in = driveTo(x(7.75), y(6.9), 2.5, 4.0);
        double along = driveTo(x(7.8), y(3.5), 2.5, 5.0);
        double out = driveTo(x(6.3), y(3.0), 2.5, 4.0);
        System.out.printf("Through the middle fuel: %.1f + %.1f + %.1f s%n", in, along, out);
        assertTrue(in < 4.0 && along < 5.0 && out < 4.0, "got stuck, at " + world.getRobotPose());
        assertTrue(sim.getFuel().getHeldCount() > 20, "should have collected fuel on the way");
    }

    @Test
    void ridesUpOnFuelInTheDepot() {
        world.setRobotPose(new Pose2d(x(2.2), y(6.0), Rotation2d.ZERO));
        for (double fromRight : new double[] {5.8, 6.2, 5.6, 6.4}) {
            driveTo(x(0.4), y(fromRight), 3.0, 1.5);
            driveTo(x(2.0), y(fromRight), 3.0, 1.5);
        }
        System.out.printf("Tilted by fuel for %.1f s%n", tiltedSeconds);
        assertTrue(tiltedSeconds > 0.2, "fuel should have lifted one side of the robot");
        assertTrue(tiltedSeconds < 6.0, "and it should have come off again");
        assertTrue(world.getRobotPose().getZ() < 0.05, "still on top of fuel at the end");
    }
}
