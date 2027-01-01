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
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.physics.Battery;
import frc.lib.physics.Faults;
import frc.lib.physics.PhysicsWorld;
import frc.robot.FaultChooser.Fault;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

/**
 * Breaks the robot in each way that {@link FaultChooser} can, and checks that it matters and that
 * repairing it helps.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class FaultsTest {
    private static final String DRIVE = "Drive/ModuleFrontLeft/Drive";
    private static final String OTHER_DRIVE = "Drive/ModuleBackRight/Drive";
    private static final String STEER = "Drive/ModuleFrontLeft/Steer";
    private static final double WHEEL_RADIUS = 0.05136;

    private static final MockTunableBackend dashboard = new MockTunableBackend();
    private static SimulatedRobot robot;
    private static PhysicsWorld world;
    private static FaultChooser faults;

    @BeforeAll
    static void setUp() {
        TunableRegistry.registerBackend("/Physics", dashboard);
        robot = new SimulatedRobot();
        world = robot.world;
        faults = robot.sim.getFaults();
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @BeforeEach
    void startOver() {
        faults.choose(Fault.NONE);
        robot.stopEverything();
        robot.startAt(x(1.5), y(1.2), 90.0);
    }

    @Test
    void deadDriveMotorMakesNoTorque() {
        faults.choose(Fault.DEAD_DRIVE);
        robot.run(0.1); // Until the next physics step, the torque is the one from before
        double[] torque = largestTorquesWhileDriving();
        assertEquals(0.0, torque[0]);
        assertTrue(torque[1] > 1.0, "the other motors should still work, but made " + torque[1] + " Nm");

        startOver();
        assertTrue(largestTorquesWhileDriving()[0] > 1.0, "still dead after repairing it");
    }

    /** Returns the largest torque of the front left and the back right drive motor, in newton-meters. */
    private static double[] largestTorquesWhileDriving() {
        double[] largest = new double[2];
        robot.velocity = new ChassisVelocities(1.5, 0.0, 0.0);
        robot.runUntil(
                () -> {
                    largest[0] = Math.max(largest[0], Math.abs(world.getMotorTorque(DRIVE)));
                    largest[1] = Math.max(largest[1], Math.abs(world.getMotorTorque(OTHER_DRIVE)));
                    return false;
                },
                1.0);
        return largest;
    }

    @Test
    void deadSteerMotorDoesNotTurnTheWheel() {
        robot.velocity = new ChassisVelocities(0.05, 0.0, 0.0); // Points the wheel forward
        robot.run(0.5);
        double before = world.getMotorPosition(STEER);
        faults.choose(Fault.DEAD_STEER);
        robot.velocity = new ChassisVelocities(0.0, 0.05, 0.0); // Slow, so that the floor doesn't turn it
        robot.run(0.5);
        assertEquals(before, world.getMotorPosition(STEER), Math.toRadians(20.0));

        faults.choose(Fault.NONE);
        robot.run(0.5);
        double turned = Math.abs(world.getMotorPosition(STEER) - before);
        assertEquals(Math.PI / 2.0, turned, Math.toRadians(10.0));
    }

    @Test
    void stiffWheelNeedsMoreTorque() {
        double normal = steadyTorque();
        startOver();
        faults.choose(Fault.STIFF_DRIVE);
        double stiff = steadyTorque();
        startOver();
        double repaired = steadyTorque();
        assertTrue(stiff > normal + 0.6, "only " + stiff + " Nm instead of " + normal);
        assertEquals(normal, repaired, 0.4);
    }

    /** Returns the average torque of the front left drive motor at a steady speed, in newton-meters. */
    private static double steadyTorque() {
        robot.rampTo(1.0, 0.0, 0.0);
        robot.run(0.3);
        double[] sum = new double[1];
        robot.runUntil(
                () -> {
                    sum[0] += world.getMotorTorque(DRIVE);
                    return false;
                },
                0.6);
        return Math.abs(sum[0]) / 30.0;
    }

    @Test
    void slipperyWheelSpins() {
        faults.choose(Fault.SLIPPERY_WHEEL);
        double slippery = mostSlip();
        startOver();
        double repaired = mostSlip();
        assertTrue(slippery > repaired + 0.1, "slipped " + slippery + " m/s, and repaired " + repaired);
    }

    /** Returns how much faster than the robot the front left wheel gets, in meters per second. */
    private static double mostSlip() {
        double most = 0.0;
        // Gently enough that four good wheels don't slip
        for (int i = 1; i <= 30; i++) {
            robot.velocity = new ChassisVelocities(2.0 * i / 30.0, 0.0, 0.0);
            robot.run(SimulatedRobot.LOOP_SECONDS);
            double wheel = Math.abs(world.getMotorVelocity(DRIVE)) * WHEEL_RADIUS;
            most = Math.max(most, wheel - world.getRobotVelocity().getNorm());
        }
        return most;
    }

    @Test
    void deadFlywheelStaysStill() {
        faults.choose(Fault.DEAD_FLYWHEEL);
        robot.schedule(robot.shooter.setFlywheelSpeed(RotationsPerSecond.of(28.0)));
        robot.run(1.0);
        assertEquals(0.0, world.getMotorVelocity("Flywheel"), 0.5);
        faults.choose(Fault.NONE);
        assertTrue(robot.runUntil(() -> world.getMotorVelocity("Flywheel") > 150.0, 3.0), "still dead");
    }

    @Test
    void deadIndexerStaysStill() {
        faults.choose(Fault.DEAD_INDEXER);
        robot.schedule(robot.indexer.shoot());
        robot.run(0.5);
        assertEquals(0.0, world.getMotorVelocity("Indexer"), 0.5);
        faults.choose(Fault.NONE);
        assertTrue(robot.runUntil(() -> world.getMotorVelocity("Indexer") > 5.0, 1.0), "still dead");
    }

    @Test
    void jammedIntakeDoesNotComeOut() {
        robot.schedule(robot.intake.retractIntake());
        robot.run(1.5);
        double in = world.getMotorPosition("Intake Linear");
        faults.choose(Fault.STIFF_INTAKE);
        robot.schedule(robot.intake.intake());
        robot.run(1.5);
        double jammed = world.getMotorPosition("Intake Linear") - in;
        faults.choose(Fault.NONE);
        robot.run(1.5);
        double repaired = world.getMotorPosition("Intake Linear") - in;
        assertTrue(jammed < 0.3 * repaired, "moved " + jammed + " rad, and repaired " + repaired);
    }

    @Test
    void fuelJamsTheIntakeNowAndThen() {
        robot.sim.setRandomSeed(1);
        faults.choose(Fault.INTAKE_JAMS);
        robot.schedule(robot.intake.intake());
        assertTrue(robot.runUntil(() -> world.getMotorVelocity("Intake Roller") > 100.0, 3.0), "never started");
        assertTrue(
                robot.runUntil(() -> world.getMotorVelocity("Intake Roller") < 5.0, 120.0),
                "it should jam about once per minute");
        assertTrue(
                robot.runUntil(() -> world.getMotorVelocity("Intake Roller") > 100.0, 2.5),
                "it should come loose by itself");

        faults.choose(Fault.NONE);
        robot.run(1.0);
        assertTrue(world.getMotorVelocity("Intake Roller") > 100.0, "repairing it should let the roller turn again");
    }

    /** Whatever is waiting for the intake, such as an auto, must be able to go on. */
    @Test
    void jammedIntakeDoesNotBlockForever() {
        Command retract = robot.intake.retractIntake();
        robot.schedule(retract);
        assertTrue(robot.runUntil(() -> !isRunning(retract), 1.9), "a healthy intake should finish by itself");

        faults.choose(Fault.STIFF_INTAKE);
        Command extend = robot.intake.intake();
        robot.schedule(extend);
        robot.run(1.0);
        assertTrue(isRunning(extend), "gave up too early");
        assertTrue(robot.runUntil(() -> !isRunning(extend), 2.0), "still waiting");
        assertTrue(Math.abs(world.getMotorVelocity("Intake Roller")) < 5.0, "the roller runs inside the robot");
    }

    private static boolean isRunning(Command command) {
        return Scheduler.getDefault().isScheduledOrRunning(command);
    }

    @Test
    void weakBatterySagsMore() {
        double normal = lowestVoltage();
        startOver();
        faults.choose(Fault.WEAK_BATTERY);
        double weak = lowestVoltage();
        startOver();
        double repaired = lowestVoltage();
        assertTrue(weak < normal - 1.5, "sagged to " + weak + " V, and a good one to " + normal);
        assertEquals(normal, repaired, 0.7);
    }

    private static double lowestVoltage() {
        double[] lowest = {20.0};
        robot.velocity = new ChassisVelocities(3.0, 0.0, 0.0);
        robot.runUntil(
                () -> {
                    lowest[0] = Math.min(lowest[0], robot.sim.getBattery().getVoltage());
                    return false;
                },
                0.8);
        return lowest[0];
    }

    @Test
    void withoutGyroTheHeadingComesFromTheWheels() {
        Rotation2d before = robot.drive.getRawGyroAngle();
        faults.choose(Fault.GYRO_LOST);
        spin();
        assertEquals(before, robot.drive.getRawGyroAngle(), "it still reads");
        assertEquals(0.0, headingError(), 20.0);

        faults.choose(Fault.NONE);
        robot.run(0.1);
        assertEquals(0.0, headingError(), 1.0);
    }

    /** Turns about 90 degrees. */
    private static void spin() {
        Rotation2d before = realHeading();
        robot.velocity = new ChassisVelocities(0.0, 0.0, 1.5);
        robot.run(1.0);
        robot.velocity = new ChassisVelocities();
        robot.run(0.3);
        assertTrue(Math.abs(realHeading().minus(before).getDegrees()) > 45.0, "never turned");
    }

    @Test
    void driftingGyroMisleadsTheRobot() {
        faults.choose(Fault.GYRO_DRIFT);
        double start = world.getTime();
        robot.run(3.0);
        assertEquals(world.getTime() - start, headingError(), 0.5); // 1 degree per second

        faults.choose(Fault.NONE);
        robot.run(0.1);
        assertEquals(0.0, headingError(), 0.5);
    }

    private static Rotation2d realHeading() {
        return world.getRobotPose().toPose2d().getRotation();
    }

    /** Returns how wrong the robot code is about its heading, in degrees. */
    private static double headingError() {
        return GlobalPoseEstimator.getInstance()
                .getEstimatedPose()
                .getRotation()
                .minus(realHeading())
                .getDegrees();
    }

    /** Steps two worlds of its own, because no two runs of the whole robot in real time are the same. */
    @Test
    void repairingLeavesNoTrace() {
        double[] untouched = roll(false);
        assertArrayEquals(untouched, roll(true));
    }

    private static double[] roll(boolean breakAndRepair) {
        Path library = Path.of(System.getProperty(PhysicsSim.LIBRARY_PROPERTY));
        try (PhysicsWorld other = new PhysicsWorld(library, world.getModel())) {
            Faults otherFaults = new Faults(other, new Battery(12.0, 0.01, 0.2, 7.0));
            if (breakAndRepair) {
                otherFaults.killMotor(DRIVE);
                otherFaults.addFriction(DRIVE, 5.0);
                otherFaults.addFriction(DRIVE, 2.0); // Twice, which must also be undone
                otherFaults.loseGrip(DRIVE, 0.2);
                otherFaults.driftGyro(1.0);
                otherFaults.disconnectGyro();
                otherFaults.clear();
                assertTrue(other.getGyro().isConnected());
            }
            other.setFreeBody(
                    PhysicsWorld.ROBOT_BODY,
                    new Pose3d(x(2.0), y(1.5), 0.01, new Rotation3d()),
                    new Translation3d(1.0, 0.5, 0.0));
            for (int i = 0; i < 300; i++) {
                other.step();
            }
            return other.getJointPositions();
        }
    }

    @Test
    void dashboardPicksTheFault() {
        assertTrue(world.getGyro().isConnected());
        pickOnDashboard(Fault.GYRO_LOST);
        assertFalse(world.getGyro().isConnected());
        pickOnDashboard(Fault.NONE);
        assertTrue(world.getGyro().isConnected());
    }

    private static void pickOnDashboard(Fault fault) {
        dashboard.setValue("/Physics/Fault/selected", fault.label);
        TunableRegistry.update(); // What the robot does every loop
        faults.periodic();
    }

    @Test
    void namesWorkOnTheCommandLine() {
        assertEquals("dead-drive", Fault.DEAD_DRIVE.optionName());
        String before = System.getProperty(FaultChooser.FAULT_PROPERTY);
        try {
            System.setProperty(FaultChooser.FAULT_PROPERTY, "gyro-lost");
            assertEquals(Fault.GYRO_LOST, FaultChooser.requested());
            System.setProperty(FaultChooser.FAULT_PROPERTY, "nonsense");
            String message = assertThrows(IllegalArgumentException.class, FaultChooser::requested)
                    .getMessage();
            assertTrue(message.contains("gyro-lost"), "should list the names: " + message);
        } finally {
            if (before == null) {
                System.clearProperty(FaultChooser.FAULT_PROPERTY);
            } else {
                System.setProperty(FaultChooser.FAULT_PROPERTY, before);
            }
        }
    }
}
