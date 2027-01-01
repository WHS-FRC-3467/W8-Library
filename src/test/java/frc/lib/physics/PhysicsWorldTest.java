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

package frc.lib.physics;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.RobotController;

/**
 * Checks {@link PhysicsWorld} and {@link GamePieces} against physics that can be worked out by hand,
 * in a tiny world. Steps the world itself, so results don't depend on how fast the computer is.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = "physics.library", matches = ".+")
class PhysicsWorldTest {
    private static final double GRAVITY = 9.81;
    private static final double WHEEL_INERTIA = 0.02;

    private static final String MODEL = """
            <mujoco>
              <option timestep="0.002"><flag sleep="enable"/></option>
              <worldbody>
                <geom type="plane" size="20 20 0.1"/>
                <body name="robot" pos="1 2 0.1">
                  <freejoint name="robot"/>
                  <geom type="box" size="0.4 0.4 0.1" mass="50"/>
                  <body name="wheel" pos="0 0 0.5">
                    <joint name="wheel" axis="0 1 0"/>
                    <geom type="sphere" size="0.05" mass="1" contype="0" conaffinity="0"/>
                    <inertial pos="0 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
                  </body>
                </body>
                <replicate count="3" offset="0 0.5 0" sep="_">
                  <body name="ball" pos="5 0 0.075"><freejoint name="ball"/><geom size="0.075" mass="0.2"/></body>
                </replicate>
                <replicate count="2" offset="0 0.5 0" sep="_">
                  <body name="ball_spare" pos="-5 0 0.075">
                    <freejoint name="ball_spare"/><geom size="0.075" mass="0.2"/>
                  </body>
                </replicate>
              </worldbody>
              <actuator><motor name="Wheel" joint="wheel"/><motor name="Push" joint="robot" gear="1 0 0 0 0 0"/></actuator>
            </mujoco>
            """;

    /** A motor that applies whatever torque the test sets, and remembers what its sensors read. */
    private static class FakeMotor implements PhysicsWorld.MotorPort {
        double torque = 0.0;
        double position = 0.0;
        double velocity = 0.0;
        double acceleration = 0.0;

        @Override
        public double getMechanismTorqueNewtonMeters() {
            return torque;
        }

        @Override
        public void setMechanismState(double positionRad, double velocityRadPerSec, double accelerationRadPerSecSq) {
            position = positionRad;
            velocity = velocityRadPerSec;
            acceleration = accelerationRadPerSecSq;
        }
    }

    @TempDir
    static Path folder;

    private PhysicsWorld world;

    @BeforeEach
    void setUp() throws IOException {
        Path model = Files.writeString(folder.resolve("world.xml"), MODEL);
        world = new PhysicsWorld(Path.of(System.getProperty("physics.library")), model);
    }

    @AfterEach
    void tearDown() {
        world.close();
    }

    private void simulate(double seconds) {
        long steps = Math.round(seconds / world.getTimestep());
        for (long i = 0; i < steps; i++) {
            world.step();
        }
    }

    @Test
    void readsTheModel() {
        assertEquals(0.002, world.getTimestep(), 1e-9);
        assertEquals(0.0, world.getTime(), 1e-9);
        assertEquals(1.0, world.getRobotPose().getX(), 1e-9);
        assertEquals(2.0, world.getRobotPose().getY(), 1e-9);
        simulate(1.0);
        assertEquals(1.0, world.getTime(), 1e-6);
    }

    @Test
    void explainsWhatIsWrongWithABadModel() throws IOException {
        Path bad = Files.writeString(folder.resolve("bad.xml"), "<mujoco><worldbody><nonsense/></worldbody></mujoco>");
        var error = assertThrows(
                IllegalArgumentException.class,
                () -> new PhysicsWorld(Path.of(System.getProperty("physics.library")), bad));
        assertTrue(error.getMessage().contains("nonsense"), error.getMessage());
    }

    @Test
    void motorTorqueSpinsTheMechanismAndItsSensors() {
        FakeMotor motor = new FakeMotor();
        assertTrue(world.connectMotor("Wheel", motor));
        motor.torque = 0.1;
        simulate(1.0);

        double acceleration = motor.torque / WHEEL_INERTIA;
        assertEquals(acceleration, motor.velocity, 0.05, "speed = acceleration x time");
        assertEquals(acceleration / 2.0, motor.position, 0.05, "angle = 1/2 acceleration x time^2");
        assertEquals(acceleration, motor.acceleration, 0.05);
        assertEquals(motor.velocity, world.getMotorVelocity("Wheel"), 1e-9);

        world.disconnectMotor("Wheel");
        simulate(0.5);
        assertEquals(acceleration, world.getMotorVelocity("Wheel"), 0.05, "should coast");
    }

    @Test
    void motorsMissingFromTheModelAreNotConnected() {
        assertFalse(world.connectMotor("Elevator", new FakeMotor()));
    }

    @Test
    void impulseChangesSpeedOnce() {
        world.applyMotorImpulse("Wheel", 0.1);
        simulate(0.1);
        assertEquals(0.1 / WHEEL_INERTIA, world.getMotorVelocity("Wheel"), 0.05);
        simulate(0.1);
        assertEquals(0.1 / WHEEL_INERTIA, world.getMotorVelocity("Wheel"), 0.05);
    }

    @Test
    void robotCanBeMovedWithoutTheGyroNoticing() {
        world.setRobotPose(new Pose2d(-3.0, 4.0, Rotation2d.fromDegrees(90.0)));
        Pose2d pose = world.getRobotPose().toPose2d();
        assertEquals(-3.0, pose.getX(), 1e-6);
        assertEquals(4.0, pose.getY(), 1e-6);
        assertEquals(90.0, pose.getRotation().getDegrees(), 1e-6);
        assertEquals(0.0, world.getGyro().getYaw().getDegrees(), 1e-6);
    }

    @Test
    void movedBodiesFlyEvenIfTheyWereAsleep() {
        simulate(3.0); // Long enough for everything to come to rest and go to sleep
        Pose3d start = new Pose3d(new Translation3d(0.0, -5.0, 1.0), Rotation3d.ZERO);
        world.setFreeBody("ball_0", start, new Translation3d(2.0, 0.0, 3.0));
        double time = 0.4;
        simulate(time);
        Translation3d end = world.getBodyPose("ball_0").getTranslation();
        assertEquals(2.0 * time, end.getX(), 0.02);
        assertEquals(1.0 + 3.0 * time - 0.5 * GRAVITY * time * time, end.getZ(), 0.02);
    }

    @Test
    void piecesAreTakenInShotAndScored() {
        GamePieces balls = new GamePieces(world, "ball", 0.075, 10);
        assertEquals(5, balls.getTotalCount());
        assertEquals(3, balls.getFieldPositions().length, "spares should not count as on the field");

        balls.preload(1);
        assertEquals(1, balls.getHeldCount());

        // An intake in front of the robot and a ball in it. This robot's origin is 0.1 m off the floor
        boolean[] running = {false};
        balls.addIntake(
                () -> new GamePieces.Box(new Translation3d(0.4, -0.4, -0.1), new Translation3d(0.7, 0.4, 0.3)),
                () -> running[0]);
        world.setFreeBody("ball_0", new Pose3d(new Translation3d(1.6, 2.0, 0.08), Rotation3d.ZERO), Translation3d.ZERO);
        simulate(0.1);
        assertEquals(1, balls.getHeldCount(), "the intake is off");
        running[0] = true;
        simulate(0.1);
        assertEquals(2, balls.getHeldCount());
        assertEquals(2, balls.getFieldPositions().length);
        running[0] = false;

        // A goal in the shot's path, which gives the ball back somewhere else
        balls.addGoal(
                "Goal",
                new GamePieces.Box(new Translation3d(2.0, 1.5, 0.0), new Translation3d(3.0, 2.5, 3.0)),
                new GamePieces.Launch(new Translation3d(0.0, -4.0, 0.5), Translation3d.ZERO),
                0.5);
        assertTrue(balls.launch(
                new GamePieces.Launch(new Translation3d(0.5, 0.0, 0.5), new Translation3d(5.0, 0.0, 3.0))));
        simulate(0.4);
        assertEquals(1, balls.getScore("Goal"));
        assertEquals(1, balls.getHeldCount());
        assertEquals(2, balls.getFieldPositions().length, "the scored ball is inside the goal");
        balls.preload(balls.getTotalCount());
        assertEquals(balls.getTotalCount() - 3, balls.getHeldCount(), "can't preload the ball inside the goal");
        simulate(0.5);
        assertEquals(3, balls.getFieldPositions().length, "the scored ball should have come back");

        assertTrue(balls.launch(new GamePieces.Launch(new Translation3d(0.6, 0.0, 0.2), Translation3d.ZERO)));
        assertTrue(balls.launch(new GamePieces.Launch(new Translation3d(0.6, 0.5, 0.2), Translation3d.ZERO)));
        assertFalse(
                balls.launch(new GamePieces.Launch(Translation3d.ZERO, Translation3d.ZERO)), "nothing left to launch");
    }

    @Test
    void heldPiecesMakeTheRobotHeavier() {
        GamePieces balls = new GamePieces(world, "ball", 0.075, 10);
        double empty = speedAfterPush();
        balls.preload(1);
        double carrying = speedAfterPush();
        assertEquals(51.0 / 51.2, carrying / empty, 0.0005, "speed = force x time / mass");
        balls.launch(new GamePieces.Launch(new Translation3d(2.0, 0.0, 0.0), Translation3d.ZERO));
        assertEquals(empty, speedAfterPush(), 1e-4);
    }

    /** Pushes the robot forward for a moment while it is in the air. */
    private double speedAfterPush() {
        world.setFreeBody("robot", new Pose3d(new Translation3d(0.0, 0.0, 3.0), Rotation3d.ZERO), Translation3d.ZERO);
        world.applyMotorImpulse("Push", 10.0);
        simulate(0.1);
        return world.getRobotVelocity().getX();
    }

    @Test
    void launchesIncludeTheRobotsOwnMotion() {
        GamePieces balls = new GamePieces(world, "ball", 0.075, 10);
        balls.preload(1);
        // Facing +y and moving toward +x
        Rotation3d facing = new Rotation3d(0.0, 0.0, Math.PI / 2.0);
        world.setFreeBody("robot", new Pose3d(new Translation3d(0.0, 0.0, 2.0), facing), new Translation3d(1.0, 0, 0));
        simulate(world.getTimestep());
        balls.launch(new GamePieces.Launch(new Translation3d(0.8, 0.0, 0.0), new Translation3d(4.0, 0.0, 0.0)));
        Translation3d velocity = world.getFreeBodyVelocity("ball_spare_0");
        assertArrayEquals(new double[] {1.0, 4.0}, new double[] {velocity.getX(), velocity.getY()}, 0.02);
    }

    @Test
    void runsAtItsOwnPaceWhenTheRobotClockStandsStill() throws InterruptedException {
        // AdvantageKit's clock only moves once per robot loop
        RobotController.setTimeSource(() -> 0L);
        try {
            world.start();
            Thread.sleep(500);
            assertEquals(0.5, world.getTime(), 0.1);
        } finally {
            RobotController.setTimeSource(RobotController::getMonotonicTime);
        }
    }

    @Test
    void refusesToBeUsedAfterClosing() throws IOException {
        Path model = folder.resolve("world.xml");
        PhysicsWorld closed = new PhysicsWorld(Path.of(System.getProperty("physics.library")), model);
        closed.close();
        assertThrows(IllegalStateException.class, closed::getRobotPose);
    }
}
