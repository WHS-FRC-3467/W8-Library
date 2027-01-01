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

package frc.lib.io.gyro;

import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import frc.lib.physics.PhysicsWorld;
import frc.lib.physics.SimulatedGyro;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.Timer;

/** A gyro that reads the motion of the robot in a {@link PhysicsWorld}, including pitch and roll. */
public class GyroIOPhysicsSim implements GyroIO {
    private static final double GRAVITY = 9.80665;

    private final PhysicsWorld world;
    private final SimulatedGyro gyro;
    private Translation3d lastVelocity;
    private double lastTime;

    /**
     * @param world the world the robot is in
     * @param gyro one of the robot's gyros in that world
     */
    public GyroIOPhysicsSim(PhysicsWorld world, SimulatedGyro gyro) {
        this.world = world;
        this.gyro = gyro;
        lastVelocity = world.getRobotVelocity();
        lastTime = world.getTime();
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = gyro.isConnected();
        if (!inputs.connected) {
            // Like a real one, which keeps the last values that it got
            inputs.odometryYawTimestamps = new double[0];
            inputs.odometryYawPositions = new Rotation2d[0];
            return;
        }
        Pose3d pose = world.getRobotPose();
        Translation3d velocity = world.getRobotVelocity();
        double time = world.getTime();

        inputs.yawPosition = gyro.getYaw();
        inputs.pitchPosition = new Rotation2d(pose.getRotation().getY());
        inputs.rollPosition = new Rotation2d(pose.getRotation().getX());
        inputs.yawVelocityRadPerSec = gyro.getYawVelocity();
        inputs.odometryYawTimestamps = new double[] {Timer.getTimestamp()};
        inputs.odometryYawPositions = new Rotation2d[] {inputs.yawPosition};

        if (time > lastTime) {
            // Like a real accelerometer, this also feels gravity whenever the robot is tilted
            Translation3d acceleration = velocity.minus(lastVelocity)
                    .div(time - lastTime)
                    .plus(new Translation3d(0.0, 0.0, GRAVITY))
                    .rotateBy(pose.getRotation().inverse());
            inputs.xAcceleration = MetersPerSecondPerSecond.of(acceleration.getX());
            inputs.yAcceleration = MetersPerSecondPerSecond.of(acceleration.getY());
            lastVelocity = velocity;
            lastTime = time;
        }
    }
}
