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

import org.wpilib.math.geometry.Rotation2d;

/** What a gyro in a {@link PhysicsWorld} reads, and what is wrong with it. {@link Faults} breaks it. */
public final class SimulatedGyro {
    private final PhysicsWorld world;
    private boolean unplugged = false;
    private double startedAt = Double.NEGATIVE_INFINITY; // In simulated time, like the other times
    private Rotation2d zero = Rotation2d.ZERO; // The robot's heading where this reads 0
    private int reboots = 0;
    private double driftRadPerSec = 0.0;
    private double driftStart = 0.0;

    SimulatedGyro(PhysicsWorld world) {
        this.world = world;
    }

    /** Returns whether the gyro answers. */
    public synchronized boolean isConnected() {
        return !unplugged && world.getTime() >= startedAt;
    }

    /** Returns how far the robot has turned by itself, not counting when it was picked up. */
    public synchronized Rotation2d getYaw() {
        Rotation2d yaw = world.getTurnedYaw().minus(zero);
        return driftRadPerSec == 0.0 ? yaw : yaw.plus(new Rotation2d(driftRadPerSec * (world.getTime() - driftStart)));
    }

    /** Returns how fast the gyro thinks the robot turns, in radians per second. */
    public synchronized double getYawVelocity() {
        return world.getRobotAngularVelocity().getZ() + driftRadPerSec;
    }

    /** Returns how many times the gyro has lost power. */
    public synchronized int getReboots() {
        return reboots;
    }

    synchronized void setUnplugged(boolean unplugged) {
        this.unplugged = unplugged;
    }

    /** Makes the gyro lose power for a while. Then it counts from zero. */
    synchronized void reboot(double seconds) {
        startedAt = world.getTime() + seconds;
        zero = world.getTurnedYaw();
        reboots++;
    }

    /** Makes the heading more wrong from now on. 0 makes it right again, including the past error. */
    synchronized void setDrift(double radiansPerSecond) {
        driftRadPerSec = radiansPerSecond;
        driftStart = world.getTime();
    }
}
