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

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Breaks parts of the simulated robot on purpose, to see how the robot code copes. The robot code is
 * not told: it can only notice what its sensors show it, as on a real robot.
 *
 * <p>Works at any time while the simulation runs, and several things can be broken at once. {@link
 * #clear} repairs everything.
 */
public final class Faults {
    /** More than the motor of any roller can overcome. */
    private static final double JAMMED_NEWTON_METERS = 50.0;

    private final PhysicsWorld world;
    private final Battery battery;
    private final List<Runnable> repairs = new ArrayList<>();
    private final Random random = new Random(3467); // Fixed seed, so runs can be repeated

    /**
     * Creates this with nothing broken.
     *
     * @param world the world the robot is in
     * @param battery the robot's battery
     */
    public Faults(PhysicsWorld world, Battery battery) {
        this.world = world;
        this.battery = battery;
    }

    /** Changes when random faults happen. The same seed gives the same times. */
    public synchronized void setRandomSeed(long seed) {
        random.setSeed(seed);
        random.nextGaussian(); // The first number hardly depends on the seed
    }

    /** Repairs everything. */
    public synchronized void clear() {
        // Newest first, in case the same part was broken twice
        repairs.reversed().forEach(Runnable::run);
        repairs.clear();
    }

    /**
     * Makes a motor produce no torque, so that its mechanism turns freely, as if its gear came loose from
     * its shaft. The motor controller stays connected, and still measures how the mechanism moves.
     *
     * @param motor the motor's name in the model
     */
    public synchronized void killMotor(String motor) {
        world.setMotorDead(motor, true);
        repairs.add(() -> world.setMotorDead(motor, false));
    }

    /**
     * Makes a mechanism hard to move, as if it is bent or full of dirt.
     *
     * @param motor name of the mechanism's motor in the model
     * @param factor how many times as much friction as normal
     */
    public synchronized void addFriction(String motor, double factor) {
        double normal = world.getMotorFriction(motor);
        world.setMotorFriction(motor, normal * factor);
        repairs.add(() -> world.setMotorFriction(motor, normal));
    }

    /**
     * Stops a mechanism for a moment, now and then, while its motor turns it. For example a roller that something gets
     * stuck in.
     *
     * @param motor name of the mechanism's motor in the model
     * @param perMinute how often, on average, for each minute that it turns
     * @param seconds how long it stops. Each time, one of these is picked at random
     * @param turningRadPerSec it counts as turning when it is faster than this
     */
    public synchronized void jamSometimes(String motor, double perMinute, double[] seconds, double turningRadPerSec) {
        double normal = world.getMotorFriction(motor);
        double chancePerStep = perMinute / 60.0 * world.getTimestep();
        AtomicBoolean broken = new AtomicBoolean(true);
        double[] jammedUntil = {0.0}; // An array, because the code below can't change a plain variable
        world.addStepListener(() -> {
            if (!broken.get()) {
                return;
            }
            double time = world.getTime();
            if (jammedUntil[0] > 0.0) {
                if (time >= jammedUntil[0]) {
                    world.setMotorFriction(motor, normal);
                    jammedUntil[0] = 0.0;
                }
            } else if (Math.abs(world.getMotorVelocity(motor)) > turningRadPerSec
                    && random.nextDouble() < chancePerStep) {
                world.setMotorFriction(motor, JAMMED_NEWTON_METERS);
                jammedUntil[0] = time + seconds[random.nextInt(seconds.length)];
            }
        });
        repairs.add(() -> {
            broken.set(false);
            world.setMotorFriction(motor, normal);
        });
    }

    /**
     * Makes a wheel slip easily, as if its tread is worn off.
     *
     * @param driveMotor name of the motor that turns the wheel, in the model
     * @param factor how much of its grip is left, from 0 to 1
     */
    public synchronized void loseGrip(String driveMotor, double factor) {
        double normal = world.getWheelGrip(driveMotor);
        world.setWheelGrip(driveMotor, normal * factor);
        repairs.add(() -> world.setWheelGrip(driveMotor, normal));
    }

    /**
     * Swaps in a bad battery. Repairing puts the old one back, as full as it was.
     *
     * @param usedAmpHours how empty it is; {@link Battery} has a limit
     * @param extraOhms how much more its voltage drops per amp than a good one's
     */
    public synchronized void weakenBattery(double usedAmpHours, double extraOhms) {
        double usedBefore = battery.getUsedAmpHours();
        battery.setUsedAmpHours(usedAmpHours);
        battery.setExtraResistance(extraOhms);
        repairs.add(() -> {
            battery.setUsedAmpHours(usedBefore);
            battery.setExtraResistance(0.0);
        });
    }

    /** Makes the main gyro stop answering. */
    public synchronized void disconnectGyro() {
        disconnect(world.getGyro());
    }

    /** Makes both gyros stop answering. */
    public synchronized void disconnectAllGyros() {
        disconnect(world.getGyro());
        disconnect(world.getBackupGyro());
    }

    private void disconnect(SimulatedGyro gyro) {
        gyro.setUnplugged(true);
        repairs.add(() -> gyro.setUnplugged(false));
    }

    /**
     * Makes the main gyro lose power for a moment. When it's back, it counts from zero, and repairing doesn't change
     * that.
     *
     * @param seconds how long it takes until it answers again
     */
    public synchronized void rebootGyro(double seconds) {
        world.getGyro().reboot(seconds);
    }

    /**
     * Makes the main gyro think that the robot turns when it doesn't. Its error grows until this is repaired,
     * and then disappears.
     *
     * @param radiansPerSecond how quickly it drifts; positive is counterclockwise
     */
    public synchronized void driftGyro(double radiansPerSecond) {
        world.getGyro().setDrift(radiansPerSecond);
        repairs.add(() -> world.getGyro().setDrift(0.0));
    }
}
