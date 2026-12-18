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

package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.simulation.DriverStationSim;

/** Runs the drive's actuator-based modules against the simulated motors. */
class DriveSimTest {
    private static final long LOOP_PERIOD_MS = 20;

    private static final Scheduler scheduler = Scheduler.getDefault();

    private static Drive drive;

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        drive = DriveConstants.get();
    }

    @AfterAll
    static void tearDown() {
        scheduler.cancelAll();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        drive.close();
    }

    /** Commands the velocity every loop for the given time, in real time (the sims follow the clock). */
    private static void drive(ChassisVelocities velocities, int loops) throws InterruptedException {
        for (int i = 0; i < loops; i++) {
            drive.runVelocity(velocities);
            scheduler.run();
            Thread.sleep(LOOP_PERIOD_MS);
        }
    }

    @Test
    void wheelsReachCommandedSpeedAndSteerFollowsTheSetpoint() throws InterruptedException {
        // Straight ahead: every wheel should settle near the commanded speed, pointing forward.
        drive(new ChassisVelocities(1.5, 0.0, 0.0), 100);
        assertEquals(1.5, drive.getChassisVelocities().vx, 0.3, "chassis never reached the commanded speed");
        for (SwerveModulePosition position : drive.getModulePositions()) {
            assertEquals(0.0, position.angle.getDegrees(), 10.0, "module not pointing forward");
            assertTrue(position.distance > 0.5, "wheel never moved");
        }

        // Diagonal: the steer motors (position control) should turn every module to 60 degrees.
        // (Not 90: that is the optimizer's flip boundary, where it may pick -90 and reverse.)
        drive(new ChassisVelocities(0.75, 1.3, 0.0), 150);
        for (SwerveModulePosition position : drive.getModulePositions()) {
            assertEquals(60.0, position.angle.getDegrees(), 10.0, "module not pointing diagonally");
        }
    }
}
