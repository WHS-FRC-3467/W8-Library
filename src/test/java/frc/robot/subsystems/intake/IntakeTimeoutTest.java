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

package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.lib.actuators.linear.LinearActuator;
import frc.lib.io.motor.MotorIO;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.measure.Current;

/** Checks that an intake that can't move doesn't hang its commands. */
class IntakeTimeoutTest {
    private boolean rollerRan = false;

    @Test
    void extendingGivesUpWhenJammed() throws InterruptedException {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        // This motor does nothing, so the intake stays retracted
        LinearActuator<TalonFXConfiguration> linear =
                new LinearActuator<>("JammedLinear", IntakeLinearConstants.CHARACTERISTICS, new MotorIO<>() {}) {};
        linear.withRadius(IntakeLinearConstants.DRUM_RADIUS);
        FlywheelActuator<TalonFXConfiguration> roller = new FlywheelActuator<>("TestRoller", new MotorIO<>() {
            @Override
            public void runCurrent(Current current) {
                rollerRan = true;
            }
        }) {};
        IntakeSuperstructure intake = new IntakeSuperstructure(linear, roller);

        Scheduler scheduler = Scheduler.getDefault();
        Command command = intake.intake();
        scheduler.schedule(command);

        double timeout = IntakeLinearConstants.MOVE_TIMEOUT.in(Seconds);
        long start = System.nanoTime();
        double elapsed = 0.0;
        while (elapsed < timeout + 1.0 && scheduler.isScheduledOrRunning(command)) {
            scheduler.run();
            Thread.sleep(20);
            elapsed = (System.nanoTime() - start) / 1e9;
        }

        assertFalse(scheduler.isScheduledOrRunning(command), "command never gave up");
        assertTrue(elapsed > timeout - 0.2, "command gave up too early, after " + elapsed + " s");
        assertFalse(rollerRan, "roller ran while the intake was inside the robot");
        intake.close();
    }
}
