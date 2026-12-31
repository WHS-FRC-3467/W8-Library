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
package frc.lib.actuators;

import static frc.lib.actuators.MotorSimCalcs.frictionInputVolts;
import static frc.lib.actuators.MotorSimCalcs.frictionStops;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class MotorSimCalcsFrictionTest {
    private static final double EPSILON = 1e-12;

    @Test
    void noFrictionPassesVoltageThrough() {
        assertEquals(3.0, frictionInputVolts(3.0, 0.0, 0.0, 0.0), EPSILON);
        assertEquals(-2.0, frictionInputVolts(-2.0, 0.0, 5.0, 0.0), EPSILON);
    }

    @Test
    void stoppedMechanismHoldsWithinFriction() {
        assertEquals(0.0, frictionInputVolts(0.4, 0.0, 0.0, 0.5), EPSILON);
    }

    @Test
    void stoppedMechanismHoldsAgainstLoadWithinFriction() {
        // The input cancels the load the sim applies itself
        assertEquals(0.4, frictionInputVolts(0.0, -0.4, 0.0, 0.5), EPSILON);
    }

    @Test
    void breakawayIsOpposedByFriction() {
        assertEquals(0.5, frictionInputVolts(1.0, 0.0, 0.0, 0.5), EPSILON);
        assertEquals(-0.5, frictionInputVolts(-1.0, 0.0, 0.0, 0.5), EPSILON);
    }

    @Test
    void loadBeyondFrictionStartsMotionAgainstFriction() {
        // A load of -0.8 V overcomes 0.5 V of friction; friction opposes the resulting downward motion
        assertEquals(0.5, frictionInputVolts(0.0, -0.8, 0.0, 0.5), EPSILON);
    }

    @Test
    void movingMechanismIsOpposedByFrictionWhateverTheDrive() {
        assertEquals(-0.5, frictionInputVolts(0.0, 0.0, 2.0, 0.5), EPSILON);
        assertEquals(1.5, frictionInputVolts(1.0, 0.0, -2.0, 0.5), EPSILON);
    }

    @Test
    void frictionReversalStops() {
        assertTrue(frictionStops(0.1, -0.05, 0.0, 0.0, 0.5));
        assertTrue(frictionStops(0.1, 0.0, 0.0, 0.0, 0.5));
    }

    @Test
    void driveReversalDoesNotStop() {
        assertFalse(frictionStops(0.1, -0.05, -1.0, 0.0, 0.5));
    }

    @Test
    void loadReversalBeyondFrictionDoesNotStop() {
        assertFalse(frictionStops(0.1, -0.05, 0.0, -0.8, 0.5));
    }

    @Test
    void noReversalDoesNotStop() {
        assertFalse(frictionStops(0.1, 0.05, 0.0, 0.0, 0.5));
        assertFalse(frictionStops(0.0, 0.0, 0.0, 0.0, 0.5));
    }

    @Test
    void coastingMechanismComesToRestWithoutChatter() {
        // Euler-integrated mechanism: acceleration = 50 * input volts
        double frictionVolts = 0.2;
        double velocity = 3.0;
        for (int i = 0; i < 100; i++) {
            double before = velocity;
            velocity += 50.0 * frictionInputVolts(0.0, 0.0, before, frictionVolts) * 0.02;
            if (frictionStops(before, velocity, 0.0, 0.0, frictionVolts)) {
                velocity = 0.0;
            }
        }
        assertEquals(0.0, velocity, 0.0);
    }

    @Test
    void invalidFrictionVoltsAreRejected() {
        assertThrows(IllegalArgumentException.class, () -> MotorSimCalcs.requireValidFrictionVolts(-0.1));
        assertThrows(IllegalArgumentException.class, () -> MotorSimCalcs.requireValidFrictionVolts(Double.NaN));
        assertEquals(0.2, MotorSimCalcs.requireValidFrictionVolts(0.2), EPSILON);
    }
}
