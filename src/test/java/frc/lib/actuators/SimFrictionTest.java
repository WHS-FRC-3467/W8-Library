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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class SimFrictionTest {
    private static final double DT = 0.02;

    /** A voltage-driven mechanism with back-EMF damping, stepped with explicit Euler. */
    private static final class FakePlant implements SimFriction.Plant {
        // Acceleration per volt and back-EMF damping, roughly a lightly loaded steer
        private static final double ACCELERATION_PER_VOLT = 50.0;
        private static final double DAMPING = 5.0;

        double position;
        double velocity;
        double load;
        double input = Double.NaN;
        int updates;

        @Override
        public double velocity() {
            return velocity;
        }

        @Override
        public double loadVolts() {
            return load;
        }

        @Override
        public void setInputVolts(double volts) {
            input = volts;
        }

        @Override
        public void update(double dtSeconds) {
            double acceleration = ACCELERATION_PER_VOLT * (input + load) - DAMPING * velocity;
            velocity += acceleration * dtSeconds;
            position += velocity * dtSeconds;
            updates++;
        }

        @Override
        public void stop() {
            velocity = 0.0;
        }
    }

    @Test
    void noFrictionPassesTheAppliedVoltageThrough() {
        FakePlant plant = new FakePlant();
        SimFriction.NONE.step(plant, 0.0, DT);
        assertEquals(0.0, plant.input);
        assertEquals(1, plant.updates);

        SimFriction.NONE.step(plant, 3.0, DT);
        assertEquals(3.0, plant.input);
    }

    @Test
    void stoppedMechanismHoldsAgainstDriveWithinBreakaway() {
        FakePlant plant = new FakePlant();
        SimFriction friction = SimFriction.of(0.3, 0.2, 0.0);

        for (int i = 0; i < 50; i++) {
            friction.step(plant, -0.3, DT);
        }
        assertEquals(0, plant.updates);
        assertEquals(0.0, plant.velocity);
        assertEquals(0.0, plant.position);
        assertEquals(0.0, plant.input, 1e-12, "a held mechanism's input should balance its load");
    }

    @Test
    void mechanismBreaksAwayWithKineticFrictionOpposingTheDrive() {
        FakePlant plant = new FakePlant();
        SimFriction friction = SimFriction.of(0.3, 0.2, 0.0);

        friction.step(plant, -1.0, DT);
        assertEquals(-0.8, plant.input, 1e-12);
        assertTrue(plant.velocity < 0.0);
    }

    @Test
    void viscousFrictionGrowsWithSpeed() {
        SimFriction friction = SimFriction.of(0.2, 0.2, 0.1);
        assertEquals(0.2, friction.kineticVolts(0.0), 1e-12);
        assertEquals(0.7, friction.kineticVolts(-5.0), 1e-12);
    }

    @Test
    void coastingMechanismStopsAndStaysStoppedWithoutChatter() {
        FakePlant plant = new FakePlant();
        plant.velocity = 10.0;
        SimFriction friction = SimFriction.coulomb(0.5);

        int step = 0;
        while (plant.velocity != 0.0) {
            friction.step(plant, 0.0, DT);
            assertTrue(plant.velocity >= 0.0, "friction reversed the mechanism");
            assertTrue(++step < 500, "mechanism never stopped");
        }

        double stoppedAt = plant.position;
        int updates = plant.updates;
        for (int i = 0; i < 50; i++) {
            friction.step(plant, 0.0, DT);
        }
        assertEquals(0.0, plant.velocity);
        assertEquals(stoppedAt, plant.position);
        assertEquals(updates, plant.updates);
    }

    @Test
    void motorCanReverseAMovingMechanismThroughFriction() {
        FakePlant plant = new FakePlant();
        plant.velocity = 0.5;
        SimFriction friction = SimFriction.coulomb(0.2);

        for (int i = 0; i < 20; i++) {
            friction.step(plant, -2.0, DT);
        }
        assertTrue(plant.velocity < 0.0, "drive beyond breakaway should reverse the mechanism");
    }

    @Test
    void loadBeyondBreakawayMovesAStoppedMechanism() {
        FakePlant plant = new FakePlant();
        plant.load = -1.0;
        SimFriction friction = SimFriction.coulomb(0.5);

        friction.step(plant, 0.0, DT);
        assertEquals(1, plant.updates);
        assertTrue(plant.velocity < 0.0);
    }

    @Test
    void loadWithinBreakawayIsHeld() {
        FakePlant plant = new FakePlant();
        plant.load = -0.4;
        SimFriction friction = SimFriction.coulomb(0.5);

        friction.step(plant, 0.0, DT);
        assertEquals(0, plant.updates);
        assertEquals(0.0, plant.velocity);
        assertEquals(0.4, plant.input, 1e-12, "a held mechanism's input should balance its load");
    }

    @Test
    void rejectsInvalidParameters() {
        assertThrows(IllegalArgumentException.class, () -> SimFriction.of(0.1, 0.2, 0.0));
        assertThrows(IllegalArgumentException.class, () -> SimFriction.of(0.2, -0.1, 0.0));
        assertThrows(IllegalArgumentException.class, () -> SimFriction.of(0.2, 0.1, Double.NaN));
    }
}
