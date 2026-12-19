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

/**
 * Friction for a simulated mechanism, expressed in motor volts.
 *
 * <p>WPILib's mechanism sims are driven by voltage, and for a DC motor a friction torque maps
 * linearly onto the voltage that would produce it (V = τ·R / (Kt·G)). So friction is applied by
 * adjusting the voltage fed to the sim, which keeps the sim's own physics untouched. Velocities
 * are in the mechanism's own units: rad/s for rotary and flywheel mechanisms, m/s for linear
 * ones.
 *
 * <p>Two things a plain ODE step cannot do are handled in {@link #step}:
 *
 * <ul>
 *   <li>Static friction is a constraint, not a function of the state: a stopped mechanism stays
 *       stopped while the net drive on it is within the breakaway voltage.
 *   <li>The sim holds its input for a whole step, so friction computed at the start of a step
 *       would keep pushing after the mechanism stops mid-step and reverse it. Friction can only
 *       stop motion, so a reversal the net drive cannot account for is clamped to a stop.
 * </ul>
 */
public interface SimFriction {
    /** No friction: {@link #step} passes the applied voltage straight through. */
    SimFriction NONE = of(0.0, 0.0, 0.0);

    /**
     * Returns the largest net drive, in volts, that static friction holds a stopped mechanism
     * against.
     *
     * @return the breakaway voltage, zero or more
     */
    double breakawayVolts();

    /**
     * Returns the friction opposing a moving mechanism, in volts.
     *
     * @param velocity the mechanism velocity
     * @return the friction magnitude, zero or more
     */
    double kineticVolts(double velocity);

    /**
     * Creates the standard friction model: static (stiction), Coulomb and viscous friction.
     *
     * @param staticVolts the breakaway voltage of a stopped mechanism; at least {@code
     *     coulombVolts}
     * @param coulombVolts the constant friction of a moving mechanism, as kS in a feedforward
     * @param viscousVoltsPerVelocity the friction that grows with speed, in volts per unit of
     *     mechanism velocity
     * @return the friction model
     */
    static SimFriction of(double staticVolts, double coulombVolts, double viscousVoltsPerVelocity) {
        requireNonNegative("staticVolts", staticVolts);
        requireNonNegative("coulombVolts", coulombVolts);
        requireNonNegative("viscousVoltsPerVelocity", viscousVoltsPerVelocity);
        if (staticVolts < coulombVolts) {
            throw new IllegalArgumentException("staticVolts must be at least coulombVolts.");
        }

        return new SimFriction() {
            @Override
            public double breakawayVolts() {
                return staticVolts;
            }

            @Override
            public double kineticVolts(double velocity) {
                return coulombVolts + viscousVoltsPerVelocity * Math.abs(velocity);
            }
        };
    }

    /**
     * Creates a Coulomb friction model whose breakaway voltage equals its moving friction.
     *
     * @param volts the friction, as kS in a feedforward
     * @return the friction model
     */
    static SimFriction coulomb(double volts) {
        return of(volts, volts, 0.0);
    }

    private static void requireNonNegative(String name, double value) {
        if (!Double.isFinite(value) || value < 0.0) {
            throw new IllegalArgumentException(name + " must be finite and not negative.");
        }
    }

    /** The mechanism sim being stepped, seen through the few operations friction needs. */
    interface Plant {
        /**
         * Returns the mechanism velocity.
         *
         * @return the velocity
         */
        double velocity();

        /**
         * Returns the loads on the mechanism other than the motor and friction, such as gravity,
         * as the motor voltage that would produce the same acceleration. Positive pushes toward
         * positive velocity.
         *
         * @return the load, in volts
         */
        default double loadVolts() {
            return 0.0;
        }

        /**
         * Sets the voltage the sim integrates over the next update, without clamping it.
         *
         * @param volts the input voltage
         */
        void setInputVolts(double volts);

        /**
         * Advances the sim.
         *
         * @param dtSeconds the step length
         */
        void update(double dtSeconds);

        /** Sets the mechanism velocity to exactly zero, keeping its position. */
        void stop();
    }

    /**
     * Advances {@code plant} by one step with this friction applied.
     *
     * @param plant the mechanism sim
     * @param appliedVolts the voltage the motors apply, already limited to the supply
     * @param dtSeconds the step length
     */
    default void step(Plant plant, double appliedVolts, double dtSeconds) {
        double breakaway = breakawayVolts();
        double velocityBefore = plant.velocity();
        double netVolts = appliedVolts + plant.loadVolts();

        // A stopped mechanism has no back-EMF, so the applied voltage is all the motors push with.
        if (breakaway > 0.0 && velocityBefore == 0.0 && Math.abs(netVolts) <= breakaway) {
            // Friction cancels the net drive. Leave the sim with the input that balances its load,
            // so anything it derives from its input (acceleration, torque) reads zero.
            plant.setInputVolts(-plant.loadVolts());
            return;
        }

        // Friction opposes the motion, or for a mechanism breaking away, the drive moving it
        double direction = velocityBefore != 0.0 ? Math.signum(velocityBefore) : Math.signum(netVolts);
        plant.setInputVolts(appliedVolts - direction * kineticVolts(velocityBefore));
        plant.update(dtSeconds);

        if (breakaway > 0.0
                && velocityBefore != 0.0
                && Math.signum(plant.velocity()) != Math.signum(velocityBefore)
                && Math.abs(appliedVolts + plant.loadVolts()) <= breakaway) {
            plant.stop();
        }
    }
}
