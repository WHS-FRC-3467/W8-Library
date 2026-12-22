/*
 * Copyright 2025 Nolan Barker
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation
 * files (the “Software”), to deal in the Software without
 * restriction, including without limitation the rights to use,
 * copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following
 * conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
 * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
 * WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * SOURCE: https://github.com/therekrab/autopilot/tree/main
 *
 * Modifications to this code are licensed under:
 *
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

package frc.lib.util.autopilot;

/**
 * A class that holds constraint information for an Autopilot action.
 *
 * Constraints are max velocity, acceleration, and jerk.
 */
public class APConstraints {
    protected double velocity;
    protected double acceleration;
    protected double jerk;

    // These values represent the "cutoff" parameters that Autopilot uses to determine what should be
    // happening during the end behavior of a path. These are always the same for a constant
    // constraint, so to save the most computational time, they're precomputed with the constraint,
    // rather than each time Autopilot.calculate is called.

    /** Cutoff distance */
    protected final double x0;
    /** Velocity at cutoff distance */
    protected final double v0;

    /**
     * Creates a blank APConstraints object.
     * <p>
     * A blank APConstraints will not limit velocity, acceleration, or jerk.
     */
    public APConstraints() {
        this(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
    }

    /**
     * Creates a new APConstraints object with a given max velocity, acceleration, and jerk.
     *
     * @param velocity The maximum velocity that Autopilot will demand, in m/s
     * @param acceleration The maximum acceleration that Autopilot action will use to correct initial
     *        velocities, in m/s^2
     * @param jerk The maximum jerk that Autopilot will use to decelerate at the end of an action, in
     *        m/s^3
     */
    public APConstraints(double velocity, double acceleration, double jerk) {
        this.velocity = velocity;
        this.acceleration = acceleration;
        this.jerk = jerk;

        if (Double.isInfinite(jerk)) {
            // Unlimited jerk: no jerk-limited end phase. Computing this directly gives 0 * inf = NaN.
            x0 = 0.0;
            v0 = 0.0;
        } else {
            x0 = Math.pow(acceleration, 3.0) / (18.0 * jerk * jerk);
            v0 = jerkConstrainedVelocity(x0);
        }
    }

    /**
     * Create a new APConstraints object with a given max acceleration and jerk.
     * <p>
     * This constructor defaults the velocity to unlimited.
     *
     * @param acceleration The maximum acceleration that Autopilot action will use to correct initial
     *        velocities, in m/s^2
     * @param jerk The maximum jerk that Autopilot will use to decelerate at the end of an action, in
     *        m/s^3
     *
     */
    public APConstraints(double acceleration, double jerk) {
        this(Double.POSITIVE_INFINITY, acceleration, jerk);
    }

    /**
     * Copies this APConstraints object, changes the copy's max velocity, and returns the copy. This
     * affects the maximum velocity that Autopilot can demand.
     *
     * @param newVelocity The maximum velocity that Autopilot will demand, in m/s
     */
    public APConstraints withVelocity(double newVelocity) {
        return new APConstraints(newVelocity, this.acceleration, this.jerk);
    }

    /**
     * Copies this APConstraint object, changes the copy's acceleration, and returns the copy. This
     * affects the maximum acceleration that Autopilot will use to correct initial velocities.
     *
     * <p>
     * Autopilot's acceleration is used at the beginning and end of an action
     *
     * @param newAcceleration The maximum acceleration that Autopilot will use to start a path, in
     *        m/s^2
     */
    public APConstraints withAcceleration(double newAcceleration) {
        return new APConstraints(this.velocity, newAcceleration, this.jerk);
    }

    /**
     * Copies this APConstraint object, changes the copy's max jerk, and returns the copy. Higher
     * values mean a faster deceleration.
     *
     * Autopilot's jerk is used at the end of an action (not relevant to Autopilot's start behavior).
     *
     * @param newJerk The maximum jerk that Autopilot will use to decelerate at the end of an action,
     *        in m/s^3
     */
    public APConstraints withJerk(double newJerk) {
        return new APConstraints(this.velocity, this.acceleration, newJerk);
    }

    /**
     * Determines the maximum velocity required to travel the given distance and end at 0 m/s.
     *
     * @param dist The distance to travel, in meters
     */
    protected double calculateMaxVelocity(double dist) {
        if (dist > x0) {
            return accelerationConstrainedVelocity(dist);
        }
        return jerkConstrainedVelocity(dist);
    }

    private double accelerationConstrainedVelocity(double dist) {
        return Math.sqrt(v0 * v0 + 2.0 * acceleration * (dist - x0));
    }

    private double jerkConstrainedVelocity(double dist) {
        return Math.pow((4.5 * Math.pow(dist, 2.0)) * jerk, 1.0 / 3.0);
    }
}
