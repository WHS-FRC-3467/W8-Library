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

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Distance;

/**
 * The APTarget class represents the goal end state of an Autopilot action.
 *
 * A target needs a reference Pose2d, but can optionally have a specified entry angle and rotation
 * radius.
 *
 * A target may also specify an end velocity or end velocity.
 */
public class APTarget {
    protected Pose2d m_reference;
    protected Optional<Rotation2d> m_entryAngle;
    protected double m_velocity;
    protected Optional<Distance> m_rotationRadius;

    /**
     * Creates a new Autopilot target with the given target pose, no entry angle, and no end velocity.
     *
     * @param pose The reference pose for this target.
     */
    public APTarget(Pose2d pose) {
        m_reference = pose;
        m_velocity = 0;
        m_entryAngle = Optional.empty();
        m_rotationRadius = Optional.empty();
    }

    /**
     * Returns a copy of this target with the given reference Pose2d.
     *
     * @param reference The reference Pose2d for this target.
     */
    public APTarget withReference(Pose2d reference) {
        APTarget target = this.clone();
        target.m_reference = reference;
        return target;
    }

    /**
     * Returns a copy of this target with the given entry angle.
     *
     * @param entryAngle The entry angle for the new target.
     */
    public APTarget withEntryAngle(Rotation2d entryAngle) {
        APTarget target = this.clone();
        target.m_entryAngle = Optional.of(entryAngle);
        return target;
    }

    /**
     * Returns a copy of this target with the given end velocity. Note that if the robot does not
     * reach this velocity, no issues will be thrown. Autopilot will only try to reach this target,
     * but it will not be affected by whether it does.
     *
     * @param velocity The desired end velocity when the robot approaches the target
     */
    public APTarget withVelocity(double velocity) {
        APTarget target = this.clone();
        target.m_velocity = velocity;
        return target;
    }

    /**
     * Returns a copy of this target with the given rotation radius.
     *
     * <p> Rotation radius is the distance from the target pose that rotation goals are respected.
     *
     * <p> By default, rotation goals are always respected. Adjusting this radius prevents Autopilot from reorienting
     * the robot until the robot is within the specified radius of the target.
     *
     * @param radius The rotation radius for the new target
     */
    public APTarget withRotationRadius(Distance radius) {
        APTarget copy = this.clone();
        copy.m_rotationRadius = Optional.of(radius);
        return copy;
    }

    /**
     * Returns this target's reference Pose2d.
     */
    public Pose2d getReference() {
        return m_reference;
    }

    /**
     * Returns this target's desired entry angle.
     */
    public Optional<Rotation2d> getEntryAngle() {
        return m_entryAngle;
    }

    /**
     * Returns this target's end velocity.
     */
    public double getVelocity() {
        return m_velocity;
    }

    /**
     * Returns this target's rotation radius.
     */
    public Optional<Distance> getRotationRadius() {
        return m_rotationRadius;
    }

    /**
     * Creates a copy of this APTarget.
     */
    @Override
    public APTarget clone() {
        APTarget target = new APTarget(m_reference);
        target.m_velocity = m_velocity;
        target.m_entryAngle = m_entryAngle;
        target.m_rotationRadius = m_rotationRadius;
        return target;
    }

    /**
     * Retuns a copy of this target, without the entry angle set.
     *
     * <p> This is useful if trying to make two different targets with and without entry angle set.
     */
    public APTarget withoutEntryAngle() {
        APTarget target = new APTarget(m_reference);
        target.m_velocity = m_velocity;
        target.m_rotationRadius = m_rotationRadius;
        return target;
    }
}
