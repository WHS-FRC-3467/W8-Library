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
package frc.robot.commands.autos;

import static org.wpilib.units.Units.Radians;

import frc.lib.util.AutoFactory;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class Example implements Auto {

    private static final Pose2d TRENCH_START = new Pose2d(-3.8, 3.4, Rotation2d.ZERO);
    private static final Translation2d MID_PASS = new Translation2d(0.5, 3.3);

    @Override
    public void create(AutoFactory a, AutoCtx ctx) {
        a.addPose(TRENCH_START);
        // example if we had working subsystems
        // a.addDelayedCommand(Seconds.of(1.0), ctx.intake().extend());
        a.addPose(new Pose2d(MID_PASS, Rotation2d.CCW_90DEG), config -> {
            config.angularTolerance = Radians.of(6.0);
        });
        a.makeEgocentric();
    }
}
