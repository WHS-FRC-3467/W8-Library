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

public class B implements Auto {

    public static final Pose2d SHOOT = new Pose2d(-5.0, 1.0, new Rotation2d(Radians.of(-0.68187)));

    public void create(AutoFactory a, AutoCtx ctx) {
        a.flip();

        a.addPose(AutoConstants.TRENCH_START).register();
        a.beginLoop();
        a.addPose(AutoConstants.TRENCH_END).register();

        //  a.addCommand(ctx.intake().intake());
        a.addPose(new Pose2d(-0.5, 2.6, new Rotation2d(Radians.of(1.1938875659029065))))
                .register();

        a.addPose(new Pose2d(-0.45, 2.0, new Rotation2d(Radians.of(1.5430540465803682))))
                .register();
        a.addPose(new Pose2d(-1.0, 0.5, AutoConstants.DEG_0)).register();
        a.addPose(AutoConstants.BUMP_START).register();
        //   a.addCommand(ctx.intake().retractIntake());
        a.addPose(AutoConstants.BUMP_END).register();
        a.addPose(AutoConstants.SHOOT).register();
        a.addPose(AutoConstants.TRENCH_START).register();
        // insert very cool shoot command here because
        // i will not be porting basically the entire robot code in perry to commands v3
    }
}
