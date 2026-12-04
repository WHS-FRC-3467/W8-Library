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

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.lib.util.AutoFactory;
import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.Auto.AutoCtx;
import frc.robot.subsystems.drive.DriveConstants;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Selectable;

public class AutoUtil {

    public static Command dtp(Pose2d p) {
        return Command.noRequirements(a -> {}).named("dtp");
    }

    public static void createAutos(
            List<Auto> autos, Selectable<AutoFactory> autoSelector, Field2d autoPreview, AutoCtx ctx) {

        for (Auto auto : autos) {
            String name = auto.getClass().getName();
            AutoFactory factory = new AutoFactory(
                    name.substring(name.lastIndexOf('.') + 1),
                    () -> new DriveToPose(ctx.drive()),
                    Meters.of(0.2),
                    Degrees.of(90.0),
                    DriveConstants.kSpeedAt12Volts,
                    RotationsPerSecond.of(3.0));
            auto.create(factory, ctx);
            factory.addSelectable(autoSelector);
            factory.addPath(autoPreview);
        }
    }
}
