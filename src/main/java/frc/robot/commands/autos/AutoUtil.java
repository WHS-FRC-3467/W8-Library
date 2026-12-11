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
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import frc.lib.util.AutoFactory.AutoCommand;
import frc.lib.util.AutoFactory.AutoFactoryCreator;
import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.commands.DriveToPose;
import frc.robot.commands.autos.Auto.AutoCtx;
import frc.robot.subsystems.drive.DriveConstants;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.tunable.Selectable;

public class AutoUtil {

    public static void createAutos(List<Auto> autos, Selectable<Supplier<AutoCommand>> autoSelector, AutoCtx ctx) {

        for (Auto auto : autos) {
            String name = auto.getClass().getName();
            Consumer<AutoFactoryCreator> autoCreator = creator -> {
                auto.create(creator, ctx);
                //                var cmd = auto.create(creator, ctx);
                autoSelector.add(creator.getName(), () -> auto.create(creator, ctx));
            };

            AutoFactoryCreator factoryCreator = new AutoFactoryCreator(
                    name.substring(name.lastIndexOf('.') + 1),
                    new DriveToPoseConfig(
                            new Pose2d(),
                            Meters.of(0.2),
                            Degrees.of(90.0),
                            DriveConstants.kSpeedAt12Volts,
                            RotationsPerSecond.of(3.0),
                            MetersPerSecondPerSecond.of(10.0),
                            RotationsPerSecondPerSecond.of(20.0)),
                    () -> new DriveToPose(ctx.drive()),
                    autoCreator);

            autoCreator.accept(factoryCreator);
        }
    }
}
