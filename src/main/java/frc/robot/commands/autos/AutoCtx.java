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

import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.tower.Tower;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

public class AutoCtx {
    public final Drive drive;
    public final Indexer indexer;
    public final IntakeSuperstructure intake;
    public final ShooterSuperstructure shooter;
    public final Tower tower;
    private final DriveToPose driveToPose;
    public DriveToPoseConfig driveToPoseConfig;

    public AutoCtx(
            Drive drive,
            Indexer indexer,
            IntakeSuperstructure intake,
            ShooterSuperstructure shooter,
            Tower tower,
            DriveToPoseConfig driveToPoseConfig) {
        this.drive = drive;
        this.indexer = indexer;
        this.intake = intake;
        this.shooter = shooter;
        this.tower = tower;
        this.driveToPoseConfig = driveToPoseConfig;
        this.driveToPose = new DriveToPose(drive);
    }

    public Command driveToPose(Pose2d pose) {
        var newConfig = driveToPoseConfig.clone();
        newConfig.target = pose;
        return driveToPose.driveToPose(newConfig);
    }
}
