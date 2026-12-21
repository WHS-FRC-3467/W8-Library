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

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.tower.Tower;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.tunable.Selectable;

public class AutoUtil {
    public interface Auto {

        abstract Command create(AutoCtx ctx);

        abstract List<Pose2d> getPoses();

        abstract String getName();
    }

    public record AutoCtx(
            Drive drive, Indexer indexer, IntakeSuperstructure intake, ShooterSuperstructure shooter, Tower tower) {}

    private static Pose2d transformPose(Pose2d pose, boolean mirrored) {
        return new Pose2d(
                        pose.getX(),
                        pose.getY() * (mirrored ? -1.0 : 1.0),
                        pose.getRotation().plus(mirrored ? pose.getRotation().times(-2.0) : Rotation2d.ZERO))
                .rotateAround(
                        Translation2d.ZERO,
                        MatchState.getAlliance()
                                .map(alliance -> alliance == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO)
                                .orElse(Rotation2d.ZERO));
    }

    public static List<Pose2d> flipPoses(List<Pose2d> poses, boolean mirrored) {
        return poses.stream().map(p -> transformPose(p, mirrored)).toList();
    }

    public static <A extends Auto> void addToChooser(Selectable<Auto> chooser, A auto) {
        chooser.add(auto.getName(), auto);
    }
}
