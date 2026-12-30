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

import frc.lib.util.DriveToPoseBase;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.IntakeSuperstructure;
import frc.robot.subsystems.shooter.ShooterSuperstructure;
import frc.robot.subsystems.tower.Tower;
import java.util.AbstractList;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Function;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.tunable.Selectable;

public class AutoUtil {

    /** A non-modifiable list type for auto poses with the invariant that it must have at least two values to be built */
    public static final class AutoPoses extends AbstractList<Pose2d> {
        private final List<Pose2d> items;

        private AutoPoses(Pose2d first, Pose2d second, Pose2d... rest) {
            var list = new ArrayList<Pose2d>(2 + rest.length);
            list.add(Objects.requireNonNull(first));
            list.add(Objects.requireNonNull(second));
            for (Pose2d t : rest) list.add(Objects.requireNonNull(t));
            this.items = List.copyOf(list);
        }

        public static AutoPoses of(Pose2d first, Pose2d second, Pose2d... rest) {
            return new AutoPoses(first, second, rest);
        }

        public Pose2d first() {
            return items.get(0);
        }

        private AutoPoses(List<Pose2d> validated) {
            this.items = validated;
        }

        public AutoPoses map(Function<? super Pose2d, ? extends Pose2d> f) {
            var mapped = new ArrayList<Pose2d>(items.size());
            for (Pose2d t : items) mapped.add(Objects.requireNonNull(f.apply(t)));
            return new AutoPoses(List.copyOf(mapped));
        }

        @Override
        public Pose2d get(int i) {
            return items.get(i);
        }

        @Override
        public int size() {
            return items.size();
        }
    }

    public interface Auto {
        abstract Command create(AutoCtx ctx);

        abstract AutoPoses getPoses();

        abstract String getName();
    }

    public record AutoCtx(
            Drive drive,
            Indexer indexer,
            IntakeSuperstructure intake,
            ShooterSuperstructure shooter,
            Tower tower,
            DriveToPoseBase driveToPose) {}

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

    public static AutoPoses flipPoses(AutoPoses poses, boolean mirrored) {
        return poses.map(p -> transformPose(p, mirrored));
    }

    public static <A extends Auto> void addToChooser(Selectable<Auto> chooser, A auto) {
        chooser.add(auto.getName(), auto);
    }
}
