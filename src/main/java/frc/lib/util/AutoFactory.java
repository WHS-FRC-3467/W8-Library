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
package frc.lib.util;

import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import java.util.function.Consumer;
import java.util.function.Supplier;
import lombok.AllArgsConstructor;
import lombok.Getter;
import lombok.NonNull;
import lombok.RequiredArgsConstructor;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;

@RequiredArgsConstructor
public class AutoFactory {

    @RequiredArgsConstructor
    public static class AutoCommand {
        public final Command command;
        public final Pose2d startPose;
    }

    public static class AutoFactoryConfig {

        public boolean canMirror = false;
        public Pose2d startPose = Pose2d.ZERO;
    }

    @AllArgsConstructor
    public static class AutoFactoryCreator {
        @Getter
        @NonNull
        private String name;

        public final DriveToPoseConfig driveToPoseConfig;
        private final Supplier<DriveToPoseBase> driveToPoseBase;
        private final Consumer<AutoFactoryCreator> autoCreator;

        private final Boolean mirrored;

        private String nameDirection(Pose2d startPose) {
            var ret = name;
            if (startPose.getX() < 0.0) {
                name += "Left";
                ret += "Right";
            } else {
                name += "Right";
                ret += "left";
            }
            return ret;
        }

        public AutoFactoryCreator(
                String name,
                DriveToPoseConfig driveToPoseConfig,
                Supplier<DriveToPoseBase> driveToPoseBase,
                Consumer<AutoFactoryCreator> autoCreator) {
            this.name = name;
            this.driveToPoseConfig = driveToPoseConfig;
            this.driveToPoseBase = driveToPoseBase;
            this.autoCreator = autoCreator;
            this.mirrored = false;
        }

        public AutoFactory config(Consumer<AutoFactoryConfig> configClosure) {
            var config = new AutoFactoryConfig();
            configClosure.accept(config);
            if (config.canMirror && !mirrored)
                autoCreator.accept(new AutoFactoryCreator(
                        nameDirection(config.startPose), driveToPoseConfig, driveToPoseBase, autoCreator, true));
            if (mirrored) {
                var newPose = FieldUtil.mirrorPose(config.startPose);
                config.startPose = newPose;
            }
            return new AutoFactory(name, driveToPoseConfig, driveToPoseBase, mirrored, config.startPose);
        }
    }

    @NonNull
    private String name;

    public final DriveToPoseConfig driveToPoseConfig;
    private final Supplier<DriveToPoseBase> driveToPoseBase;
    private final Boolean mirrored;
    private final Pose2d startPose;

    public Command createPose(Pose2d pose) {
        var newConfig = driveToPoseConfig.clone();
        newConfig.target = mirrored ? pose : FieldUtil.mirrorPose(pose);
        return driveToPoseBase.get().driveToPose(newConfig);
    }

    public Command createPose(Pose2d pose, Consumer<DriveToPoseConfig> config) {
        var newConfig = driveToPoseConfig.clone();
        config.accept(newConfig);
        newConfig.target = mirrored ? pose : FieldUtil.mirrorPose(pose);
        return driveToPoseBase.get().driveToPose(newConfig);
    }

    public AutoCommand routine(Consumer<Coroutine> autoRoutine) {
        return new AutoCommand(
                Command.noRequirements(coroutine -> {
                            autoRoutine.accept(coroutine);
                        })
                        .named(name),
                startPose);
    }
}
