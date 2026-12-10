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
import lombok.RequiredArgsConstructor;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Trigger;
import org.wpilib.math.geometry.Pose2d;

public class AutoFactory2 {

    public static class AutoPose {
        private final Trigger trigger;
        private final Command command;

        public AutoPose(Trigger trigger, Command command) {
            this.command = command;
            this.trigger = trigger;
        }
    }

    @RequiredArgsConstructor
    public static class AutoRoutine {
        private final Coroutine coroutine;

        public Trigger runPose(AutoPose pose) {
            coroutine.fork(pose.command);
            return pose.trigger;
        }

        public Trigger runPoseWhen(AutoPose pose, Trigger trigger) {
            trigger.onTrue(pose.command);
            return pose.trigger;
        }
    }

    public final DriveToPoseConfig driveToPoseConfig;
    private final Supplier<DriveToPoseBase> driveToPoseBase;
    private final AutoRoutine autoRoutine;

    AutoFactory2(DriveToPoseConfig driveToPoseConfig, Supplier<DriveToPoseBase> driveToPoseBase, Coroutine coroutine) {
        this.driveToPoseConfig = driveToPoseConfig;
        this.driveToPoseBase = driveToPoseBase;
        this.autoRoutine = new AutoRoutine(coroutine);
    }

    public AutoPose createPose(Pose2d pose) {
        return driveToPoseBase.get().driveToPose(driveToPoseConfig);
    }

    public void routine(Consumer<AutoRoutine> routine) {
        routine.accept(autoRoutine);
    }
}
