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

import com.google.errorprone.annotations.CheckReturnValue;
import frc.lib.util.AutoFactory.DriveToPoseConfig.DriveToPoseConfigBuilder;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import lombok.Builder;
import lombok.Getter;
import lombok.NonNull;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

@RequiredArgsConstructor()
public class AutoFactory {

    private sealed interface AutoCommand {}

    @RequiredArgsConstructor
    public non-sealed class AutoPose implements AutoCommand {
        @NonNull
        public Pose2d pose;

        private final Distance linearTolerance;
        private final Angle angularTolerance;
        private final LinearVelocity maxLinearVelocity;
        private final AngularVelocity maxAngularVelocity;

        public AutoPose(DriveToPoseConfig config) {
            this(
                    config.pose(),
                    config.linearTolerance(),
                    config.angularTolerance(),
                    config.maxLinearVelocity(),
                    config.maxAngularVelocity());
        }

        public Command getCommand(String name) {

            int flipAllience = MatchState.getAlliance().map(a -> a.ordinal()).orElse(0);
            //            this.pose = new Pose2d(this.pose.getX() * -flipAllience, this.pose.getY(),
            // this.pose.getRotation());
            return driveToPoseFunction
                    .get()
                    .driveToPose(
                            name,
                            () -> this.pose,
                            Optional.of(linearTolerance),
                            Optional.of(angularTolerance),
                            Optional.of(maxLinearVelocity),
                            Optional.of(maxAngularVelocity));
        }
    }

    private record DirectCommand(Command command) implements AutoCommand {}

    private ArrayList<AutoCommand> commands = new ArrayList<>();
    private ArrayList<AutoCommand> loopCommands = null;
    private Optional<AutoFactory> flippedFactory = Optional.empty();

    @Getter
    private Optional<Pose2d> startPose = Optional.empty();

    @NonNull
    private String name;

    private final Supplier<DriveToPosePtr> driveToPoseFunction;

    @NonNull
    @Setter
    private Distance linearTolerance;

    @NonNull
    @Setter
    private Angle angularTolerance;

    @NonNull
    @Setter
    private LinearVelocity maxLinearVelocity;

    @NonNull
    @Setter
    private AngularVelocity maxAngularVelocity;

    /**
     * Adds a new pose to the auto
     *
     * @param pose The pose supplied to the DriveToPose
     */
    public void registerPose(DriveToPoseConfig config) {

        flippedFactory.ifPresent(f -> {
            f.registerPose(
                    config.toBuilder().pose(translatePose(config.pose(), true)).build());
        });
        if (startPose.isEmpty()) {
            startPose = Optional.of(config.pose());
            nameDirection();

        } else if (loopCommands != null) {

            this.loopCommands.add(new AutoPose(config));
        } else {
            this.commands.add(new AutoPose(config));
        }
    }

    @Builder(toBuilder = true)
    public record DriveToPoseConfig(
            AutoFactory factory,
            Pose2d pose,
            Distance linearTolerance,
            Angle angularTolerance,
            LinearVelocity maxLinearVelocity,
            AngularVelocity maxAngularVelocity) {
        public static class DriveToPoseConfigBuilder {
            public void register() {
                DriveToPoseConfig config = this.build();
                config.factory().registerPose(config);
            }
        }
    }

    @CheckReturnValue
    public DriveToPoseConfigBuilder addPose(Pose2d pose) {
        return DriveToPoseConfig.builder()
                .pose(pose)
                .linearTolerance(linearTolerance)
                .angularTolerance(angularTolerance)
                .maxLinearVelocity(maxLinearVelocity)
                .maxAngularVelocity(maxAngularVelocity);
    }

    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param angularTolerance
    //  * @param maxLinearVelocity
    //  */
    // public void addPose(
    //         Pose2d pose, Distance linearTolerance, Angle angularTolerance, LinearVelocity maxLinearVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param angularTolerance
    //  * @param maxAngularVelocity
    //  */
    // public void addPose(
    //         Pose2d pose, Distance linearTolerance, Angle angularTolerance, AngularVelocity maxAngularVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param maxLinearVelocity
    //  * @param maxAngularVelocity
    //  */
    // public void addPose(
    //         Pose2d pose,
    //         Distance linearTolerance,
    //         LinearVelocity maxLinearVelocity,
    //         AngularVelocity maxAngularVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param angularTolerance
    //  */
    // public void addPose(Pose2d pose, Distance linearTolerance, Angle angularTolerance) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param maxLinearVelocity
    //  */
    // public void addPose(Pose2d pose, Distance linearTolerance, LinearVelocity maxLinearVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param linearTolerance
    //  * @param maxAngularVelocity
    //  */
    // public void addPose(Pose2d pose, Distance linearTolerance, AngularVelocity maxAngularVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  *
    //  * @param pose
    //  * @param linearTolerance
    //  */
    // public void addPose(Pose2d pose, Distance linearTolerance) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param angularTolerance
    //  * @param maxLinearVelocity
    //  */
    // public void addPose(Pose2d pose, Angle angularTolerance, LinearVelocity maxLinearVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param angularTolerance
    //  * @param maxAngularVelocity
    //  */
    // public void addPose(Pose2d pose, Angle angularTolerance, AngularVelocity maxAngularVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param angularTolerance
    //  */
    // public void addPose(Pose2d pose, Angle angularTolerance) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  * @param maxLinearVelocity
    //  */
    // public void addPose(Pose2d pose, LinearVelocity maxLinearVelocity) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }
    // /**
    //  * Adds a new pose to the auto
    //  * @param pose
    //  */
    // public void addPose(Pose2d pose) {
    //     addPose(pose, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity);
    // }

    /**
     * Adds a new commnand to the list
     *
     * @param command The command to add
     */
    public void addCommand(Command command) {
        if (this.loopCommands == null) this.commands.add(new DirectCommand(command));
        else loopCommands.add(new DirectCommand(command));
    }

    /**
     * Runs a command asynchronously after a certain duration
     *
     * @param time The duration before the command is run
     * @param command the command to add
     */
    public void addDelayedCommand(Time time, Command command) {
        addCommand(Command.noRequirements(c -> {
                    c.fork(Command.sequence(Command.waitFor(time).named(this.name + command.name() + "Wait"), command)
                            .named(this.name + command.name() + "WaitSequence"));
                })
                .named(this.name + command.name()));
    }

    public void beginLoop() {
        loopCommands = new ArrayList<>();
        this.flippedFactory.ifPresent(f -> f.loopCommands = new ArrayList<>());
    }

    /** Changes the name and the flipped name based upon the starting position of the robot */
    private void nameDirection() {
        if (startPose.isEmpty() || flippedFactory.isEmpty() || name.contains("Left") || name.contains("Right")) return;
        if (startPose.get().getX() < 0.0) {
            name += "Left";
            flippedFactory.get().name += "Right";
        } else {
            name += "Right";
            flippedFactory.get().name += "Left";
        }
    }

    /**
     * Translates a pose relative to the alliance station
     * @param pose Input pose
     * @param flip Wether or not the pose is flipped left or right
     * @return Output pose
     */
    public Pose2d translatePose(Pose2d pose, boolean flip) {

        Rotation2d rotate = MatchState.getAlliance()
                .map(s -> s == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO)
                .orElse(Rotation2d.ZERO);

        return new Pose2d(
                        pose.getX(),
                        (flip ? -1 : 1) * pose.getY(),
                        flip ? pose.getRotation().plus(pose.getRotation().times(-2.0)) : pose.getRotation())
                .rotateAround(Translation2d.ZERO, rotate);
    }

    /**
     * Creates a new AutoFactory which has the same target poses as the parent Only flipped across
     * the Y axis
     */
    public void flip() {
        flippedFactory = Optional.of(new AutoFactory(
                name, driveToPoseFunction, linearTolerance, angularTolerance, maxLinearVelocity, maxAngularVelocity));
        flippedFactory.get().commands = commands.stream()
                .map(c -> {
                    if (c instanceof AutoPose autoPose) {
                        c = new AutoPose(
                                translatePose(autoPose.pose, true),
                                autoPose.linearTolerance,
                                autoPose.angularTolerance,
                                autoPose.maxLinearVelocity,
                                autoPose.maxAngularVelocity);
                    }
                    return c;
                })
                .collect(Collectors.toCollection(ArrayList::new));
        nameDirection();
    }

    /**
     * Steps through every goal pose and command and adds each to a sequential command
     *
     * @return The Command sequence
     */
    public Command getCommand() {
        if (loopCommands != null) {
            Command loopCommand = getCommand(loopCommands);
            commands.add(new DirectCommand(Command.noRequirements(c -> {
                        while (RobotState.isAutonomous()) {
                            c.await(loopCommand);
                            c.yield();
                        }
                    })
                    .named(name + "Loop")));
        }
        return getCommand(commands);
    }

    private Command getCommand(ArrayList<AutoCommand> commands) {
        return Command.sequence((Command[]) (commands.stream()
                        .map(c -> {
                            return switch (c) {
                                case DirectCommand(Command cmd) -> cmd;
                                case AutoPose pose -> pose.getCommand(name);
                            };
                        })
                        .toArray(Command[]::new)))
                .named(name + "Command");
    }

    /**
     * Adds the factory to a Key Value pair networktables structure
     *
     * @param select The NT selectable which selects an AutoFactory
     */
    public void addSelectable(Selectable<AutoFactory> select) {
        select.add(name, this);
        flippedFactory.ifPresent(f -> f.addSelectable(select));
    }

    /** Adds the auto to a preview field */
    public void addPath(Field2d field) {

        var list = new ArrayList<>((((Stream<AutoCommand>)
                        (Stream.concat(commands.stream(), loopCommands == null ? Stream.empty() : loopCommands.stream())
                                .filter(f -> {
                                    return f instanceof AutoPose;
                                })))
                .map(f -> {
                    Pose2d pose = ((AutoPose) f).pose;
                    return translatePose(pose, false);
                })
                .toList()));

        list.addFirst(startPose.orElse(new Pose2d()));
        field.getRobotObject().setPoses(list);
    }
}
