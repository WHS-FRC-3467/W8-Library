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

package frc.robot.subsystems.intake;

import frc.lib.statemachine.GoalStateMachine;
import org.wpilib.command3.Mechanism;

/**
 * The intake's state machine. It owns no hardware. Each of its states tells the slide and roller
 * which goal to be in, so the intake is always in exactly one named state.
 *
 * <p>Drivers and autos only ever talk to this class, through the command methods at the bottom.
 * They never request mechanism goals directly.
 */
public class Intake implements Mechanism {
    /** The states the robot can be in. */
    public enum Goal {
        /** Everything stopped and stowed. */
        STOW,
        /** Intake out but with an idle roller */
        EXTEND,
        /** Intake out and collecting. */
        INTAKE,
        /** Extended and running backwards. */
        EJECT,
        /** Homing the slide */
        HOME
    }

    private final GoalStateMachine<Goal> goals;

    /**
     * Constructs the intake superstructure.
     *
     * @param slide the intake slide
     * @param roller the intake roller
     */
    public Intake(IntakeSlide slide, IntakeRoller roller) {
        goals = new GoalStateMachine<>("Intake", this, Goal.class, Goal.STOW);

        goals.addState(
                Goal.STOW,
                () -> {
                    // Keep the roller turning while the intake is pulled in so game pieces aren't
                    // dropped, but stop it before it gets close enough to hit the robot.
                    slide.request(IntakeSlide.Goal.RETRACT);
                    roller.request(
                            slide.isRollerSafe.getAsBoolean() ? IntakeRoller.Goal.INTAKE : IntakeRoller.Goal.STOP);
                },
                c -> {
                    c.waitUntil(slide.isRollerSafe.negate());
                    roller.request(IntakeRoller.Goal.STOP);
                });

        goals.addState(
                Goal.INTAKE,
                () -> {
                    // Don't spin the roller until the slide has carried it clear of the robot.
                    slide.request(IntakeSlide.Goal.EXTEND);
                    roller.request(
                            slide.isRollerSafe.getAsBoolean() ? IntakeRoller.Goal.INTAKE : IntakeRoller.Goal.STOP);
                },
                c -> {
                    c.waitUntil(slide.isRollerSafe);
                    roller.request(IntakeRoller.Goal.INTAKE);
                });

        goals.addState(Goal.EXTEND, () -> {
            slide.request(IntakeSlide.Goal.EXTEND);
            roller.request(IntakeRoller.Goal.STOP);
        });

        goals.addState(
                Goal.EJECT,
                () -> {
                    // Same rule as intaking: the roller waits until it is clear of the robot.
                    slide.request(IntakeSlide.Goal.EXTEND);
                    roller.request(
                            slide.isRollerSafe.getAsBoolean() ? IntakeRoller.Goal.EJECT : IntakeRoller.Goal.STOP);
                },
                c -> {
                    c.waitUntil(slide.isRollerSafe);
                    roller.request(IntakeRoller.Goal.EJECT);
                });

        goals.addState(Goal.HOME, () -> {
            roller.request(IntakeRoller.Goal.STOP);
            slide.request(IntakeSlide.Goal.HOME);
        });

        goals.start();
    }

    /**
     * Asks the intake to switch to a goal.
     *
     * @param goal what the intake should do
     */
    public void request(Goal goal) {
        goals.request(goal);
    }
}
