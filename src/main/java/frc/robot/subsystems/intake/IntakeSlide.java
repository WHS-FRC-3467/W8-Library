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

import static org.wpilib.units.Units.Inches;

import frc.lib.actuators.linear.LinearActuator;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.statemachine.GoalStateMachine;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PowerProfiler;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.units.measure.Distance;

/** The linear slide that pushes the intake out past the bumpers and pulls it back in. */
public class IntakeSlide implements Mechanism, AutoCloseable {
    /** What the slide can be asked to do. */
    public enum Goal {
        /** Pulled fully inside the robot. */
        RETRACT,
        /** Pushed fully out to collect game pieces. */
        EXTEND,
        /** In the process of homing */
        HOME
    }

    private static final LoggedTunableNumber MIN_SAFE_ROLLER_DISTANCE =
            new LoggedTunableNumber(IntakeSlideConstants.NAME + "/MinSafeRollerDistanceInches", 5.0);
    private static final LoggedTunableNumber HOME_DUTY_CYCLE =
            new LoggedTunableNumber(IntakeSlideConstants.NAME + "/HomingDutyCycle", 0.25);

    private final LinearActuator<?> io;
    private final GoalStateMachine<Goal> goals;

    /** True when the slide is far enough out that the roller can spin without hitting the robot. */
    public final Trigger isRollerSafe;

    /** True when the slide has reached the fully extended position. */
    public final Trigger isExtended;

    /** True when the slide has reached the fully retracted position. */
    public final Trigger isRetracted;

    /**
     * Constructs the intake slide.
     *
     * @param io the slide actuator
     */
    public IntakeSlide(LinearActuator<?> io) {
        this.io = io;

        goals = new GoalStateMachine<>(IntakeSlideConstants.NAME, this, Goal.class, Goal.RETRACT);
        goals.addState(Goal.RETRACT, c -> moveTo(IntakeSlideConstants.MIN_DISTANCE));
        goals.addState(Goal.EXTEND, c -> moveTo(IntakeSlideConstants.MAX_DISTANCE));

        goals.addState(Goal.HOME, c -> homeExtension());
        goals.onExit(Goal.HOME, this::zeroFullExtension);

        goals.start();

        isRollerSafe = new Trigger(() -> io.getLinearPosition().gte(Inches.of(MIN_SAFE_ROLLER_DISTANCE.get())));
        isExtended =
                new Trigger(() -> io.nearGoal(IntakeSlideConstants.MAX_DISTANCE, IntakeSlideConstants.TOLERANCE));
        isRetracted =
                new Trigger(() -> io.nearGoal(IntakeSlideConstants.MIN_DISTANCE, IntakeSlideConstants.TOLERANCE));

        Scheduler.getDefault().addPeriodic(io::periodic);
    }

    private void moveTo(Distance position) {
        io.runLinearPosition(
                position,
                PIDSlot.SLOT_0,
                IntakeSlideConstants.CRUISE_VELOCITY,
                IntakeSlideConstants.MAX_ACCELERATION);
    }

    private void homeExtension() {
        io.runDutyCycle(HOME_DUTY_CYCLE.getAsDouble(), true);
    }

    private void zeroFullExtension() {
        io.setEncoderPosition(IntakeSlideConstants.MAX_DISTANCE);
    }

    /**
     * Asks the slide to switch to a goal.
     *
     * @param goal what the slide should do
     */
    public void request(Goal goal) {
        goals.request(goal);
    }

    /** Register the slide with the power profiler. */
    public void registerMechanisms(PowerProfiler powerProfiler) {
        powerProfiler.registerMechanism(IntakeSlideConstants.NAME, io);
    }

    @Override
    public void close() {
        io.close();
    }
}
