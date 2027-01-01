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

package frc.lib.io.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.params.FDCurrentLimitsParams;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;

/** Checks that {@link TalonFXModel} does what Phoenix's own simulated Talon FX does. */
class TalonFXModelTest {
    private static final double GEARING = 10.0;
    private static final double BATTERY_VOLTS = 12.0;
    private static final double VOLTAGE_TOLERANCE = 0.3;

    private static int nextId = 40;

    private final TalonFXConfiguration config = new TalonFXConfiguration();
    private final DCMotor motorModel = DCMotor.getKrakenX60Foc(1);
    private TalonFX phoenix;
    private TalonFXSimState phoenixSim;

    @BeforeEach
    void enable() {
        assertTrue(HAL.initialize());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        phoenix = new TalonFX(nextId++, new CANBus("can_s0"));
        phoenixSim = phoenix.getSimState();
        phoenixSim.setMotorType(MotorType.KrakenX60);
        phoenixSim.setSupplyVoltage(BATTERY_VOLTS);
        config.Feedback.SensorToMechanismRatio = GEARING;
        config.TorqueCurrent.PeakForwardTorqueCurrent = 80.0;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -80.0;
    }

    @AfterEach
    void close() {
        phoenix.close();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    private void applyConfig() {
        StatusCode status = phoenix.getConfigurator().apply(config);
        assertTrue(status.isOK(), status.toString());
    }

    /** Holds the mechanism at a position and velocity, and compares what both controllers do with it. */
    private void compare(String what, ControlRequest request, double position, double velocity)
            throws InterruptedException {
        var output = new TalonFXModel(motorModel, config, new FDCurrentLimitsParams(), GEARING)
                .update(request, position, velocity, BATTERY_VOLTS, true, 0.001);
        double phoenixAmps = Double.NaN;
        double phoenixVolts = Double.NaN;
        // Phoenix works in real time, and takes longer to follow a new request when the computer is busy
        for (int attempt = 0; attempt < 15; attempt++) {
            phoenix.setControl(request); // Every time, like robot code does, because it can get lost then
            phoenixSim.setRawRotorPosition(position * GEARING);
            phoenixSim.setRotorVelocity(velocity * GEARING);
            Thread.sleep(150);
            phoenixSim.setRawRotorPosition(position * GEARING); // Phoenix moves it by itself meanwhile
            Thread.sleep(10);
            phoenixAmps = phoenixSim.getTorqueCurrent();
            phoenixVolts = phoenixSim.getMotorVoltage();
            if (Math.abs(phoenixAmps - output.torqueAmps()) < currentTolerance(phoenixAmps)
                    && Math.abs(phoenixVolts - output.volts()) < VOLTAGE_TOLERANCE) {
                break;
            }
        }
        System.out.printf(
                "%-28s at %.2f, %.2f/s: %.2f A %.2f V, Phoenix %.2f A %.2f V%n",
                what, position, velocity, output.torqueAmps(), output.volts(), phoenixAmps, phoenixVolts);
        assertEquals(phoenixAmps, output.torqueAmps(), currentTolerance(phoenixAmps), what + ", current");
        assertEquals(phoenixVolts, output.volts(), VOLTAGE_TOLERANCE, what + ", voltage");
    }

    /** CTRE's and WPILib's numbers for the same motor differ by about 1%, which matters most near top speed. */
    private static double currentTolerance(double amps) {
        return 1.0 + 0.05 * Math.abs(amps);
    }

    @Test
    void controlsPosition() throws InterruptedException {
        config.Slot0.withKP(200.0).withKD(5.0).withKS(4.0);
        config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
        applyConfig();
        PositionTorqueCurrentFOC request = new PositionTorqueCurrentFOC(1.0);
        compare("position, below", request, 0.9, 0.0);
        compare("position, above", request, 1.1, 0.0);
        compare("position, moving", request, 0.95, 1.0);
        compare("position, at the limit", request, 0.0, 0.0);
    }

    @Test
    void takesTheShortestWayAroundAndKnowsGravity() throws InterruptedException {
        config.Slot0.withKP(100.0).withKG(12.0).withGravityType(GravityTypeValue.Arm_Cosine);
        config.ClosedLoopGeneral.ContinuousWrap = true;
        applyConfig();
        compare("position, wrapping", new PositionTorqueCurrentFOC(0.9), 0.1, 0.0);
        compare("position, no wrapping", new PositionTorqueCurrentFOC(0.3), 0.1, 0.0);
    }

    @Test
    void controlsVelocity() throws InterruptedException {
        config.Slot0.withKP(8.0).withKS(5.0).withKV(0.5);
        applyConfig();
        compare("velocity, too slow", new VelocityTorqueCurrentFOC(5.0), 0.0, 3.0);
        compare("velocity, too fast", new VelocityTorqueCurrentFOC(5.0), 0.0, 7.0);
        compare("velocity, backward", new VelocityTorqueCurrentFOC(-5.0), 0.0, -4.0);
        // 90 rotations per second of the motor leave little voltage for more current
        compare("velocity, near top speed", new VelocityTorqueCurrentFOC(20.0), 0.0, 9.0);
    }

    @Test
    void controlsCurrentAndVoltage() throws InterruptedException {
        applyConfig();
        compare("current", new TorqueCurrentFOC(30.0), 0.0, 2.0);
        compare("current, limited voltage", new TorqueCurrentFOC(70.0).withMaxAbsDutyCycle(0.1), 0.0, 0.0);
        compare("voltage", new VoltageOut(6.0).withEnableFOC(true), 0.0, 4.0);
        compare("duty cycle", new DutyCycleOut(-0.3).withEnableFOC(true), 0.0, -2.0);
    }

    @Test
    void stopsAtSoftLimits() throws InterruptedException {
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 1.0;
        applyConfig();
        compare("inside the limit", new TorqueCurrentFOC(30.0), 0.9, 0.0);
        compare("past the limit", new TorqueCurrentFOC(30.0), 1.1, 0.0);
        compare("past the limit, going back", new TorqueCurrentFOC(-30.0), 1.1, 0.0);
    }

    @Test
    void limitsSupplyCurrent() throws InterruptedException {
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 20.0;
        config.CurrentLimits.SupplyCurrentLowerLimit = 20.0;
        config.CurrentLimits.SupplyCurrentLowerTime = 0.0;
        applyConfig();
        compare("supply limit", new TorqueCurrentFOC(80.0), 0.0, 7.0);
    }

    @Test
    void motionMagicMovesTheSameWay() throws InterruptedException {
        config.Slot0.withKP(10.0);
        config.MotionMagic.MotionMagicCruiseVelocity = 4.0;
        config.MotionMagic.MotionMagicAcceleration = 20.0;
        applyConfig();
        followProfile(new MotionMagicTorqueCurrentFOC(2.0), 2.0);
        followProfile(new MotionMagicVelocityTorqueCurrentFOC(8.0), 8.0);
    }

    /** Compares the two profiles' whole way to the goal, while the mechanism itself doesn't move. */
    private void followProfile(ControlRequest request, double goal) throws InterruptedException {
        double[] result = {Double.NaN, Double.NaN};
        // Phoenix works in real time, so its profile falls behind when the computer is busy. A wrong model never agrees
        for (int attempt = 0; attempt < 10; attempt++) {
            result = compareProfiles(request, goal);
            if (Math.abs(result[0] - goal) < 0.01 * goal && result[1] < 0.03 * goal) {
                break;
            }
        }
        assertEquals(goal, result[0], 0.01 * goal, "where Phoenix's profile ends");
        assertEquals(0.0, result[1], 0.03 * goal, "largest difference between the profiles");
    }

    /** Returns where Phoenix's profile ended, and the largest difference between the two along the way. */
    private double[] compareProfiles(ControlRequest request, double goal) throws InterruptedException {
        TalonFXModel model = new TalonFXModel(motorModel, config, new FDCurrentLimitsParams(), GEARING);
        phoenixSim.setRawRotorPosition(0.0);
        phoenixSim.setRotorVelocity(0.0);
        phoenix.getClosedLoopReference().setUpdateFrequency(1000.0);
        phoenix.setControl(new VoltageOut(0.0));
        Thread.sleep(100);

        phoenix.setControl(request);
        double start = Double.NaN;
        double simulated = 0.0;
        double worst = 0.0;
        double last = 0.0;
        while (simulated < 0.8) {
            Thread.sleep(5);
            last = phoenix.getClosedLoopReference().refresh().getValueAsDouble();
            double now = phoenix.getClosedLoopReference().getTimestamp().getTime();
            if (Double.isNaN(start)) {
                // When Phoenix started isn't known exactly, so begin where its profile is
                if (last <= 0.02 * goal) {
                    continue;
                }
                double reference = 0.0;
                while (reference < last) {
                    reference = model.update(request, 0.0, 0.0, BATTERY_VOLTS, true, 0.001)
                            .reference();
                }
                start = now;
                continue;
            }
            double reference = last;
            while (simulated < now - start) {
                reference = model.update(request, 0.0, 0.0, BATTERY_VOLTS, true, 0.001)
                        .reference();
                simulated += 0.001;
            }
            worst = Math.max(worst, Math.abs(reference - last));
        }
        System.out.printf("Profile to %.1f: ends at %.3f, largest difference %.3f%n", goal, last, worst);
        return new double[] {last, worst};
    }

    /** These are sent with every request on CAN FD, and replace the limit in the configuration. */
    @Test
    void obeysDynamicSupplyCurrentLimit() {
        TalonFXConfiguration limited = new TalonFXConfiguration();
        limited.CurrentLimits.SupplyCurrentLimitEnable = true;
        limited.CurrentLimits.SupplyCurrentLimit = 40.0;
        var dynamic = new FDCurrentLimitsParams();
        TalonFXModel model = new TalonFXModel(DCMotor.getKrakenX60Foc(1), limited, dynamic, 1.0);
        VoltageOut request = new VoltageOut(12.0);

        assertEquals(40.0, model.update(request, 0.0, 20.0, 12.0, true, 0.001).supplyAmps(), 0.1);
        dynamic.withEnableDynamicSupplyCurrentLimit(true)
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLimit(15.0);
        assertEquals(15.0, model.update(request, 0.0, 20.0, 12.0, true, 0.001).supplyAmps(), 0.1);
        dynamic.withEnableDynamicSupplyCurrentLimit(false);
        assertEquals(40.0, model.update(request, 0.0, 20.0, 12.0, true, 0.001).supplyAmps(), 0.1);
    }
}
