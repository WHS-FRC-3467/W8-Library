/*
 * Copyright (C) 2025 Windham Windup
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

package frc.lib.swerve;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;

/**
 * Provides an interface for asynchronously reading high-frequency measurements to a set of queues.
 *
 * <p>This version is intended for Phoenix 6 devices on both the SystemCore and CANivore buses. When using
 * a CANivore, the thread uses the "waitForAll" blocking method to enable more consistent sampling.
 * This also allows Phoenix Pro users to benefit from lower latency between devices using CANivore
 * time synchronization.
 */
public class PhoenixOdometryThread extends Thread {
    private final Lock signalsLock = new ReentrantLock(); // Prevents conflicts when registering
    // signals
    private BaseStatusSignal[] phoenixSignals = new BaseStatusSignal[0];
    private final List<DoubleSupplier> genericSignals = new ArrayList<>();
    private final List<Queue<Double>> phoenixQueues = new ArrayList<>();
    private final List<Queue<Double>> genericQueues = new ArrayList<>();
    private final List<Queue<Double>> timestampQueues = new ArrayList<>();

    private final boolean isCANFD;
    private final double frequencyHz;
    private final Lock odometryLock;

    /**
     * Creates the thread. It is not started until {@link #start()}, which does nothing until at
     * least one timestamp queue has been made.
     *
     * @param isCANFD whether the bus the signals are on is CAN FD. On CAN FD the thread blocks on
     *     the signals; otherwise it sleeps for one sample period.
     * @param frequencyHz the sampling rate
     * @param odometryLock the lock held while queues are read or written. Readers (the robot loop)
     *     must hold it while draining queues so samples can't arrive mid-read.
     */
    public PhoenixOdometryThread(boolean isCANFD, double frequencyHz, Lock odometryLock) {
        this.isCANFD = isCANFD;
        this.frequencyHz = frequencyHz;
        this.odometryLock = odometryLock;
        setName("PhoenixOdometryThread");
        setDaemon(true);
    }

    /** Returns the sampling rate. */
    public double getFrequencyHz() {
        return frequencyHz;
    }

    /** Returns the lock to hold while reading the queues this thread fills. */
    public Lock getOdometryLock() {
        return odometryLock;
    }

    @Override
    public synchronized void start() {
        if (timestampQueues.size() > 0) {
            super.start();
        }
    }

    /** Registers a Phoenix signal to be read from the thread. */
    public Queue<Double> registerSignal(StatusSignal<Angle> signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        signalsLock.lock();
        odometryLock.lock();
        try {
            BaseStatusSignal[] newSignals = new BaseStatusSignal[phoenixSignals.length + 1];
            System.arraycopy(phoenixSignals, 0, newSignals, 0, phoenixSignals.length);
            newSignals[phoenixSignals.length] = signal;
            phoenixSignals = newSignals;
            phoenixQueues.add(queue);
        } finally {
            signalsLock.unlock();
            odometryLock.unlock();
        }
        return queue;
    }

    /** Registers a generic signal to be read from the thread. */
    public Queue<Double> registerSignal(DoubleSupplier signal) {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        signalsLock.lock();
        odometryLock.lock();
        try {
            genericSignals.add(signal);
            genericQueues.add(queue);
        } finally {
            signalsLock.unlock();
            odometryLock.unlock();
        }
        return queue;
    }

    /** Returns a new queue that returns timestamp values for each sample. */
    public Queue<Double> makeTimestampQueue() {
        Queue<Double> queue = new ArrayBlockingQueue<>(20);
        odometryLock.lock();
        try {
            timestampQueues.add(queue);
        } finally {
            odometryLock.unlock();
        }
        return queue;
    }

    /**
     * Returns when a set of signals was measured: the average of their own timestamps. Phoenix and
     * WPILib share a timebase, so these can be used directly.
     *
     * <p>Signals that failed to update are left out, so that a disconnected device's old timestamp
     * can't drag the sample into the past.
     *
     * @param signals the signals in the sample
     * @param nowSeconds the current time, used if no signal has a usable timestamp
     * @return the time of the sample in seconds
     */
    static double sampleTimestamp(BaseStatusSignal[] signals, double nowSeconds) {
        double sum = 0.0;
        int count = 0;
        for (BaseStatusSignal signal : signals) {
            if (signal.getStatus().isOK() && signal.getTimestamp().isValid()) {
                sum += signal.getTimestamp().getTime();
                count++;
            }
        }
        return count > 0 ? sum / count : nowSeconds;
    }

    @Override
    @SuppressWarnings("CatchAndPrintStackTrace")
    public void run() {
        while (true) {
            // Wait for updates from all signals
            signalsLock.lock();
            try {
                if (isCANFD && phoenixSignals.length > 0) {
                    BaseStatusSignal.waitForAll(2.0 / frequencyHz, phoenixSignals);
                } else {
                    // Signals on a bus without CANivore time sync don't arrive together, so
                    // "waitForAll" could block for much longer than one sample. Poll instead.
                    Thread.sleep((long) (1000.0 / frequencyHz));
                    if (phoenixSignals.length > 0) BaseStatusSignal.refreshAll(phoenixSignals);
                }
            } catch (InterruptedException e) {
                e.printStackTrace();
            } finally {
                signalsLock.unlock();
            }

            // Save new data to queues
            odometryLock.lock();
            try {
                double timestamp = sampleTimestamp(phoenixSignals, RobotController.getMonotonicTime() / 1e9);

                // Add new samples to queues
                for (int i = 0; i < phoenixSignals.length; i++) {
                    phoenixQueues.get(i).offer(phoenixSignals[i].getValueAsDouble());
                }
                for (int i = 0; i < genericSignals.size(); i++) {
                    genericQueues.get(i).offer(genericSignals.get(i).getAsDouble());
                }
                for (int i = 0; i < timestampQueues.size(); i++) {
                    timestampQueues.get(i).offer(timestamp);
                }
            } finally {
                odometryLock.unlock();
            }
        }
    }
}
