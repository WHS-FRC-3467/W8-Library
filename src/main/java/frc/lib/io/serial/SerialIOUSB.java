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

package frc.lib.io.serial;

import static org.wpilib.units.Units.Seconds;

import frc.lib.util.Device;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.SerialPort;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

/**
 * A {@link SerialIO} for a device plugged into a USB port through a USB-to-serial adapter, using
 * WPILib's {@link SerialPort}. Settings are 8 data bits, no parity, 1 stop bit, no flow control,
 * which is what almost every hobby serial device uses.
 *
 * <p>If the device is unplugged, the port is reopened about once a second instead of every loop, so
 * a missing device costs the robot loop almost nothing.
 *
 * <h2>Finding the device path</h2>
 *
 * <p>Linux names USB serial adapters in the order they appear, usually {@code /dev/ttyUSB0} (or
 * {@code /dev/ttyACM0}). With the device plugged into the Systemcore, list them over SSH with
 * {@code ls /dev/ttyUSB* /dev/ttyACM*}. If the robot has more than one USB serial device, those
 * numbers can swap between boots. Use the matching name from {@code ls /dev/serial/by-id/} instead,
 * because it always points at the same device.
 *
 * <h2>Still to check on a real Systemcore</h2>
 *
 * <ul>
 *   <li>Whether robot code is allowed to open the device. If opening fails with a permission error,
 *       the user that runs robot code needs to be in the {@code dialout} group.
 *   <li>Whether unplugging the device and plugging it back in reconnects.
 * </ul>
 */
public class SerialIOUSB implements SerialIO {
    private static final Time REOPEN_PERIOD = Seconds.of(1.0);

    private final String name;
    private final int baudRate;
    private final String path;
    private final double loopPeriodSeconds;

    private SerialPort port;
    private double lastOpenAttemptSeconds = Double.NEGATIVE_INFINITY;
    private boolean reportedFailure = false;

    /**
     * Constructs a {@link SerialIOUSB}. The port is opened on the first {@link #updateInputs} call.
     *
     * @param name A human readable name for this device, used in error messages
     * @param usb The USB serial device to open
     * @param baudRate The device's baud rate, in bits per second (e.g. 115200)
     * @param loopPeriod The robot loop period, used as the read/write timeout so a stuck adapter
     *     can't stall the loop
     */
    public SerialIOUSB(String name, Device.USB usb, int baudRate, Time loopPeriod) {
        this.name = name;
        this.baudRate = baudRate;
        this.path = usb.path();
        this.loopPeriodSeconds = loopPeriod.in(Seconds);
    }

    @Override
    public void updateInputs(SerialInputs inputs) {
        if (port == null) {
            tryOpen();
        }

        inputs.received = new byte[0];
        if (port != null) {
            try {
                int available = port.getBytesReceived();
                if (available > 0) {
                    inputs.received = port.read(available);
                }
            } catch (RuntimeException e) {
                // WPILib throws if the adapter was unplugged. Close and let tryOpen retry.
                reportFailure(e);
                close();
            }
        }
        inputs.connected = port != null;
    }

    @Override
    public void write(byte[] data) {
        if (port == null) {
            return;
        }
        try {
            port.write(data, data.length);
        } catch (RuntimeException e) {
            reportFailure(e);
            close();
        }
    }

    @Override
    public void close() {
        if (port != null) {
            port.close();
            port = null;
        }
    }

    private void tryOpen() {
        double now = Timer.getTimestamp();
        if (now - lastOpenAttemptSeconds < REOPEN_PERIOD.in(Seconds)) {
            return;
        }
        lastOpenAttemptSeconds = now;

        try {
            port = new SerialPort(baudRate, path);
            port.setTimeout(loopPeriodSeconds);
            port.reset(); // throw away anything left in the buffer from before we opened it
        } catch (RuntimeException e) {
            reportFailure(e);
            close();
        }
    }

    private void reportFailure(RuntimeException e) {
        // Only report once so an unplugged device doesn't flood the console.
        if (!reportedFailure) {
            reportedFailure = true;
            DriverStationErrors.reportWarning(name + ": serial port " + path + " failed: " + e.getMessage(), false);
        }
    }
}
