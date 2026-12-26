// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mrt3216.lib.SimulatedMotors.CALL_TIMEOUT_SECS;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.mrt3216.lib.SimulatedMotors;
import org.mrt3216.lib.drive.ModuleIO.ModuleIOInputs;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

/**
 * One swerve module on the motors and the CANcoder that Phoenix simulates: the devices a test
 * handles, and the {@link ModuleIOTalonFX} that talks to them over the simulated CAN bus.
 *
 * <p>Give each test class its own bus name, and each module in it its own first CAN ID: Phoenix may
 * remember what a simulated device was last told.
 */
final class SimulatedModule implements AutoCloseable {
    static final double DRIVE_RATIO = 6.0;
    static final double STEER_RATIO = 20.0;
    /** The wheel turns this many rotations when the module steers one rotation: 3 / 6. */
    static final double COUPLING = 0.5;

    private static final double COUPLING_GEAR_RATIO = 3.0;
    static final double SLIP_CURRENT_AMPS = 60.0;
    static final double ODOMETRY_HZ = 200.0;
    static final double BATTERY_VOLTS = 12.0;

    /** Longest wait for anything the simulated devices do, seconds. */
    private static final double LIMIT_SECS = 10.0;

    final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants;
    final TalonFX drive;
    final TalonFX turn;
    final CANcoder encoder;

    /** Never started: a test takes each odometry sample by hand. */
    final PhoenixOdometryThread thread = new PhoenixOdometryThread();

    private final CANBus bus;
    final ModuleIOInputs inputs = new ModuleIOInputs();
    ModuleIOTalonFX io;
    private final List<ModuleIOTalonFX> replaced = new ArrayList<>();

    /** Three devices with the IDs {@code firstId} (drive), +1 (turn) and +2 (encoder). */
    SimulatedModule(CANBus bus, int firstId) {
        assertTrue(HAL.initialize());
        this.bus = bus;
        constants = constants(firstId);
        drive = SimulatedMotors.awaitAnswer(new TalonFX(firstId, bus));
        turn = SimulatedMotors.awaitAnswer(new TalonFX(firstId + 1, bus));
        encoder = new CANcoder(firstId + 2, bus);
        await("the simulated CANcoder answers", () -> isOk(encoder.getAbsolutePosition(false)));
        drive.getSimState().setSupplyVoltage(BATTERY_VOLTS);
        turn.getSimState().setSupplyVoltage(BATTERY_VOLTS);
        encoder.getSimState().setSupplyVoltage(BATTERY_VOLTS);
    }

    private static SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
            constants(int firstId) {
        SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> m =
                new SwerveModuleConstants<>();
        m.DriveMotorId = firstId;
        m.SteerMotorId = firstId + 1;
        m.EncoderId = firstId + 2;
        m.DriveMotorGearRatio = DRIVE_RATIO;
        m.SteerMotorGearRatio = STEER_RATIO;
        m.CouplingGearRatio = COUPLING_GEAR_RATIO;
        m.SlipCurrent = SLIP_CURRENT_AMPS;
        m.WheelRadius = 0.05;
        m.DriveMotorClosedLoopOutput = ClosedLoopOutputType.Voltage;
        m.SteerMotorClosedLoopOutput = ClosedLoopOutputType.Voltage;
        m.FeedbackSource = SteerFeedbackType.FusedCANcoder;
        m.DriveMotorGains = new Slot0Configs();
        m.SteerMotorGains = new Slot0Configs();
        m.DriveMotorInitialConfigs = new TalonFXConfiguration();
        m.SteerMotorInitialConfigs = new TalonFXConfiguration();
        m.EncoderInitialConfigs = new CANcoderConfiguration();
        return m;
    }

    /** Builds the IO as a robot does, but on this module's own odometry thread. */
    SimulatedModule start() throws ReflectiveOperationException {
        return start(ODOMETRY_HZ, true);
    }

    SimulatedModule start(double odometryHz, boolean canFd) throws ReflectiveOperationException {
        SwerveConfig config =
                new SwerveConfig(
                        bus, 0, null, constants, constants, constants, constants, 4.0, odometryHz, canFd, 50.0,
                        5.0, 1.5, null, null, null);
        if (io != null) {
            replaced.add(io);
        }
        onItsThread(() -> io = new ModuleIOTalonFX(config, constants));
        return this;
    }

    /** Runs {@code build} with this module's odometry thread in the place of the robot's one. */
    void onItsThread(Runnable build) throws ReflectiveOperationException {
        Field instance = PhoenixOdometryThread.class.getDeclaredField("instance");
        instance.setAccessible(true);
        Object before = instance.get(null);
        instance.set(null, thread);
        try {
            build.run();
        } finally {
            instance.set(null, before);
        }
    }

    /** One robot loop. */
    void loop() {
        io.updateInputs(inputs);
    }

    /** Runs robot loops until {@code done}; fails if that takes too long. */
    void loopUntil(String what, BooleanSupplier done) {
        await(
                what,
                () -> {
                    loop();
                    return done.getAsBoolean();
                });
    }

    /** Repeats {@code done} until it is true; fails if that takes too long. */
    static void await(String what, BooleanSupplier done) {
        long end = System.nanoTime() + (long) (LIMIT_SECS * 1e9);
        boolean isDone = done.getAsBoolean();
        while (!isDone && System.nanoTime() < end) {
            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
            isDone = done.getAsBoolean();
        }
        assertTrue(isDone, "waited in vain: " + what);
    }

    /** Runs a call to a device until it works; a simulated bus can refuse one, as a real one can. */
    static void untilOk(String what, Supplier<StatusCode> call) {
        await(what, () -> call.get().isOK());
    }

    /** Whether the signal's newest frame is recent. */
    static boolean isOk(BaseStatusSignal signal) {
        return BaseStatusSignal.refreshAll(false, signal).isOK();
    }

    /** The newest value of a signal. */
    static double read(BaseStatusSignal signal) {
        BaseStatusSignal.refreshAll(false, signal);
        return signal.getValueAsDouble();
    }

    /** Enables or disables the simulated robot. */
    static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    static void silence(TalonFX motor) {
        setRates(motor, 0.0);
    }

    static void revive(TalonFX motor) {
        setRates(motor, ODOMETRY_HZ);
    }

    /**
     * Every signal the IO reads, one at a time, because several share one CAN frame, and a frame keeps
     * the highest rate asked of it. 0 stops them, as if the motor lost its CAN wire.
     */
    private static void setRates(TalonFX motor, double hz) {
        BaseStatusSignal[] signals = {
            motor.getPosition(false),
            motor.getVelocity(false),
            motor.getMotorVoltage(false),
            motor.getStatorCurrent(false),
            motor.getSupplyCurrent(false),
            motor.getDeviceTemp(false),
            motor.getFaultField(false)
        };
        for (BaseStatusSignal signal : signals) {
            SimulatedMotors.setRate(signal, hz);
        }
    }

    /** A private field of the IO, for what cannot be seen from outside. */
    Object ioField(String name) throws ReflectiveOperationException {
        Field field = ModuleIOTalonFX.class.getDeclaredField(name);
        field.setAccessible(true);
        return field.get(io);
    }

    void setIoField(String name, Object value) throws ReflectiveOperationException {
        Field field = ModuleIOTalonFX.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(io, value);
    }

    /**
     * Runs one robot loop in which the given motors say that they rebooted. A simulated motor never
     * reboots. Phoenix reports a reboot when a new frame of the motor's start-up signal has come in,
     * so for this loop that signal is one that always has a new frame.
     */
    void loopWithReboot(boolean driveReboots, boolean turnReboots)
            throws ReflectiveOperationException {
        TalonFX ioDrive = (TalonFX) ioField("driveTalon");
        TalonFX ioTurn = (TalonFX) ioField("turnTalon");
        Object driveSignal = driveReboots ? replaceStartUpSignal(ioDrive, drive) : null;
        Object turnSignal = turnReboots ? replaceStartUpSignal(ioTurn, turn) : null;
        try {
            loop();
        } finally {
            if (driveReboots) {
                startUpSignal().set(ioDrive, driveSignal);
            }
            if (turnReboots) {
                startUpSignal().set(ioTurn, turnSignal);
            }
        }
    }

    private static Object replaceStartUpSignal(TalonFX ioMotor, TalonFX motor)
            throws ReflectiveOperationException {
        var arriving = motor.getVelocity(false).clone();
        var newer = motor.getVelocity(false).clone();
        await("a frame of " + motor, () -> isOk(arriving));
        double seen = arriving.getTimestamp().getTime();
        await("a newer frame of " + motor, () -> isOk(newer) && newer.getTimestamp().getTime() > seen);
        Object original = startUpSignal().get(ioMotor);
        startUpSignal().set(ioMotor, arriving);
        return original;
    }

    private static Field startUpSignal() throws NoSuchFieldException {
        Field field = ParentDevice.class.getDeclaredField("_resetSignal");
        field.setAccessible(true);
        return field;
    }

    /** Reads the configuration a motor holds. */
    static TalonFXConfiguration configOf(TalonFX motor) {
        TalonFXConfiguration held = new TalonFXConfiguration();
        untilOk("the config of " + motor, () -> motor.getConfigurator().refresh(held, CALL_TIMEOUT_SECS));
        return held;
    }

    /** Closes every handle, so that Phoenix stops simulating the devices. */
    @Override
    public void close() throws ReflectiveOperationException {
        setEnabled(false);
        if (io != null) {
            replaced.add(io);
        }
        for (ModuleIOTalonFX each : replaced) {
            io = each;
            ((TalonFX) ioField("driveTalon")).close();
            ((TalonFX) ioField("turnTalon")).close();
            ((CANcoder) ioField("cancoder")).close();
        }
        drive.close();
        turn.close();
        encoder.close();
    }
}
