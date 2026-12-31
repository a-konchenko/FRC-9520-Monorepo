package frc.robot;

import com.ctre.phoenix6.CANBus;

import org.wpilib.hardware.bus.CANPort;

/**
 * The Systemcore's five built-in CAN ports. Pass one to a device's constructor:
 * {@code new TalonFX(20, CanPorts.S0)}.
 *
 * <p>The whole swerve drive (motors, CANcoders, Pigeon) must share ONE port, because Phoenix's swerve
 * class takes a single bus. It uses {@link #S2} (see TunerConstants.kCANBus). The other ports are free
 * for mechanisms.
 */
public final class CanPorts {
    public static final CANBus S0 = new CANBus(CANPort.CAN_S0);
    public static final CANBus S1 = new CANBus(CANPort.CAN_S1);
    public static final CANBus S2 = new CANBus(CANPort.CAN_S2);
    public static final CANBus S3 = new CANBus(CANPort.CAN_S3);
    public static final CANBus S4 = new CANBus(CANPort.CAN_S4);

    private CanPorts() {}
}
