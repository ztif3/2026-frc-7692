package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.MutAngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

public class ShooterWheel extends SubsystemBase {
    // Components
    private final TalonFX motor;

    // Motor Control Requests
    private final VoltageOut voltCtrl = new VoltageOut(Volts.zero());
    private final VelocityVoltage velCtrl = new VelocityVoltage(RotationsPerSecond.zero());

    // SysID
    private final SysIdRoutine sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                    Volts.per(Seconds).of(1),
                    Volts.of(7),
                    Seconds.of(10)),
            new SysIdRoutine.Mechanism(
                    this::setVoltage,
                    this::sysIDLogger,
                    this));

    // Helper variables
    private final MutAngularVelocity curVel = RotationsPerSecond.mutable(0);

    /**
     * Constructor
     * 
     * @param id        CAN ID for the motor
     * @param gearRatio gear ratio between the motor and shooter wheel
     */
    public ShooterWheel(int id, double gearRatio) {
        // Initialize Motor
        motor = new TalonFX(id);

        // Configure Motor
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        motorConfig.MotorOutput
                .withNeutralMode(NeutralModeValue.Brake)
                .withInverted(InvertedValue.Clockwise_Positive);

        motorConfig.Feedback
                .withSensorToMechanismRatio(gearRatio);

        motorConfig.Slot0
                .withKP(0)
                .withKI(0)
                .withKD(0)
                .withKS(0)
                .withKV(0)
                .withKA(0);

        motor.getConfigurator().apply(motorConfig);
    }

    /**
     * Sets the output voltage for the motor
     * 
     * @param volts voltage to set
     */
    public void setVoltage(Voltage volts) {
        motor.setControl(voltCtrl.withOutput(volts));
    }

    /**
     * Sets the motor to a set velocity
     * 
     * @param vel target velocity
     */
    public void setVelocity(AngularVelocity vel) {
        motor.setControl(velCtrl.withVelocity(vel));
    }

    /**
     * Gets the current shooter wheel velocity
     * 
     * @param result variable to store result in
     */
    public void getVelocity(MutAngularVelocity result) {
        result.mut_replace(motor.getVelocity().getValue());
    }

    /**
     * Gets the current shooter wheel velocity
     * 
     * @return current velocity of the shooter wheel
     */
    public AngularVelocity getVelocity() {
        getVelocity(curVel);
        return curVel;
    }

    /**
     * Checks if shooter wheel is within tolerance of the target velocity
     * 
     * @param tol velocity tolerance
     * @return True if the shooter is using velocity control and is withing
     *         tolerance of the target speed. False otherwise.
     */
    public boolean atTargetVel(AngularVelocity tol) {
        return motor.getAppliedControl() == velCtrl &&
                MathUtil.isNear(
                        velCtrl.Velocity,
                        getVelocity().in(RotationsPerSecond),
                        tol.in(RotationsPerSecond));
    }

    /**
     * Gets a command to run the shooter at a set voltage
     * 
     * @param volts target voltage
     * @return a command to run the shooter at a set voltage
     */
    public Command setVoltageCmd(Voltage volts) {
        return this.runEnd(
                () -> setVoltage(volts),
                () -> setVoltage(Volts.zero()));
    }

    /**
     * Gets a command to run the shooter at a set velocity
     * 
     * @param volts target velocity
     * @return a command to run the shooter at a set velocity
     */
    public Command setVelocityCmd(AngularVelocity vel) {
        return this.runEnd(
                () -> setVelocity(vel),
                () -> setVoltage(Volts.zero()));
    }

    /**
     * Gets a SysID Command sequence
     * 
     * @return a SysID Command sequence
     */
    public Command getSysIDCmd() {
        return Commands.sequence(
                sysIdRoutine.quasistatic(Direction.kForward),
                sysIdRoutine.quasistatic(Direction.kReverse),
                sysIdRoutine.dynamic(Direction.kForward),
                sysIdRoutine.dynamic(Direction.kReverse));
    }

    /**
     * SysID Logging Method
     * 
     * @param log SysID Log object
     */
    private void sysIDLogger(SysIdRoutineLog log) {
        log.motor("Shooter")
                .angularPosition(motor.getPosition().getValue())
                .angularVelocity(motor.getVelocity().getValue())
                .voltage(motor.getMotorVoltage().getValue());
    }
}
