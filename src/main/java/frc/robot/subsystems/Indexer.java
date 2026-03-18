package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Indexer extends SubsystemBase {
    // Components
    private final TalonFX motor;

    // Motor Control Requests
    private final VoltageOut voltCtrl = new VoltageOut(Volts.zero());

    /**
     * Constructor
     * 
     * @param id        CAN ID for the motor
     * @param gearRatio gear ratio between the motor and shooter wheel
     */
    public Indexer(int id) {
        // Initialize Motor
        motor = new TalonFX(id);

        // Configure Motor
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        motorConfig.MotorOutput
                .withNeutralMode(NeutralModeValue.Brake)
                .withInverted(InvertedValue.Clockwise_Positive);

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
     * Runs the indexer at a set voltage when a boolean supplier is true.
     * 
     * @param volts  target voltage
     * @param enable boolean supplier to set the indexer to run
     * @return a command to run the shooter at a set voltage
     */
    public Command autoIndexCmd(Voltage volts, BooleanSupplier enable) {
        return this.runEnd(
                () -> {
                    if (enable.getAsBoolean()) {
                        setVoltage(volts);
                    } else {
                        setVoltage(Volts.zero());
                    }
                },
                () -> setVoltage(Volts.zero()));
    }
}
