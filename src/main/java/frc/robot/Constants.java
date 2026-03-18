package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.InchesPerSecond;
import static edu.wpi.first.units.Units.Minute;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;

public class Constants {

    // CAN IDs
    public static int lfDriveMotorID = 1;
    public static int lrDriveMotorID = 2;
    public static int rfDriveMotorID = 3;
    public static int rrDriveMotorID = 4;
    public static int shooterMotorID = 5;
    public static int indexerMotorID = 6;

    // Drivetrain Constants
    public static final double driveGearRatio = 8.46;
    public static final Distance driveTrackWidth = Inches.of(21.651);
    public static final Distance driveWheelDiameter = Inches.of(6);
    public static final Distance driveWheelCircumference = driveWheelDiameter.times(Math.PI);
    public static final AngularVelocity driveMotorFreeSpeed = Rotations.per(Minute).of(6000);
    public static final LinearVelocity maxDriveVel = InchesPerSecond.of(driveMotorFreeSpeed.in(RotationsPerSecond) / driveGearRatio * driveWheelCircumference.in(Inches));

    // Shooter Constants
    public static final double shooterGearRatio = 1;
    public static final Voltage trenchShotVolt = Volts.of(6);
    public static final Voltage hubShotVolt = Volts.of(3);
    public static final Voltage shooterIntakeVolt = Volts.of(-6);
    
    public static final AngularVelocity trenchShopVel = RotationsPerSecond.of(50);
    public static final AngularVelocity hubShopVel = RotationsPerSecond.of(25);
    public static final AngularVelocity shotVelTol = RotationsPerSecond.of(5);

    // Indexer Constants
    public static final Voltage indexerIntakeVolt = Volts.of(-12);
    public static final Voltage indexerShootVolt = Volts.of(12);
}
