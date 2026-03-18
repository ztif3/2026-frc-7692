package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.controls.Follower;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelPositions;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.MutLinearVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Class that defines a differential drive with Kinematics and Pose Estimation. This should be prepared for use with PathPlanner
 */
public class DifferentialDrive extends SubsystemBase {
    private final TalonFX lfMotor;
    private final TalonFX lrMotor;
    private final TalonFX rfMotor;
    private final TalonFX rrMotor;

    private final AHRS navx;

    private final DifferentialDriveKinematics kinematics;
    private final DifferentialDrivePoseEstimator poseEst;

    private final Distance wheelCircunfrance;

    public final VelocityVoltage lVelRequest = new VelocityVoltage(RotationsPerSecond.zero());
    public final VelocityVoltage rVelRequest = new VelocityVoltage(RotationsPerSecond.zero());

    public final MutLinearVelocity lWheelSpeed = MetersPerSecond.mutable(0);
    public final MutLinearVelocity rWheelSpeed = MetersPerSecond.mutable(0);

    /**
     * Constructor
     * 
     * @param lfMotorCANID  CAN ID for the left front drive motor
     * @param lrMotorCANID  CAN ID for the left rear drive motor
     * @param rfMotorCANID  CAN ID for the right front drive motor
     * @param rrMotorCANID  CAN ID for the right rear drive motor
     * @param trackWidth    Track width of the drive wheels
     * @param wheelDiameter Diameter of the drive wheels
     * @param gearRatio     Gear ratio between the motor and wheels
     */
    public DifferentialDrive(int lfMotorCANID, int lrMotorCANID, int rfMotorCANID, int rrMotorCANID, Distance trackWidth,
            Distance wheelDiameter, double gearRatio) {
        // Initialize variables
        lfMotor = new TalonFX(lfMotorCANID);
        lrMotor = new TalonFX(lrMotorCANID);
        rfMotor = new TalonFX(rfMotorCANID);
        rrMotor = new TalonFX(rrMotorCANID);

        navx = new AHRS(NavXComType.kMXP_SPI);

        kinematics = new DifferentialDriveKinematics(trackWidth);
        poseEst = new DifferentialDrivePoseEstimator(kinematics, new Rotation2d(), 0, 0, new Pose2d());

        wheelCircunfrance = wheelDiameter.times(Math.PI);

        // Configure Motors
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

        lfMotor.getConfigurator().apply(motorConfig);
        lrMotor.setControl(new Follower(lrMotorCANID, MotorAlignmentValue.Aligned));

        motorConfig.MotorOutput
                .withInverted(InvertedValue.CounterClockwise_Positive);

        rfMotor.getConfigurator().apply(motorConfig);
        rrMotor.setControl(new Follower(rrMotorCANID, MotorAlignmentValue.Aligned));
    }

    /**
     * Sets the drive wheel speeds
     * @param left      left drive speed
     * @param right     right drive speed
     */
    public void setSpeeds(LinearVelocity left, LinearVelocity right) {
        lVelRequest.withVelocity(left.in(MetersPerSecond) / wheelCircunfrance.in(Meters));
        rVelRequest.withVelocity(right.in(MetersPerSecond) / wheelCircunfrance.in(Meters));
    }
    
    /**
     * Sets the wheel speeds from a chassis speeds object
     * 
     * @param speeds
     */
    public void setSpeeds(ChassisSpeeds speeds) {
        var wheelSpeeds = kinematics.toWheelSpeeds(speeds);

        lWheelSpeed.mut_replace(wheelSpeeds.leftMetersPerSecond, MetersPerSecond);
        rWheelSpeed.mut_replace(wheelSpeeds.rightMetersPerSecond, MetersPerSecond);

        setSpeeds(lWheelSpeed, rWheelSpeed);
    }

    /**
     * Gets the current wheel speeds.
     * 
     * @return the current wheel speeds. Units are in MetersPerSecond
     */
    public ChassisSpeeds getChassisSpeeds() {
        return kinematics.toChassisSpeeds(getWheelSpeeds());
    }

    /**
     * Gets the current wheel speeds.
     * 
     * @return the current wheel speeds. Units are in MetersPerSecond
     */
    public DifferentialDriveWheelSpeeds getWheelSpeeds() {
        return new DifferentialDriveWheelSpeeds(
                lfMotor.getVelocity().getValue().in(RotationsPerSecond) * wheelCircunfrance.in(Meters),
                rfMotor.getVelocity().getValue().in(RotationsPerSecond) * wheelCircunfrance.in(Meters));
    }

    /**
     * Gets the current wheel speeds.
     * 
     * @return the current wheel speeds. Units are in MetersPerSecond
     */
    public DifferentialDriveWheelPositions getWheelPositions() {
        return new DifferentialDriveWheelPositions(
                lfMotor.getPosition().getValue().in(Rotations) * wheelCircunfrance.in(Meters),
                rfMotor.getPosition().getValue().in(Rotations) * wheelCircunfrance.in(Meters));
    }

    /**
     * Gets the current robot pose
     * 
     * @return the current robot pose. Linear units are in meters.
     */
    public Pose2d getPose() {
        return poseEst.getEstimatedPosition();
    }

    /**
     * Sets a new current robot pose
     * 
     * @param pose new current robot pose. Linear units should be in meters.
     */
    public void resetPose(Pose2d pose) {
        poseEst.resetPose(pose);
    }

    /**
     * Adds a new vision measurement to the pose estimate
     * 
     * @param pose      pose estimated by vision
     * @param timestamp timestamp in seconds the image was captured
     * @param std       standard deviation for the estimated pose
     */
    public void addVisionMeasurement(Pose2d pose, double timestamp, Vector<N3> std) {
        poseEst.addVisionMeasurement(pose, timestamp, std);
    }

    /**
     * Update the pose estimation
     */
    @Override
    public void periodic() {
        poseEst.update(navx.getRotation2d(), getWheelPositions());
    }

    /**
     * Gets a command to control the drive wheel speeds from suppliers
     * @param left  supplier for the left drive speeds
     * @param right supplier for the right drive speeds
     * @return a command to control the drive wheel speeds from suppliers
     */
    public Command setSpeedCmd(Supplier<LinearVelocity> left, Supplier<LinearVelocity> right) {
        return this.runEnd(
            ()->setSpeeds(left.get(), right.get()), 
            ()->setSpeeds(MetersPerSecond.zero(), MetersPerSecond.zero()));
    }
}
