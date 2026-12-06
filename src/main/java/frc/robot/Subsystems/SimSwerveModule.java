package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.List;

public class SimSwerveModule extends SubsystemBase implements SwerveModule {
    private final int moduleIndex;
    private SwerveModuleState currentState = new SwerveModuleState();
    private double distanceMeters = 0.0;
    private double driveVoltage = 0.0;

    public SimSwerveModule(int moduleIndex) {
        this.moduleIndex = moduleIndex;
    }

    @Override
    public String getModuleName() {
        return "SimModule" + moduleIndex;
    }

    @Override
    public void setTargetState(SwerveModuleState targetState) {
        targetState.optimize(currentState.angle);
        targetState.cosineScale(currentState.angle);
        double clampedSpeed = MathUtil.clamp(
            targetState.speedMetersPerSecond,
            -Constants.attainableMaxModuleSpeedMPS,
            Constants.attainableMaxModuleSpeedMPS
        );
        currentState = new SwerveModuleState(clampedSpeed, targetState.angle);
        driveVoltage = (clampedSpeed / Constants.attainableMaxModuleSpeedMPS) * Constants.DutyCycleToVoltage;
    }

    @Override
    public void setDriveVoltage(double volts) {
        driveVoltage = MathUtil.clamp(volts, -Constants.DutyCycleToVoltage, Constants.DutyCycleToVoltage);
        double speed = (driveVoltage / Constants.DutyCycleToVoltage) * Constants.attainableMaxModuleSpeedMPS;
        currentState = new SwerveModuleState(speed, new Rotation2d());
    }

    @Override
    public double getDriveVoltage() {
        return driveVoltage;
    }

    @Override
    public Command calibrate() {
        return Commands.none().ignoringDisable(true).withName("Calibrate");
    }

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            currentState = new SwerveModuleState(0.0, currentState.angle);
            driveVoltage = 0.0;
        }
        distanceMeters += currentState.speedMetersPerSecond * 0.02;
    }

    @Override
    public double getModuleAngRotations() {
        return currentState.angle.getRotations();
    }

    @Override
    public SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(distanceMeters, currentState.angle);
    }

    @Override
    public SwerveModuleState getModuleState() {
        return currentState;
    }

    @Override
    public List<BaseStatusSignal> getCtreSignals() {
        return List.of();
    }
}
