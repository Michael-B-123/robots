package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.List;

public interface SwerveModule extends Subsystem {
    String getModuleName();
    void setTargetState(SwerveModuleState targetState);
    void setDriveVoltage(double volts);
    double getDriveVoltage();
    Command calibrate();
    double getModuleAngRotations();
    SwerveModulePosition getModulePosition();
    SwerveModuleState getModuleState();
    List<BaseStatusSignal> getCtreSignals();
}
