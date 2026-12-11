package frc.robot.Subsystems;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

public class SimTalonFXSwerveModule extends TalonFXSwerveModule {
    private final DCMotorSim driveSim;
    private final DCMotorSim steerSim;

    public SimTalonFXSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        super(driveMotorID, steerMotorID, encoderID);

        DCMotor driveMotorModel = DCMotor.getKrakenX60(1);
        double driveGearing = 1.0 / Constants.Modules.MainDriveGearRatio;
        driveSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(driveMotorModel, Constants.Modules.SimDriveMOIKgM2, driveGearing),
            driveMotorModel
        );

        DCMotor steerMotorModel = DCMotor.getKrakenX44(1);
        steerSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(steerMotorModel, Constants.Modules.SimSteerMOIKgM2, Constants.Modules.MainSteerRotorToSensorRatio),
            steerMotorModel
        );
    }

    @Override
    public void simulationPeriodic() {
        double batteryVolts = RobotController.getBatteryVoltage();
        var driveSimState = driveMotor.getSimState();
        var steerSimState = steerMotor.getSimState();
        var encoderSimState = moduleEncoder.getSimState();

        driveSimState.setSupplyVoltage(batteryVolts);
        steerSimState.setSupplyVoltage(batteryVolts);
        encoderSimState.setSupplyVoltage(batteryVolts);

        driveSim.setInputVoltage(driveSimState.getMotorVoltage());
        steerSim.setInputVoltage(steerSimState.getMotorVoltage());
        driveSim.update(0.02);
        steerSim.update(0.02);

        double driveGearing = 1.0 / Constants.Modules.MainDriveGearRatio;
        driveSimState.setRawRotorPosition(driveSim.getAngularPositionRotations() * driveGearing);
        driveSimState.setRotorVelocity((driveSim.getAngularVelocityRPM() / 60.0) * driveGearing);

        double steerRotations = steerSim.getAngularPositionRotations();
        double steerRPS = steerSim.getAngularVelocityRPM() / 60.0;
        steerSimState.setRawRotorPosition(steerRotations * Constants.Modules.MainSteerRotorToSensorRatio);
        steerSimState.setRotorVelocity(steerRPS * Constants.Modules.MainSteerRotorToSensorRatio);
        encoderSimState.setRawPosition(steerRotations);
        encoderSimState.setVelocity(steerRPS);
    }
}
