package frc.robot.Subsystems;

import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;

public class SimSparkMaxSwerveModule extends SparkMaxSwerveModule {
    private final DCMotorSim driveSim;
    private final DCMotorSim steerSim;
    private final SparkMaxSim driveSparkSim;
    private final SparkMaxSim steerSparkSim;

    public SimSparkMaxSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        super(driveMotorID, steerMotorID, encoderID);

        DCMotor driveMotorModel = DCMotor.getNEO(1);
        double driveGearing = 1.0 / Constants.Modules.ScrappyDriveGearRatio;
        driveSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(driveMotorModel, Constants.Modules.SimDriveMOIKgM2, driveGearing),
            driveMotorModel
        );

        DCMotor steerMotorModel = DCMotor.getNEO(1);
        double steerGearing = 1.0 / Constants.Modules.ScrappySteerGearRatio;
        steerSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(steerMotorModel, Constants.Modules.SimSteerMOIKgM2, steerGearing),
            steerMotorModel
        );

        driveSparkSim = new SparkMaxSim(driveMotor, driveMotorModel);
        steerSparkSim = new SparkMaxSim(steerMotor, steerMotorModel);
    }

    @Override
    public void simulationPeriodic() {
        double batteryVolts = RobotController.getBatteryVoltage();
        var encoderSimState = moduleEncoder.getSimState();
        encoderSimState.setSupplyVoltage(batteryVolts);

        driveSim.setInputVoltage(driveSparkSim.getAppliedOutput() * batteryVolts);
        steerSim.setInputVoltage(steerSparkSim.getAppliedOutput() * batteryVolts);
        driveSim.update(0.02);
        steerSim.update(0.02);

        double driveVelocityMPS = (driveSim.getAngularVelocityRPM() / 60.0) * Constants.Modules.ScrappyWheelCircumferenceMeters;
        driveSparkSim.iterate(driveVelocityMPS, batteryVolts, 0.02);

        double steerMechRPM = steerSim.getAngularVelocityRPM();
        steerSparkSim.iterate(steerMechRPM, batteryVolts, 0.02);

        encoderSimState.setRawPosition(steerSim.getAngularPositionRotations());
        encoderSimState.setVelocity(steerMechRPM / 60.0);
    }
}
