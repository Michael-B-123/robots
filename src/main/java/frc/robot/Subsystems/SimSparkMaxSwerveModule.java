package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

public class SimSparkMaxSwerveModule extends SparkMaxSwerveModule {
    private final SparkMaxSim driveSparkSim;
    private final SparkMaxSim steerSparkSim;

    public SimSparkMaxSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        super(driveMotorID, steerMotorID, encoderID);

        DCMotor driveMotorModel = DCMotor.getNEO(1);
        DCMotor steerMotorModel = DCMotor.getNEO(1);
        driveSparkSim = new SparkMaxSim(driveMotor, driveMotorModel);
        steerSparkSim = new SparkMaxSim(steerMotor, steerMotorModel);
    }

    public void attachSimulation(SwerveModuleSimulation moduleSim) {
        double dtSeconds = SimulatedArena.getSimulationDt().in(Seconds);
        double wheelRadiusMeters = Constants.Modules.ScrappyWheelDiameterMeters / 2.0;

        moduleSim.useDriveMotorController(new SimulatedMotorController() {
            @Override
            public Voltage updateControlSignal(
                Angle mechanismAngle,
                AngularVelocity mechanismVelocity,
                Angle encoderAngle,
                AngularVelocity encoderVelocity
            ) {
                double batteryVolts = Constants.Drivetrain.getSimBatteryVoltageVolts();
                double driveVelocityMPS = mechanismVelocity.in(RadiansPerSecond) * wheelRadiusMeters;
                driveSparkSim.iterate(driveVelocityMPS, batteryVolts, dtSeconds);
                if (Constants.Drivetrain.isSimBatteryBrownedOut()) {
                    return Volts.of(0.0);
                }
                return Volts.of(driveSparkSim.getAppliedOutput() * batteryVolts);
            }
        });

        moduleSim.useSteerMotorController(new SimulatedMotorController() {
            @Override
            public Voltage updateControlSignal(
                Angle mechanismAngle,
                AngularVelocity mechanismVelocity,
                Angle encoderAngle,
                AngularVelocity encoderVelocity
            ) {
                double batteryVolts = Constants.Drivetrain.getSimBatteryVoltageVolts();
                double steerMechRPM = mechanismVelocity.in(RPM);
                steerSparkSim.iterate(steerMechRPM, batteryVolts, dtSeconds);

                var encoderSimState = moduleEncoder.getSimState();
                encoderSimState.setSupplyVoltage(batteryVolts);
                encoderSimState.setRawPosition(mechanismAngle.in(Rotations));
                encoderSimState.setVelocity(mechanismVelocity.in(RotationsPerSecond));
                if (Constants.Drivetrain.isSimBatteryBrownedOut()) {
                    return Volts.of(0.0);
                }
                return Volts.of(steerSparkSim.getAppliedOutput() * batteryVolts);
            }
        });
    }
}
