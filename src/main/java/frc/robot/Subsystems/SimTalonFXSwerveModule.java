package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedBattery;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;

public class SimTalonFXSwerveModule extends TalonFXSwerveModule {
    public SimTalonFXSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        super(driveMotorID, steerMotorID, encoderID);
        driveMotor.getSimState().Orientation = ChassisReference.Clockwise_Positive;
        steerMotor.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
        steerMotor.getSimState().setMotorType(TalonFXSimState.MotorType.KrakenX44);
        moduleEncoder.getSimState().Orientation = ChassisReference.CounterClockwise_Positive;
    }

    public void attachSimulation(SwerveModuleSimulation moduleSim) {
        moduleSim.useDriveMotorController(new SimulatedMotorController() {
            @Override
            public Voltage updateControlSignal(
                Angle mechanismAngle,
                AngularVelocity mechanismVelocity,
                Angle encoderAngle,
                AngularVelocity encoderVelocity
            ) {
                var driveSimState = driveMotor.getSimState();
                driveSimState.setSupplyVoltage(SimulatedBattery.getBatteryVoltage());
                driveSimState.setRawRotorPosition(encoderAngle.in(Rotations));
                driveSimState.setRotorVelocity(encoderVelocity.in(RotationsPerSecond));
                return Volts.of(driveSimState.getMotorVoltage());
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
                var steerSimState = steerMotor.getSimState();
                var encoderSimState = moduleEncoder.getSimState();
                Voltage batteryVoltage = SimulatedBattery.getBatteryVoltage();
                steerSimState.setSupplyVoltage(batteryVoltage);
                encoderSimState.setSupplyVoltage(batteryVoltage);

                steerSimState.setRawRotorPosition(encoderAngle.in(Rotations));
                steerSimState.setRotorVelocity(encoderVelocity.in(RotationsPerSecond));
                encoderSimState.setRawPosition(mechanismAngle.in(Rotations));
                encoderSimState.setVelocity(mechanismVelocity.in(RotationsPerSecond));
                return Volts.of(steerSimState.getMotorVoltage());
            }
        });
    }
}
