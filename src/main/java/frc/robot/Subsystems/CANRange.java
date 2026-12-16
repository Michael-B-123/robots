package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.signals.UpdateModeValue;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.Utils;

public class CANRange {
    private final CANrange canRange;
    private final StatusSignal<Distance> distance;
    private final StatusSignal<Boolean> detected;
    private boolean crashAvoidance;

    public CANRange() {
        canRange = new CANrange(Constants.CANRange.ID, Constants.AnyCanivoreCANBus);
        CANrangeConfiguration config = new CANrangeConfiguration();
        config.ToFParams.UpdateMode = UpdateModeValue.LongRangeUserFreq;
        config.ToFParams.UpdateFrequency = Constants.TelemetrySignalFrequencyHz;
        config.ProximityParams.MinSignalStrengthForValidMeasurement = Constants.CANRange.MinSignalStrength;
        config.ProximityParams.ProximityThreshold = Constants.CANRange.ProximityThreshold;
        config.ProximityParams.ProximityHysteresis = Constants.CANRange.ProximityHysteresis;
        canRange.getConfigurator().apply(config);

        if (RobotBase.isSimulation()) {
            canRange.getSimState().setDistance(10.0);
        }

        distance = canRange.getDistance(false);
        detected = canRange.getIsDetected(false);
        BaseStatusSignal.setUpdateFrequencyForAll(Constants.TelemetrySignalFrequencyHz, distance, detected);
        canRange.optimizeBusUtilization();

        SmartDashboard.putBoolean("Crash avoidance", false);
    }

    public void update() {
        BaseStatusSignal.refreshAll(distance, detected);

        crashAvoidance = SmartDashboard.getBoolean("Crash avoidance", false);
        double distanceMeters = distance.getValueAsDouble();
        SmartDashboard.putBoolean("CANRange proximity", detected.getValue());
        SmartDashboard.putNumber("CANRange distance", Utils.roundToPlaces(distanceMeters, 2));
        SmartDashboard.putNumber(
            "CANRange distance to center",
            Utils.roundToPlaces(distanceMeters + Constants.CANRange.ToCenterMeters, 2)
        );
    }

    public boolean isDetected() {
        return detected.getValue();
    }

    public boolean isCrashAvoidanceTriggered() {
        return crashAvoidance && detected.getValue();
    }

    public double getDistanceMeters() {
        return distance.getValueAsDouble();
    }
}
