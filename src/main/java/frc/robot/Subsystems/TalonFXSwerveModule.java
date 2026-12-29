package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Elastic;
import frc.robot.Utils;

public class TalonFXSwerveModule extends SubsystemBase implements SwerveModule {
    protected final TalonFX driveMotor;
    private final int encoderID;
    protected final TalonFX steerMotor;
    protected final CANcoder moduleEncoder;

    private final MotionMagicVoltage steerMotionMagicRequest = new MotionMagicVoltage(0);
    private final VoltageOut driveVoltageRequest = new VoltageOut(0);

    private final StatusSignal<Angle> drivePosition;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveVoltage;
    private final StatusSignal<Angle> encoderPosition;
    private final StatusSignal<Angle> encoderAbsolutePosition;
    private final StatusSignal<AngularVelocity> encoderVelocity;

    private final Alert driveMotorAlert;
    private final Alert steerMotorAlert;
    private final Alert encoderAlert;
    private final String swerveRotationName;

    public TalonFXSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        this.encoderID = encoderID;

        driveMotorAlert = new Alert("Lost module " + encoderID + " drive motor (" + driveMotorID + ")", AlertType.kError);
        steerMotorAlert = new Alert("Lost module " + encoderID + " steer motor (" + steerMotorID + ")", AlertType.kError);
        encoderAlert = new Alert("Lost module " + encoderID + " encoder (" + encoderID + ")", AlertType.kError);
        swerveRotationName = "Swerve " + encoderID + " rotation";

        // Module CANcoder
        moduleEncoder = new CANcoder(encoderID, Constants.AnyCanivoreCANBus);
        var steerEncoderConfig = new CANcoderConfiguration();
        if (moduleEncoder.getConfigurator().refresh(steerEncoderConfig).isOK()) {
            steerEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
            moduleEncoder.getConfigurator().apply(steerEncoderConfig);
        }

        // Drive TalonFX
        driveMotor = new TalonFX(driveMotorID, Constants.AnyCanivoreCANBus);
        var driveMotorConfig = new TalonFXConfiguration();
        driveMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        driveMotorConfig.CurrentLimits.SupplyCurrentLimit = Constants.Modules.DriveMotorsHighSupplyCurrentLimit;
        driveMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = Constants.Modules.DriveMotorsLowSupplyCurrentLimit;
        driveMotorConfig.CurrentLimits.SupplyCurrentLowerTime = Constants.Modules.DriveMotorsHighSupplyCurrentSeconds;
        driveMotorConfig.Feedback.SensorToMechanismRatio = Constants.Modules.MainDriveSensorToMechanismRatio;
        driveMotorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        driveMotor.getConfigurator().apply(driveMotorConfig);
        driveMotor.setPosition(0);

        // Steer TalonFX: automatically select FusedCANcoder when Pro-licensed, RemoteCANcoder otherwise
        steerMotor = new TalonFX(steerMotorID, Constants.AnyCanivoreCANBus);
        boolean isProLicensed = steerMotor.getIsProLicensed().waitForUpdate(0.1).getValue();
        FeedbackSensorSourceValue steerFeedbackSource = isProLicensed
            ? FeedbackSensorSourceValue.FusedCANcoder
            : FeedbackSensorSourceValue.RemoteCANcoder;

        var steerMotorConfig = new TalonFXConfiguration();
        steerMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        steerMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        steerMotorConfig.CurrentLimits.SupplyCurrentLimit = Constants.Modules.SteerMotorsSupplyCurrentLimit;
        steerMotorConfig.Feedback.FeedbackRemoteSensorID = encoderID;
        steerMotorConfig.Feedback.FeedbackSensorSource = steerFeedbackSource;
        steerMotorConfig.Feedback.RotorToSensorRatio = Constants.Modules.MainSteerRotorToSensorRatio;
        steerMotorConfig.Feedback.SensorToMechanismRatio = Constants.Modules.MainSteerSensorToMechanismRatio;
        steerMotorConfig.ClosedLoopGeneral.ContinuousWrap = true;
        steerMotorConfig.Slot0.kP = Constants.Modules.MainSteerKP;
        steerMotorConfig.Slot0.kI = Constants.Modules.MainSteerKI;
        steerMotorConfig.Slot0.kD = Constants.Modules.MainSteerKD;
        steerMotorConfig.Slot0.kV = Constants.Modules.MainSteerKV;
        steerMotorConfig.MotionMagic.MotionMagicCruiseVelocity = Constants.Modules.MainMotionMagicCruiseVelocityRPS;
        steerMotorConfig.MotionMagic.MotionMagicAcceleration = Constants.Modules.MainMotionMagicAccelerationRPS2;
        steerMotor.getConfigurator().apply(steerMotorConfig);

        // Cache StatusSignals, set high refresh rates, and optimize CAN bus utilization (defaults others to 4 Hz)
        drivePosition = driveMotor.getPosition(false);
        driveVelocity = driveMotor.getVelocity(false);
        driveVoltage = driveMotor.getMotorVoltage(false);
        encoderPosition = moduleEncoder.getPosition(false);
        encoderAbsolutePosition = moduleEncoder.getAbsolutePosition(false);
        encoderVelocity = moduleEncoder.getVelocity(false);

        double odometryHz = RobotBase.isSimulation() ? 50.0 : Constants.OdometrySignalFrequencyHz;
        BaseStatusSignal.setUpdateFrequencyForAll(
            odometryHz,
            drivePosition,
            driveVelocity,
            encoderPosition,
            encoderAbsolutePosition,
            encoderVelocity
        );
        driveVoltage.setUpdateFrequency(Constants.TelemetrySignalFrequencyHz);
        ParentDevice.optimizeBusUtilizationForAll(driveMotor, steerMotor, moduleEncoder);

        setName(getModuleName());
        SmartDashboard.putData(this);
    }

    @Override
    public String getModuleName() {
        return "Module" + encoderID;
    }

    @Override
    public void setTargetState(SwerveModuleState targetState) {
        Rotation2d currentAngle = Rotation2d.fromRotations(getModuleAngRotations());
        if (Math.abs(targetState.speedMetersPerSecond) >= 0.01) {
            targetState.optimize(currentAngle);
        }
        targetState.cosineScale(currentAngle);

        steerMotor.setControl(steerMotionMagicRequest.withPosition(targetState.angle.getRotations()));

        double clampedOutput = MathUtil.clamp(targetState.speedMetersPerSecond / Constants.AttainableMaxModuleSpeedMPS, -1.0, 1.0);
        driveMotor.setControl(driveVoltageRequest.withOutput(clampedOutput * Constants.DutyCycleToVoltage));
    }

    @Override
    public void setDriveVoltage(double volts) {
        steerMotor.setControl(steerMotionMagicRequest.withPosition(0.0));
        driveMotor.setControl(driveVoltageRequest.withOutput(volts));
    }

    @Override
    public double getDriveVoltage() {
        return driveVoltage.getValueAsDouble();
    }

    @Override
    public Command calibrate() {
        return runOnce(() -> {
            double adjustedEncoderValue = encoderAbsolutePosition.refresh().getValueAsDouble();
            var steerEncoderConfig = new CANcoderConfiguration();
            StatusCode refreshStatus = moduleEncoder.getConfigurator().refresh(steerEncoderConfig);
            if (!refreshStatus.isOK()) {
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.ERROR,
                    "Calibration Failed",
                    "Module " + encoderID + " config refresh failed (" + refreshStatus + ")"
                ));
                return;
            }
            double offset = steerEncoderConfig.MagnetSensor.MagnetOffset;
            double rawEncoderValue = adjustedEncoderValue - offset;

            // Wrap into [-0.5, 0.5) so MagnetOffset is guaranteed within Phoenix 6's [-1.0, 1.0] bounds
            steerEncoderConfig.MagnetSensor.MagnetOffset = Utils.wrapHalfRotation(-rawEncoderValue);
            StatusCode applyStatus = moduleEncoder.getConfigurator().apply(steerEncoderConfig);

            encoderAbsolutePosition.waitForUpdate(0.1);
            double newZero = Utils.wrapHalfRotation(encoderAbsolutePosition.waitForUpdate(0.1).getValueAsDouble());

            if (applyStatus.isOK() && Math.abs(newZero) < 0.01) {
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.INFO,
                    "Swerve Calibrated",
                    "Module " + encoderID + " calibrated"
                ));
            } else {
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.ERROR,
                    "Calibration Failed",
                    "Module " + encoderID + " (status=" + applyStatus + ", read=" + newZero + ")"
                ));
            }
        }).ignoringDisable(true).withName("Calibrate");
    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(
            drivePosition,
            driveVelocity,
            driveVoltage,
            encoderPosition,
            encoderAbsolutePosition,
            encoderVelocity
        );
        driveMotorAlert.set(!driveMotor.isConnected());
        steerMotorAlert.set(!steerMotor.isConnected());
        encoderAlert.set(!moduleEncoder.isConnected());
    }

    @Override
    public double getModuleAngRotations() {
        return Utils.wrapHalfRotation(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(encoderAbsolutePosition, encoderVelocity)
        );
    }

    @Override
    public SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(drivePosition, driveVelocity),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }

    @Override
    public SwerveModuleState getModuleState() {
        return new SwerveModuleState(
            driveVelocity.getValueAsDouble(),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addDoubleProperty(swerveRotationName, this::getModuleAngRotations, null);
    }
}
