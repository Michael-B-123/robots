package frc.robot.Subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Elastic;
import frc.robot.Utils;

public class SparkMaxSwerveModule extends SubsystemBase implements SwerveModule {
    protected final SparkMax driveMotor;
    private final int driveMotorID;
    private final RelativeEncoder driveMotorEncoder;

    protected final SparkMax steerMotor;
    private final RelativeEncoder steerMotorEncoder;
    private final SparkClosedLoopController steerController;

    private final int encoderID;
    protected final CANcoder moduleEncoder;
    private final StatusSignal<Angle> encoderAbsolutePosition;
    private final StatusSignal<AngularVelocity> encoderVelocity;

    private final Alert driveErrorAlert;
    private final Alert steerErrorAlert;
    private final Alert driveFaultAlert;
    private final Alert steerFaultAlert;
    private final Alert encoderAlert;
    private final String swerveRotationName;

    public SparkMaxSwerveModule(int driveMotorID, int steerMotorID, int encoderID) {
        this.driveMotorID = driveMotorID;
        this.encoderID = encoderID;

        driveErrorAlert = new Alert("Scrappy module " + encoderID + " drive SparkMax (" + driveMotorID + ") REVLib error", AlertType.kError);
        steerErrorAlert = new Alert("Scrappy module " + encoderID + " steer SparkMax (" + steerMotorID + ") REVLib error", AlertType.kError);
        driveFaultAlert = new Alert("Scrappy module " + encoderID + " drive SparkMax (" + driveMotorID + ") active fault", AlertType.kWarning);
        steerFaultAlert = new Alert("Scrappy module " + encoderID + " steer SparkMax (" + steerMotorID + ") active fault", AlertType.kWarning);
        encoderAlert = new Alert("Scrappy module " + encoderID + " CANcoder (" + encoderID + ") disconnected", AlertType.kError);
        swerveRotationName = "Swerve " + encoderID + " rotation";

        moduleEncoder = new CANcoder(encoderID, Constants.RioCANBus);
        var steerEncoderConfig = new CANcoderConfiguration();
        if (moduleEncoder.getConfigurator().refresh(steerEncoderConfig).isOK()) {
            steerEncoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
            moduleEncoder.getConfigurator().apply(steerEncoderConfig);
        }

        encoderAbsolutePosition = moduleEncoder.getAbsolutePosition(false);
        encoderVelocity = moduleEncoder.getVelocity(false);
        double odometryHz = RobotBase.isSimulation() ? 50.0 : Constants.RioOdometrySignalFrequencyHz;
        BaseStatusSignal.setUpdateFrequencyForAll(
            odometryHz,
            encoderAbsolutePosition,
            encoderVelocity
        );
        moduleEncoder.optimizeBusUtilization();

        // Drive SparkMax
        driveMotor = new SparkMax(driveMotorID, MotorType.kBrushless);
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig.inverted(true);
        driveConfig.smartCurrentLimit(40);
        driveConfig.idleMode(IdleMode.kBrake);
        driveConfig.encoder
            .positionConversionFactor(Constants.Modules.ScrappyDrivePositionConversionFactor)
            .velocityConversionFactor(Constants.Modules.ScrappyDriveVelocityConversionFactor);
        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        driveMotorEncoder = driveMotor.getEncoder();

        // Steer SparkMax with onboard MAXMotion position profile (continuous targets relative to encoder position)
        steerMotor = new SparkMax(steerMotorID, MotorType.kBrushless);
        SparkMaxConfig steerConfig = new SparkMaxConfig();
        steerConfig.inverted(true);
        steerConfig.idleMode(IdleMode.kBrake);
        steerConfig.smartCurrentLimit(20);
        steerConfig.encoder
            .positionConversionFactor(Constants.Modules.ScrappySteerPositionConversionFactor)
            .velocityConversionFactor(Constants.Modules.ScrappySteerVelocityConversionFactor);
        steerConfig.closedLoop
            .pid(Constants.Modules.ScrappySteerKP, Constants.Modules.ScrappySteerKI, Constants.Modules.ScrappySteerKD);
        steerConfig.closedLoop.feedForward.kV(Constants.Modules.ScrappySteerKV);
        steerConfig.closedLoop.maxMotion
            .cruiseVelocity(Constants.Modules.ScrappyMaxMotionCruiseVelocityRPM)
            .maxAcceleration(Constants.Modules.ScrappyMaxMotionMaxAccelRPMPerSec)
            .allowedProfileError(Constants.Modules.ScrappyMaxMotionAllowedErrorRot);
        steerMotor.configure(steerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        steerMotorEncoder = steerMotor.getEncoder();
        steerController = steerMotor.getClosedLoopController();

        double initialRotations = encoderAbsolutePosition.waitForUpdate(0.1).getValueAsDouble();
        steerMotorEncoder.setPosition(initialRotations);
        steerController.setSetpoint(initialRotations, ControlType.kMAXMotionPositionControl);

        setName(getModuleName());
        SmartDashboard.putData(this);
    }

    @Override
    public String getModuleName() {
        return "Module" + encoderID;
    }

    private double getContinuousSteerSetpoint(double targetRotations) {
        double currentRelRotations = steerMotorEncoder.getPosition();
        return currentRelRotations + Utils.wrapHalfRotation(targetRotations - currentRelRotations);
    }

    @Override
    public void setTargetState(SwerveModuleState targetState) {
        Rotation2d currentAngle = Rotation2d.fromRotations(getModuleAngRotations());
        if (Math.abs(targetState.speedMetersPerSecond) >= 0.01) {
            targetState.optimize(currentAngle);
        }
        targetState.cosineScale(currentAngle);

        steerController.setSetpoint(
            getContinuousSteerSetpoint(targetState.angle.getRotations()),
            ControlType.kMAXMotionPositionControl
        );

        double clampedSpeed = MathUtil.clamp(targetState.speedMetersPerSecond / Constants.AttainableMaxModuleSpeedMPS, -1.0, 1.0);
        driveMotor.setVoltage(clampedSpeed * Constants.DutyCycleToVoltage);
    }

    @Override
    public void setDriveVoltage(double volts) {
        steerController.setSetpoint(getContinuousSteerSetpoint(0.0), ControlType.kMAXMotionPositionControl);
        driveMotor.setVoltage(volts);
    }

    @Override
    public double getDriveVoltage() {
        return driveMotor.getAppliedOutput() * driveMotor.getBusVoltage();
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
                    "Scrappy module " + encoderID + " config refresh failed (" + refreshStatus + ")"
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
            steerMotorEncoder.setPosition(newZero);
            steerController.setSetpoint(newZero, ControlType.kMAXMotionPositionControl);

            if (applyStatus.isOK() && Math.abs(newZero) < 0.01) {
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.INFO,
                    "Swerve Calibrated",
                    "Scrappy module " + encoderID + " calibrated"
                ));
            } else {
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.ERROR,
                    "Calibration Failed",
                    "Scrappy module " + encoderID + " (status=" + applyStatus + ", read=" + newZero + ")"
                ));
            }
        }).ignoringDisable(true).withName("Calibrate");
    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(encoderAbsolutePosition, encoderVelocity);

        // Re-sync NEO steer encoder to CANcoder while disabled to heal boot-order races or backlash drift
        if (DriverStation.isDisabled() && moduleEncoder.isConnected()) {
            double absRot = getModuleAngRotations();
            double relRot = Utils.wrapHalfRotation(steerMotorEncoder.getPosition());
            if (Math.abs(Utils.wrapHalfRotation(absRot - relRot)) > 0.01) {
                steerMotorEncoder.setPosition(absRot);
                steerController.setSetpoint(absRot, ControlType.kMAXMotionPositionControl);
            }
        }

        // Error-only Spark Max health checks (no voltage heuristics)
        driveErrorAlert.set(driveMotor.getLastError() != REVLibError.kOk);
        steerErrorAlert.set(steerMotor.getLastError() != REVLibError.kOk);
        driveFaultAlert.set(driveMotor.hasActiveFault());
        steerFaultAlert.set(steerMotor.hasActiveFault());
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
            driveMotorEncoder.getPosition(),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }

    @Override
    public SwerveModuleState getModuleState() {
        return new SwerveModuleState(
            driveMotorEncoder.getVelocity(),
            Rotation2d.fromRotations(getModuleAngRotations())
        );
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addDoubleProperty(swerveRotationName, this::getModuleAngRotations, null);
    }
}
