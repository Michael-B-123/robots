package frc.robot.Subsystems;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.wpilibj2.command.Commands.parallel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Commands.DriveFieldRelative;
import frc.robot.Constants;
import frc.robot.Elastic;
import frc.robot.Utils;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;

public class Drivetrain extends SubsystemBase {
    private final Pigeon2 IMU;
    private final StatusSignal<Angle> pigeonYaw;
    private final StatusSignal<AngularVelocity> pigeonYawRate;

    private final CANRange canRange;

    public final SwerveModule[] modules;
    private final Rotation2d[] lastModuleAngles;
    private final SwerveDriveKinematics kinematics;

    private final PIDController visionForwardBackController = new PIDController(
        Constants.Drivetrain.TranslationKP, 0, Constants.Drivetrain.AimTranslationKD
    );
    private final PIDController visionSidewaysController = new PIDController(
        Constants.Drivetrain.TranslationKP, 0, Constants.Drivetrain.AimTranslationKD
    );
    private final PIDController visionRotationsController = new PIDController(
        Constants.Drivetrain.RotationKP, 0, Constants.Drivetrain.AimRotationKD
    );

    private final SwerveDrivePoseEstimator poseEstimator;
    private final SwerveDriveSimulation driveSim;
    private final Vision vision = new Vision();
    private boolean headingInitialized;
    private final Field2d field = new Field2d();

    private final Alert pigeonNotConnectedAlert = new Alert("Pigeon disconnected!", AlertType.kError);
    private final Alert pathPlannerConfigAlert = new Alert("PathPlanner RobotConfig failed to load — autos disabled", AlertType.kError);
    private final SysIdRoutine driveSysIdRoutine;

    private final StructArrayPublisher<SwerveModuleState> measuredSwerveStatesPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Measured Swerve States", SwerveModuleState.struct)
            .publish();
    private final StructArrayPublisher<SwerveModuleState> desiredSwerveStatesPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Desired Swerve States", SwerveModuleState.struct)
            .publish();
    private final StructPublisher<ChassisSpeeds> measuredSpeedsPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("Measured Speeds", ChassisSpeeds.struct)
            .publish();
    private final DoublePublisher measuredVxPublisher =
        NetworkTableInstance.getDefault()
            .getDoubleTopic("Measured Speeds/vx")
            .publish();
    private final DoublePublisher measuredVyPublisher =
        NetworkTableInstance.getDefault()
            .getDoubleTopic("Measured Speeds/vy")
            .publish();
    private final DoublePublisher measuredOmegaPublisher =
        NetworkTableInstance.getDefault()
            .getDoubleTopic("Measured Speeds/omega")
            .publish();
    private final StructPublisher<ChassisSpeeds> desiredSpeedsPublisher =
        NetworkTableInstance.getDefault()
            .getStructTopic("Desired Speeds", ChassisSpeeds.struct)
            .publish();

    public Drivetrain(SwerveModule[] modules, CommandXboxController controller, CANRange canRange) {
        this.canRange = canRange;

        IMU = new Pigeon2(Constants.PigeonID, Constants.AnyCanivoreCANBus);
        pigeonYaw = IMU.getYaw(false);
        pigeonYawRate = IMU.getAngularVelocityZWorld(false);
        double odometryHz = RobotBase.isSimulation() ? 50.0 : Constants.OdometrySignalFrequencyHz;
        BaseStatusSignal.setUpdateFrequencyForAll(odometryHz, pigeonYaw, pigeonYawRate);
        IMU.optimizeBusUtilization();

        this.modules = modules;
        lastModuleAngles = new Rotation2d[modules.length];
        for (int i = 0; i < modules.length; i++) {
            lastModuleAngles[i] = new Rotation2d();
        }
        refreshCtreSignals();

        kinematics = new SwerveDriveKinematics(Constants.ModuleLocations);
        visionRotationsController.enableContinuousInput(-Math.PI, Math.PI);
        setDefaultCommand(new DriveFieldRelative(this, controller));

        Rotation2d initialGyro = getGyroscopeRotation();
        SwerveModulePosition[] initialPositions = getModulePositions();
        Pose2d initialPose = RobotBase.isSimulation() ? Constants.Drivetrain.SimInitialPose : new Pose2d();

        if (RobotBase.isSimulation()) {
            SimulatedArena.overrideInstance(new Arena2026Rebuilt(Constants.Drivetrain.SimAddRampColliders));
            driveSim = new SwerveDriveSimulation(Constants.Drivetrain.createDriveTrainSimConfig(), initialPose);
            SimulatedArena.getInstance().addDriveTrainSimulation(driveSim);
            for (int i = 0; i < modules.length; i++) {
                if (modules[i] instanceof SimTalonFXSwerveModule simTalon) {
                    simTalon.attachSimulation(driveSim.getModules()[i]);
                } else if (modules[i] instanceof SimSparkMaxSwerveModule simSpark) {
                    simSpark.attachSimulation(driveSim.getModules()[i]);
                }
            }
            vision.resetSimPose(initialPose);
        } else {
            driveSim = null;
        }

        poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            initialGyro,
            initialPositions,
            initialPose,
            VecBuilder.fill(
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.PositionStdDev,
                Constants.Drivetrain.Odometry.AngleStdDev
            ),
            VecBuilder.fill(999999, 999999, 999999)
        );

        driveSysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                Volts.of(7),
                null,
                null
            ),
            new SysIdRoutine.Mechanism(
                this::runDriveCharacterizationVolts,
                this::logDriveMotors,
                this
            )
        );

        SmartDashboard.putData("Field", field);
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> field.getObject("target pose").setPose(pose));
        PathPlannerLogging.setLogActivePathCallback((poses) -> field.getObject("path").setPoses(poses));

        SmartDashboard.putData(calibrate());
        SmartDashboard.putData(resetVisionFilter());
        SmartDashboard.putData("SysId/Quasistatic Forward", sysIdQuasistaticForward());
        SmartDashboard.putData("SysId/Quasistatic Reverse", sysIdQuasistaticReverse());
        SmartDashboard.putData("SysId/Dynamic Forward", sysIdDynamicForward());
        SmartDashboard.putData("SysId/Dynamic Reverse", sysIdDynamicReverse());
        SmartDashboard.putData(this);

        RobotConfig config = null;
        try {
            config = Constants.Drivetrain.getPathPlannerConfig();
        } catch (Exception e) {
            e.printStackTrace();
            try {
                config = RobotConfig.fromGUISettings();
            } catch (Exception guiException) {
                guiException.printStackTrace();
                pathPlannerConfigAlert.set(true);
                Elastic.sendNotification(new Elastic.Notification(
                    Elastic.NotificationLevel.ERROR,
                    "PathPlanner Config Failed",
                    "Code and GUI RobotConfig failed to load — autos disabled"
                ));
            }
        }

        if (config != null) {
            AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getChassisSpeed,
                (speeds, feedforwards) -> drive(speeds),
                new PPHolonomicDriveController(
                    new PIDConstants(Constants.Drivetrain.TranslationKP, 0, 0),
                    new PIDConstants(Constants.Drivetrain.RotationKP, 0, 0)
                ),
                config,
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this
            );
        }
    }

    private void refreshCtreSignals() {
        BaseStatusSignal.refreshAll(pigeonYaw, pigeonYawRate);
    }

    private void runDriveCharacterizationVolts(Voltage volts) {
        double outputVolts = volts.in(Volts);
        for (SwerveModule module : modules) {
            module.setDriveVoltage(outputVolts);
        }
    }

    private void logDriveMotors(SysIdRoutineLog log) {
        for (SwerveModule module : modules) {
            SwerveModulePosition pos = module.getModulePosition();
            SwerveModuleState state = module.getModuleState();
            log.motor(module.getModuleName())
                .voltage(Volts.of(module.getDriveVoltage()))
                .linearPosition(Meters.of(pos.distanceMeters))
                .linearVelocity(MetersPerSecond.of(state.speedMetersPerSecond));
        }
    }

    public Command sysIdQuasistaticForward() {
        return driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward).withName("SysId Quasistatic Fwd");
    }

    public Command sysIdQuasistaticReverse() {
        return driveSysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse).withName("SysId Quasistatic Rev");
    }

    public Command sysIdDynamicForward() {
        return driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kForward).withName("SysId Dynamic Fwd");
    }

    public Command sysIdDynamicReverse() {
        return driveSysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse).withName("SysId Dynamic Rev");
    }

    public Optional<Pose2d> getTargetPose(int tagId, Translation2d offset, Rotation2d theta) {
        Optional<Pose3d> tag = Constants.Drivetrain.FieldLayout.getTagPose(tagId);
        if (tag.isEmpty()) return Optional.empty();
        Pose2d targetPose = tag.get().toPose2d().transformBy(new Transform2d(offset.unaryMinus(), theta));
        return Optional.of(targetPose);
    }

    public Command aimAtTag(int tagId, Translation2d offset, Rotation2d theta) {
        return getTargetPose(tagId, offset, theta)
            .map(this::driveToPose)
            .orElse(Commands.none());
    }

    public Command driveToPose(Pose2d targetPose) {
        return run(() -> {
            Pose2d robotPose = getPose();
            double deadband = Constants.Drivetrain.AutoAimDeadband;

            double forwardVelocity = Utils.clampMagnitude(
                Utils.deadband(visionForwardBackController.calculate(robotPose.getX(), targetPose.getX()), deadband),
                Constants.AttainableMaxModuleSpeedMPS
            );
            double sidewaysVelocity = Utils.clampMagnitude(
                Utils.deadband(visionSidewaysController.calculate(robotPose.getY(), targetPose.getY()), deadband),
                Constants.AttainableMaxModuleSpeedMPS
            );
            double angularVelocity = Utils.clampMagnitude(
                Utils.deadband(
                    visionRotationsController.calculate(robotPose.getRotation().getRadians(), targetPose.getRotation().getRadians()),
                    deadband
                ),
                Constants.AttainableMaxRotationalVelocityRPS
            );

            driveFieldRelative(new ChassisSpeeds(forwardVelocity, sidewaysVelocity, angularVelocity), robotPose.getRotation());
        }).beforeStarting(() -> {
            visionForwardBackController.reset();
            visionSidewaysController.reset();
            visionRotationsController.reset();
            field.getObject("targetPose").setPose(targetPose);
        }).finallyDo(() -> field.getObject("targetPose").setPoses());
    }

    public Command aimAtTagPP(int tagId, Translation2d offset, Rotation2d theta) {
        return getTargetPose(tagId, offset, theta)
            .map(this::driveToPosePP)
            .orElse(Commands.none());
    }

    private boolean isAtPose(Pose2d targetPose) {
        Pose2d robotPose = getPose();
        double posError = targetPose.getTranslation().getDistance(robotPose.getTranslation());
        double rotErrorDeg = Math.abs(targetPose.getRotation().minus(robotPose.getRotation()).getDegrees());
        return posError < 0.02 && rotErrorDeg < 2.0;
    }

    public Command driveToPosePP(Pose2d targetPose) {
        return Commands.defer(() -> {
            if (!AutoBuilder.isConfigured()) {
                return Commands.none();
            }

            Pose2d robotPose = getPose();
            Translation2d delta = targetPose.getTranslation().minus(robotPose.getTranslation());
            double rotErrorDeg = Math.abs(targetPose.getRotation().minus(robotPose.getRotation()).getDegrees());

            if (delta.getNorm() < 0.05) {
                return rotErrorDeg >= 2.0
                    ? driveToPose(targetPose).until(() -> isAtPose(targetPose)).finallyDo(() -> {
                        drive(new ChassisSpeeds());
                        field.getObject("targetPose").setPoses();
                    })
                    : Commands.none();
            }

            Rotation2d travelDirection = delta.getAngle();

            PathPlannerPath path = new PathPlannerPath(
                PathPlannerPath.waypointsFromPoses(List.of(
                    new Pose2d(robotPose.getTranslation(), travelDirection),
                    new Pose2d(targetPose.getTranslation(), travelDirection)
                )),
                new PathConstraints(3.0, 3.0, Units.degreesToRadians(540), Units.degreesToRadians(720)),
                null,
                new GoalEndState(0.0, targetPose.getRotation())
            );
            path.preventFlipping = true;

            return AutoBuilder.followPath(path)
                .beforeStarting(() -> field.getObject("targetPose").setPose(targetPose))
                .finallyDo(() -> field.getObject("targetPose").setPoses());
        }, Set.of(this));
    }

    @Override
    public void periodic() {
        refreshCtreSignals();

        Rotation2d gyroRotation = getGyroscopeRotation();
        SwerveModulePosition[] modulePositions = getModulePositions();
        poseEstimator.update(gyroRotation, modulePositions);

        if (vision.update(poseEstimator, field, headingInitialized)) {
            headingInitialized = true;
            resetGyro();
        }

        setHeadingOffset();

        field.setRobotPose(poseEstimator.getEstimatedPosition());
        pigeonNotConnectedAlert.set(!IMU.isConnected());
        ChassisSpeeds measuredSpeeds = getChassisSpeed();
        measuredSpeedsPublisher.set(measuredSpeeds);
        measuredVxPublisher.set(measuredSpeeds.vxMetersPerSecond);
        measuredVyPublisher.set(measuredSpeeds.vyMetersPerSecond);
        measuredOmegaPublisher.set(measuredSpeeds.omegaRadiansPerSecond);
        measuredSwerveStatesPublisher.set(getModuleStates());
        if (canRange != null) {
            canRange.update();
        }
    }

    private int simBatteryTelemetryCounter = 0;

    @Override
    public void simulationPeriodic() {
        if (driveSim != null) {
            SimulatedArena.getInstance().simulationPeriodic();
            Constants.Drivetrain.updateSimBattery(0.02);
            RoboRioSim.setVInVoltage(Constants.Drivetrain.getSimBatteryVoltageVolts());
            if (simBatteryTelemetryCounter++ % 5 == 0) {
                SmartDashboard.putNumber("SimBattery/SoC (%)", Constants.Drivetrain.getSimBatterySoc() * 100.0);
                SmartDashboard.putNumber("SimBattery/Resting Voltage (V)", Constants.Drivetrain.getSimBatteryRestingVolts());
                SmartDashboard.putNumber("SimBattery/Resistance (Ohms)", Constants.Drivetrain.getSimBatteryResistanceOhms());
                SmartDashboard.putBoolean("SimBattery/BrownedOut", Constants.Drivetrain.isSimBatteryBrownedOut());
            }
            IMU.getSimState().setRawYaw(driveSim.getGyroSimulation().getGyroReading().getDegrees());
            Pose2d simPose = driveSim.getSimulatedDriveTrainPose();
            field.getObject("sim true pose").setPose(simPose);
            vision.updateSim(simPose);
        }
    }

    private void setHeadingOffset() {
        if (!headingInitialized
            && DriverStation.isDisabled()
            && DriverStation.getAlliance().isPresent()
        ) {
            Rotation2d targetRotation = getFieldRotationTransform();
            if (Math.abs(getPose().getRotation().minus(targetRotation).getRadians()) > 1e-3) {
                poseEstimator.resetRotation(targetRotation);
            }
        }
    }

    public Rotation2d getFieldRotationTransform() {
        boolean isRed = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
        return isRed ? Rotation2d.fromDegrees(180) : new Rotation2d();
    }

    public Rotation2d getGyroscopeRotation() {
        return Rotation2d.fromDegrees(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(pigeonYaw, pigeonYawRate)
        );
    }

    public void resetGyro() {
        Pose2d pose = getPose();
        if (IMU.setYaw(0.0, 0.05).isOK()) {
            pigeonYaw.waitForUpdate(0.05);
            pigeonYawRate.refresh();
        }
        Rotation2d currentGyro = getGyroscopeRotation();
        poseEstimator.resetPosition(currentGyro, getModulePositions(), pose);
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    private void resetPose(Pose2d pose) {
        if (driveSim != null) {
            driveSim.setSimulationWorldPose(pose);
            driveSim.getGyroSimulation().setRotation(pose.getRotation());
            IMU.getSimState().setRawYaw(pose.getRotation().getDegrees());
            if (IMU.setYaw(pose.getRotation().getDegrees(), 0.05).isOK()) {
                pigeonYaw.waitForUpdate(0.05);
                pigeonYawRate.refresh();
            }
            vision.resetSimPose(pose);
            poseEstimator.resetPosition(getGyroscopeRotation(), getModulePositions(), pose);
            headingInitialized = true;
            return;
        }

        if (!vision.getHasReceivedMeasurement()) {
            poseEstimator.resetPose(pose);
            headingInitialized = true;
        } else if (!headingInitialized) {
            poseEstimator.resetRotation(pose.getRotation());
            headingInitialized = true;
        }
    }

    public Command resetVisionFilter() {
        return runOnce(() -> {
            vision.resetFilter();
            headingInitialized = false;
        })
            .ignoringDisable(true)
            .withName("Reset Vision Filter");
    }

    public Command calibrate() {
        return parallel(
            modules[0].calibrate(),
            modules[1].calibrate(),
            modules[2].calibrate(),
            modules[3].calibrate()
        ).ignoringDisable(true).withName("Calibrate");
    }

    public Command lockWheels() {
        Rotation2d[] xAngles = {
            Rotation2d.fromDegrees(45),
            Rotation2d.fromDegrees(-45),
            Rotation2d.fromDegrees(-45),
            Rotation2d.fromDegrees(45)
        };
        return run(() -> {
            for (int i = 0; i < modules.length; ++i) {
                modules[i].setTargetState(new SwerveModuleState(0, xAngles[i]));
            }
        }).withName("Lock Wheels");
    }

    public void drive(ChassisSpeeds chassisSpeeds) {
        setModuleTargetStates(chassisSpeeds);
    }

    public void driveFieldRelative(ChassisSpeeds chassisSpeeds) {
        driveFieldRelative(chassisSpeeds, getGyroscopeRotation());
    }

    public void driveFieldRelative(ChassisSpeeds fieldSpeeds, Rotation2d heading) {
        ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, heading);

        if (canRange != null && canRange.isCrashAvoidanceTriggered() && robotRelative.vxMetersPerSecond > 0) {
            robotRelative.vxMetersPerSecond = 0;
        }

        setModuleTargetStates(robotRelative);
    }

    public void setModuleTargetStates(ChassisSpeeds chassisSpeeds) {
        chassisSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);
        desiredSpeedsPublisher.set(chassisSpeeds);
        SwerveModuleState[] targetStates = kinematics.toSwerveModuleStates(chassisSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, Constants.AttainableMaxModuleSpeedMPS);
        for (int i = 0; i < modules.length; ++i) {
            boolean isMoving = Math.abs(targetStates[i].speedMetersPerSecond) >= 0.01;
            if (!isMoving) {
                targetStates[i] = new SwerveModuleState(0.0, lastModuleAngles[i]);
            }
            modules[i].setTargetState(targetStates[i]);
            if (isMoving) {
                lastModuleAngles[i] = targetStates[i].angle;
            }
        }
        desiredSwerveStatesPublisher.set(targetStates);
    }

    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            modules[0].getModulePosition(),
            modules[1].getModulePosition(),
            modules[2].getModulePosition(),
            modules[3].getModulePosition()
        };
    }

    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            modules[0].getModuleState(),
            modules[1].getModuleState(),
            modules[2].getModuleState(),
            modules[3].getModuleState()
        };
    }

    public ChassisSpeeds getChassisSpeed() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("SwerveDrive");

        var frontLeftModule = modules[0];
        var frontRightModule = modules[1];
        var backLeftModule = modules[2];
        var backRightModule = modules[3];

        builder.addDoubleProperty("Front Left Angle", () -> frontLeftModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Front Left Velocity", () -> frontLeftModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Front Right Angle", () -> frontRightModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Front Right Velocity", () -> frontRightModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Back Left Angle", () -> backLeftModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Back Left Velocity", () -> backLeftModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Back Right Angle", () -> backRightModule.getModulePosition().angle.getRadians(), null);
        builder.addDoubleProperty("Back Right Velocity", () -> backRightModule.getModuleState().speedMetersPerSecond, null);

        builder.addDoubleProperty("Robot Angle", () -> getGyroscopeRotation().getRadians(), null);
    }
}
