package frc.robot.Subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision {
    private record CameraSetup(PhotonCamera camera, PhotonPoseEstimator estimator) {}
    private final List<CameraSetup> cameras = new ArrayList<>();
    private final VisionSystemSim visionSim;
    private boolean hasReceivedVisionMeasurement;

    public Vision() {
        visionSim = RobotBase.isSimulation() ? new VisionSystemSim("main") : null;
        if (visionSim != null) {
            visionSim.addAprilTags(Constants.Drivetrain.FieldLayout);
        }

        for (Constants.Drivetrain.CameraConfig cameraConfig : Constants.Drivetrain.Cameras) {
            PhotonCamera camera = new PhotonCamera(cameraConfig.name());
            cameras.add(new CameraSetup(
                camera,
                new PhotonPoseEstimator(Constants.Drivetrain.FieldLayout, cameraConfig.transform())
            ));
            if (visionSim != null) {
                PhotonCameraSim cameraSim = new PhotonCameraSim(camera, new SimCameraProperties());
                visionSim.addCamera(cameraSim, cameraConfig.transform());
            }
        }
    }

    public void updateSim(Pose2d simPose) {
        if (visionSim != null) {
            visionSim.update(simPose);
        }
    }

    public void resetSimPose(Pose2d simPose) {
        if (visionSim != null) {
            visionSim.resetRobotPose(simPose);
            for (CameraSetup camSetup : cameras) {
                camSetup.camera().getAllUnreadResults();
            }
        }
    }

    public boolean hasReceivedMeasurement() {
        return hasReceivedVisionMeasurement;
    }

    public void resetFilter() {
        hasReceivedVisionMeasurement = false;
    }

    public static Optional<Pose2d> getTargetPose(int tagId, Translation2d offset, Rotation2d theta) {
        Optional<Pose3d> tag = Constants.Drivetrain.FieldLayout.getTagPose(tagId);
        if (tag.isEmpty()) return Optional.empty();
        Pose2d targetPose = tag.get().toPose2d().transformBy(new Transform2d(offset.unaryMinus(), theta));
        return Optional.of(targetPose);
    }

    public boolean update(SwerveDrivePoseEstimator poseEstimator, Field2d field, boolean headingInitialized) {
        boolean snappedHeading = false;

        for (CameraSetup camSetup : cameras) {
            PhotonCamera camera = camSetup.camera();
            PhotonPoseEstimator photonEstimator = camSetup.estimator();

            for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
                var visionEstimate = photonEstimator.estimateCoprocMultiTagPose(result);
                if (visionEstimate.isEmpty()) {
                    visionEstimate = photonEstimator.estimateLowestAmbiguityPose(result);
                }

                if (visionEstimate.isEmpty()) {
                    continue;
                }

                EstimatedRobotPose estimate = visionEstimate.get();
                var targets = estimate.targetsUsed;
                int tagCount = targets.size();
                double singleTagAmbiguity = tagCount > 0 ? Math.abs(targets.get(0).getPoseAmbiguity()) : 1.0;
                double robotZHeight = Math.abs(estimate.estimatedPose.getZ());
                Pose2d estPose = estimate.estimatedPose.toPose2d();
                double xPose = estPose.getX();
                double yPose = estPose.getY();
                double distanceToCurrent = estPose.getTranslation().getDistance(poseEstimator.getEstimatedPosition().getTranslation());

                field.getObject("vision pose").setPose(estPose);

                boolean noTargets = tagCount == 0;
                boolean highAmbiguity = tagCount == 1 && singleTagAmbiguity > 0.2;
                boolean invalidHeight = robotZHeight > 0.5;
                boolean teleported = distanceToCurrent > Constants.Drivetrain.TeleportationFilterMeters
                    && hasReceivedVisionMeasurement
                    && DriverStation.isEnabled();
                boolean outOfBounds =
                    xPose < 0 || xPose > Constants.Drivetrain.FieldLayout.getFieldLength() ||
                    yPose < 0 || yPose > Constants.Drivetrain.FieldLayout.getFieldWidth();

                if (noTargets || highAmbiguity || invalidHeight || teleported || outOfBounds) {
                    continue;
                }

                Matrix<N3, N1> stdDevs = getStdDevs(estimate, targets);
                if (stdDevs.get(0, 0) == Double.MAX_VALUE) {
                    continue;
                }

                if (!hasReceivedVisionMeasurement) {
                    if (tagCount > 1 || Constants.USE_TEST_FIELD) {
                        poseEstimator.resetPose(estPose);
                        snappedHeading = true;
                    }
                    else {
                        poseEstimator.resetTranslation(estPose.getTranslation());
                    }
                    hasReceivedVisionMeasurement = true;
                    field.getObject("good vision pose").setPose(estPose);
                    continue;
                }

                if (!headingInitialized && !snappedHeading && (tagCount > 1 || Constants.USE_TEST_FIELD)) {
                    if (DriverStation.isDisabled()) {
                        poseEstimator.resetPose(estPose);
                    } else {
                        poseEstimator.resetRotation(estPose.getRotation());
                    }
                    snappedHeading = true;
                    field.getObject("good vision pose").setPose(estPose);
                    continue;
                }

                poseEstimator.addVisionMeasurement(estPose, estimate.timestampSeconds, stdDevs);
                field.getObject("good vision pose").setPose(estPose);

                double lag = Timer.getFPGATimestamp() - estimate.timestampSeconds;
                SmartDashboard.putNumber("Vision Lag", lag);
            }
        }

        return snappedHeading;
    }

    private Matrix<N3, N1> getStdDevs(EstimatedRobotPose estimatedPose, List<PhotonTrackedTarget> targets) {
        var estStdDevs = Constants.Drivetrain.SingleTagStdDevs;
        int numTags = 0;
        double avgDist = 0;

        for (var target : targets) {
            var tagPose = Constants.Drivetrain.FieldLayout.getTagPose(target.getFiducialId());
            if (tagPose.isEmpty()) {
                continue;
            }
            numTags++;
            avgDist += tagPose
                .get()
                .toPose2d()
                .getTranslation()
                .getDistance(estimatedPose.estimatedPose.toPose2d().getTranslation());
        }

        if (numTags > 0) {
            avgDist /= numTags;
            if (numTags > 1) {
                estStdDevs = Constants.Drivetrain.MultiTagStdDevs;
            }
            if (numTags == 1 && avgDist > 4) {
                estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
            } else {
                estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
            }
        }

        return estStdDevs;
    }
}
