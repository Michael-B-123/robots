package frc.robot.Subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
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
    private int simTickCounter;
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
                SimCameraProperties camProps = new SimCameraProperties();
                camProps.setFPS(30.0);
                PhotonCameraSim cameraSim = new PhotonCameraSim(camera, camProps, Constants.Drivetrain.FieldLayout);
                cameraSim.enableRawStream(false);
                cameraSim.enableProcessedStream(false);
                cameraSim.enableDrawWireframe(false);
                visionSim.addCamera(cameraSim, cameraConfig.transform());
            }
        }
    }

    public void updateSim(Pose2d simPose) {
        if (visionSim != null && (simTickCounter++ % 2 == 0)) {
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

    public boolean getHasReceivedMeasurement() {
        return hasReceivedVisionMeasurement;
    }

    public void resetFilter() {
        hasReceivedVisionMeasurement = false;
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
                boolean isMultiTag = estimate.strategy == PhotonPoseEstimator.PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR;
                PhotonTrackedTarget bestSingleTag = findLowestAmbiguityTarget(targets);
                double singleTagAmbiguity = bestSingleTag != null ? Math.abs(bestSingleTag.getPoseAmbiguity()) : 1.0;
                double robotZHeight = Math.abs(estimate.estimatedPose.getZ());
                Pose2d estPose = estimate.estimatedPose.toPose2d();
                double xPose = estPose.getX();
                double yPose = estPose.getY();
                Pose2d currentPose = poseEstimator.getEstimatedPosition();
                double distanceToCurrent = estPose.getTranslation().getDistance(currentPose.getTranslation());
                double fieldLength = Constants.Drivetrain.FieldLayout.getFieldLength();
                double fieldWidth = Constants.Drivetrain.FieldLayout.getFieldWidth();

                field.getObject("vision pose").setPose(estPose);

                boolean noTargets = tagCount == 0;
                boolean highAmbiguity = !isMultiTag && singleTagAmbiguity > 0.2;
                boolean invalidHeight = robotZHeight > 0.5;
                boolean currentOutOfBounds =
                    currentPose.getX() < 0 || currentPose.getX() > fieldLength ||
                    currentPose.getY() < 0 || currentPose.getY() > fieldWidth;
                boolean teleported = distanceToCurrent > Constants.Drivetrain.TeleportationFilterMeters
                    && hasReceivedVisionMeasurement
                    && DriverStation.isEnabled()
                    && !currentOutOfBounds
                    && !isMultiTag;
                boolean outOfBounds =
                    xPose < 0 || xPose > fieldLength ||
                    yPose < 0 || yPose > fieldWidth;

                if (noTargets || highAmbiguity || invalidHeight || teleported || outOfBounds) {
                    continue;
                }

                Matrix<N3, N1> stdDevs = getStdDevs(estimate, targets, isMultiTag, bestSingleTag);
                if (stdDevs.get(0, 0) == Double.MAX_VALUE) {
                    continue;
                }

                if (!hasReceivedVisionMeasurement) {
                    if (isMultiTag || Constants.USE_TEST_FIELD) {
                        poseEstimator.resetPose(estPose);
                        snappedHeading = true;
                    } else {
                        poseEstimator.resetTranslation(estPose.getTranslation());
                    }
                    hasReceivedVisionMeasurement = true;
                } else if (!headingInitialized && !snappedHeading && (isMultiTag || Constants.USE_TEST_FIELD)) {
                    if (DriverStation.isDisabled()) {
                        poseEstimator.resetPose(estPose);
                    } else {
                        poseEstimator.resetRotation(estPose.getRotation());
                    }
                    snappedHeading = true;
                } else {
                    poseEstimator.addVisionMeasurement(estPose, estimate.timestampSeconds, stdDevs);
                    double lag = Timer.getFPGATimestamp() - estimate.timestampSeconds;
                    SmartDashboard.putNumber("Vision Lag", lag);
                }

                field.getObject("good vision pose").setPose(estPose);
            }
        }

        return snappedHeading;
    }

    private PhotonTrackedTarget findLowestAmbiguityTarget(List<PhotonTrackedTarget> targets) {
        PhotonTrackedTarget best = null;
        double bestAmbiguity = Double.MAX_VALUE;
        for (var target : targets) {
            double amb = target.getPoseAmbiguity();
            if (amb != -1.0 && amb < bestAmbiguity) {
                bestAmbiguity = amb;
                best = target;
            }
        }
        return best;
    }

    private Matrix<N3, N1> getStdDevs(
        EstimatedRobotPose estimatedPose,
        List<PhotonTrackedTarget> targets,
        boolean isMultiTag,
        PhotonTrackedTarget bestSingleTag
    ) {
        var maxStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
        Pose2d estPose2d = estimatedPose.estimatedPose.toPose2d();

        if (!isMultiTag) {
            if (bestSingleTag == null) {
                return maxStdDevs;
            }
            var tagPose = Constants.Drivetrain.FieldLayout.getTagPose(bestSingleTag.getFiducialId());
            if (tagPose.isEmpty()) {
                return maxStdDevs;
            }
            double dist = tagPose.get().toPose2d().getTranslation().getDistance(estPose2d.getTranslation());
            if (dist > 4) {
                return maxStdDevs;
            }
            return Constants.Drivetrain.SingleTagStdDevs.times(1 + (dist * dist / 30));
        }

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
                .getDistance(estPose2d.getTranslation());
        }

        if (numTags == 0) {
            return maxStdDevs;
        }

        avgDist /= numTags;
        var estStdDevs = numTags > 1 ? Constants.Drivetrain.MultiTagStdDevs : Constants.Drivetrain.SingleTagStdDevs;
        if (numTags == 1 && avgDist > 4) {
            return maxStdDevs;
        }
        return estStdDevs.times(1 + (avgDist * avgDist / 30));
    }
}
