package frc.robot.subsystems.objectdetection;

import static frc.robot.subsystems.objectdetection.ObjectDetectionConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.simulation.VisionTargetSim;

/**
 * Object detection IO for the simulator. Puts sim game pieces on the field, renders them with
 * PhotonVision's camera sim (so the code sees the same yaw/pitch/class/confidence a real camera
 * gives), and removes a piece when the robot's intake drives over it.
 */
public class ObjectDetectionIOPhotonVisionSim extends ObjectDetectionIOPhotonVision {
  private static final String targetType = "gamepieces";
  private static final float simConfidence = 0.9f;

  private final VisionSystemSim visionSim;
  private final Supplier<Pose2d> poseSupplier;
  private final TargetModel gamePieceModel = new TargetModel(gamePieceDiameterMeters);
  private final List<VisionTargetSim> gamePieces = new ArrayList<>();

  public ObjectDetectionIOPhotonVisionSim(
      String cameraName, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
    super(cameraName);
    this.poseSupplier = poseSupplier;

    visionSim = new VisionSystemSim("objects-" + cameraName);

    // Typical USB camera / coprocessor numbers
    var cameraProperties = new SimCameraProperties();
    cameraProperties.setCalibration(640, 480, Rotation2d.fromDegrees(90.0));
    cameraProperties.setFPS(30.0);
    cameraProperties.setAvgLatencyMs(35.0);
    cameraProperties.setLatencyStdDevMs(5.0);
    var cameraSim = new PhotonCameraSim(camera, cameraProperties);
    cameraSim.enableRawStream(false);
    cameraSim.enableProcessedStream(false);
    cameraSim.setMaxSightRange(maxDetectionDistanceMeters);
    visionSim.addCamera(cameraSim, robotToCamera);

    setGamePieces(simGamePieces);
  }

  /** Replaces all sim game pieces with new ones at these field positions. */
  public void setGamePieces(Translation2d... positions) {
    visionSim.removeVisionTargets(targetType);
    gamePieces.clear();
    for (Translation2d position : positions) {
      // Fixed confidence. (PhotonVision's own estimate from box size is too low for small
      // far-away pieces and would get filtered by minConfidence.)
      gamePieces.add(
          new VisionTargetSim(
              new Pose3d(
                  position.getX(), position.getY(), gamePieceCenterHeightMeters, Rotation3d.kZero),
              gamePieceModel,
              Math.max(gamePieceClassId, 0),
              simConfidence));
    }
    visionSim.addVisionTargets(targetType, gamePieces.toArray(new VisionTargetSim[0]));
  }

  /** Returns how many sim game pieces are still on the field. */
  public int getGamePieceCount() {
    return gamePieces.size();
  }

  /** Removes any piece sitting at the intake, like the robot picked it up. */
  private void intakeGamePieces(Pose2d robotPose) {
    Translation2d intakePoint =
        robotPose
            .getTranslation()
            .plus(new Translation2d(intakeOffsetMeters, robotPose.getRotation()));
    List<VisionTargetSim> picked = new ArrayList<>();
    for (VisionTargetSim piece : gamePieces) {
      if (piece.getPose().toPose2d().getTranslation().getDistance(intakePoint)
          < simIntakeRadiusMeters) {
        picked.add(piece);
      }
    }
    if (!picked.isEmpty()) {
      gamePieces.removeAll(picked);
      visionSim.removeVisionTargets(picked.toArray(new VisionTargetSim[0]));
    }
  }

  @Override
  public void updateInputs(ObjectDetectionIOInputs inputs) {
    Pose2d robotPose = poseSupplier.get();
    intakeGamePieces(robotPose);
    visionSim.update(robotPose);

    // Ground truth, to compare against what the camera thinks it sees
    Logger.recordOutput(
        "ObjectDetection/SimGamePieces",
        gamePieces.stream().map(VisionTargetSim::getPose).toArray(Pose3d[]::new));

    super.updateInputs(inputs);
  }
}
