package frc.robot.subsystems.objectdetection;

import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** Object detection IO for a real PhotonVision camera running an object detection pipeline. */
public class ObjectDetectionIOPhotonVision implements ObjectDetectionIO {
  protected final PhotonCamera camera;

  public ObjectDetectionIOPhotonVision(String cameraName) {
    camera = new PhotonCamera(cameraName);
  }

  @Override
  public void updateInputs(ObjectDetectionIOInputs inputs) {
    inputs.connected = camera.isConnected();

    // Only the newest frame matters, older ones in the queue are already stale
    List<PhotonPipelineResult> results = camera.getAllUnreadResults();
    if (results.isEmpty()) {
      inputs.hasNewFrame = false;
      return;
    }
    PhotonPipelineResult latest = results.get(results.size() - 1);
    List<PhotonTrackedTarget> targets = latest.getTargets();

    inputs.hasNewFrame = true;
    inputs.timestampSeconds = latest.getTimestampSeconds();
    inputs.yawDegrees = new double[targets.size()];
    inputs.pitchDegrees = new double[targets.size()];
    inputs.areaPercent = new double[targets.size()];
    inputs.classIds = new int[targets.size()];
    inputs.confidences = new double[targets.size()];
    for (int i = 0; i < targets.size(); i++) {
      PhotonTrackedTarget target = targets.get(i);
      inputs.yawDegrees[i] = target.getYaw();
      inputs.pitchDegrees[i] = target.getPitch();
      inputs.areaPercent[i] = target.getArea();
      inputs.classIds[i] = target.getDetectedObjectClassID();
      inputs.confidences[i] = target.getDetectedObjectConfidence();
    }
  }
}
