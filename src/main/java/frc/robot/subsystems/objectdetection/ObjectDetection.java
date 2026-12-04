package frc.robot.subsystems.objectdetection;

import static frc.robot.subsystems.objectdetection.ObjectDetectionConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Turns PhotonVision object detections into field positions and keeps a short-lived map of the game
 * pieces the robot has seen.
 *
 * <p>How a detection becomes a field position: PhotonVision gives the yaw and pitch from the camera
 * to the center of the detected box. That makes a ray out of the camera. We rotate the ray by the
 * camera's mount angle, start it at the camera's mount position, and find where it hits a flat
 * plane at the game piece's center height. That point is robot-relative, so we move it onto the
 * field using the robot's pose at the moment the image was taken.
 */
public class ObjectDetection extends SubsystemBase {
  /** A game piece on the field map. */
  public static record TrackedObject(
      Translation2d position, double lastSeenSeconds, int classId, double confidence) {}

  private final ObjectDetectionIO io;
  private final ObjectDetectionIOInputsAutoLogged inputs = new ObjectDetectionIOInputsAutoLogged();
  private final Transform3d robotToCamera;
  private final Supplier<Pose2d> poseSupplier;
  private final DoubleFunction<Optional<Pose2d>> poseAtTimeSupplier;
  private final List<TrackedObject> trackedObjects = new ArrayList<>();
  private final Field2d field = new Field2d();
  private final Alert disconnectedAlert =
      new Alert("Object detection camera is disconnected.", AlertType.kWarning);

  /**
   * @param io The camera IO.
   * @param robotToCamera Where the camera is mounted on the robot.
   * @param poseSupplier Current robot pose.
   * @param poseAtTimeSupplier Robot pose at a past timestamp (for latency), empty if unknown.
   */
  public ObjectDetection(
      ObjectDetectionIO io,
      Transform3d robotToCamera,
      Supplier<Pose2d> poseSupplier,
      DoubleFunction<Optional<Pose2d>> poseAtTimeSupplier) {
    this.io = io;
    this.robotToCamera = robotToCamera;
    this.poseSupplier = poseSupplier;
    this.poseAtTimeSupplier = poseAtTimeSupplier;
    SmartDashboard.putData("ObjectDetection/Field", field);
  }

  /**
   * Finds where a detected target sits on the field.
   *
   * @param robotPose Robot pose when the image was taken.
   * @param robotToCamera Camera mount (pitch positive = tilted down).
   * @param yawDegrees PhotonVision target yaw (positive = right).
   * @param pitchDegrees PhotonVision target pitch (positive = up).
   * @param targetHeightMeters Height of the target's center off the floor.
   * @return The field position, or empty if the ray never reaches the floor plane or is too far.
   */
  public static Optional<Translation2d> fieldPositionFromTarget(
      Pose2d robotPose,
      Transform3d robotToCamera,
      double yawDegrees,
      double pitchDegrees,
      double targetHeightMeters) {
    // Direction to the target in the camera frame (X forward, Y left, Z up).
    // Pinhole camera: tan(yaw) and tan(pitch) are the offsets on a plane 1 m in front of the lens.
    Translation3d rayInCamera =
        new Translation3d(
            1.0, -Math.tan(Math.toRadians(yawDegrees)), Math.tan(Math.toRadians(pitchDegrees)));

    // Same direction, but in the robot frame
    Translation3d rayInRobot = rayInCamera.rotateBy(robotToCamera.getRotation());
    Translation3d cameraInRobot = robotToCamera.getTranslation();

    // Walk along the ray until it reaches the target's height
    double heightToDrop = targetHeightMeters - cameraInRobot.getZ();
    if (Math.abs(rayInRobot.getZ()) < 1e-6) return Optional.empty(); // ray is flat
    double scale = heightToDrop / rayInRobot.getZ();
    if (scale <= 0.0) return Optional.empty(); // ray points away from that height
    Translation2d targetInRobot = cameraInRobot.plus(rayInRobot.times(scale)).toTranslation2d();
    if (targetInRobot.getNorm() > maxDetectionDistanceMeters) return Optional.empty();

    // Robot frame -> field frame
    return Optional.of(
        robotPose.transformBy(new Transform2d(targetInRobot, Rotation2d.kZero)).getTranslation());
  }

  /** Returns every game piece currently on the map. */
  public List<TrackedObject> getObjects() {
    return List.copyOf(trackedObjects);
  }

  /** Returns true if at least one game piece is on the map. */
  public boolean hasObjects() {
    return !trackedObjects.isEmpty();
  }

  /** Returns the game piece closest to a point on the field. */
  public Optional<Translation2d> getNearestObject(Translation2d point) {
    return getNearestObject(point, Double.POSITIVE_INFINITY);
  }

  /** Returns the game piece closest to a point on the field, if one is within maxDistance. */
  public Optional<Translation2d> getNearestObject(Translation2d point, double maxDistanceMeters) {
    Translation2d nearest = null;
    double nearestDistance = maxDistanceMeters;
    for (TrackedObject object : trackedObjects) {
      double distance = object.position().getDistance(point);
      if (distance <= nearestDistance) {
        nearest = object.position();
        nearestDistance = distance;
      }
    }
    return Optional.ofNullable(nearest);
  }

  /**
   * Takes pieces near a point off the map, e.g. right after the intake grabbed one. If the camera
   * still sees a piece there, it comes back on the next frame.
   */
  public void forgetObjectsNear(Translation2d point, double radiusMeters) {
    trackedObjects.removeIf(object -> object.position().getDistance(point) <= radiusMeters);
  }

  /** Converts the newest frame's targets to field positions (also logged for AdvantageScope). */
  private List<TrackedObject> getNewDetections(double now) {
    List<TrackedObject> detections = new ArrayList<>();
    if (!inputs.hasNewFrame) return detections;

    // Use where the robot was when the picture was taken, not where it is now
    Pose2d robotPose =
        poseAtTimeSupplier.apply(inputs.timestampSeconds).orElseGet(poseSupplier::get);
    for (int i = 0; i < inputs.yawDegrees.length; i++) {
      if (gamePieceClassId >= 0 && inputs.classIds[i] != gamePieceClassId) continue;
      if (inputs.confidences[i] < minConfidence) continue;
      var position =
          fieldPositionFromTarget(
              robotPose,
              robotToCamera,
              inputs.yawDegrees[i],
              inputs.pitchDegrees[i],
              gamePieceCenterHeightMeters);
      if (position.isPresent()) {
        detections.add(
            new TrackedObject(position.get(), now, inputs.classIds[i], inputs.confidences[i]));
      }
    }
    return detections;
  }

  /** Adds new detections to the map, merging ones that are the same piece seen again. */
  private void mergeDetections(List<TrackedObject> detections) {
    for (TrackedObject detection : detections) {
      int matchIndex = -1;
      double matchDistance = mergeDistanceMeters;
      for (int i = 0; i < trackedObjects.size(); i++) {
        double distance = trackedObjects.get(i).position().getDistance(detection.position());
        if (distance <= matchDistance) {
          matchIndex = i;
          matchDistance = distance;
        }
      }
      if (matchIndex >= 0) {
        // Newest sighting wins, it's usually closer and more accurate
        trackedObjects.set(matchIndex, detection);
      } else {
        trackedObjects.add(detection);
      }
    }
  }

  /** Turns a field position into a 3D pose at game piece height, for AdvantageScope. */
  private static Pose3d toPose3d(Translation2d position) {
    return new Pose3d(
        position.getX(), position.getY(), gamePieceCenterHeightMeters, Rotation3d.kZero);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("ObjectDetection", inputs);
    disconnectedAlert.set(!inputs.connected);

    double now = Timer.getTimestamp();
    List<TrackedObject> detections = getNewDetections(now);
    mergeDetections(detections);
    trackedObjects.removeIf(object -> now - object.lastSeenSeconds() > objectMemorySeconds);

    // Log for AdvantageScope (add these as game pieces on the 3D/2D field)
    Logger.recordOutput(
        "ObjectDetection/Detections",
        detections.stream().map(d -> toPose3d(d.position())).toArray(Pose3d[]::new));
    Logger.recordOutput(
        "ObjectDetection/ObjectPoses",
        trackedObjects.stream().map(o -> toPose3d(o.position())).toArray(Pose3d[]::new));
    Logger.recordOutput("ObjectDetection/ObjectCount", trackedObjects.size());

    // Field2d (Glass / Elastic / SmartDashboard)
    field.setRobotPose(poseSupplier.get());
    field
        .getObject("GamePieces")
        .setPoses(
            trackedObjects.stream().map(o -> new Pose2d(o.position(), Rotation2d.kZero)).toList());
  }
}
