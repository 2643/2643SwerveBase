package frc.robot.subsystems.objectdetection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import java.util.Optional;
import org.junit.jupiter.api.Test;

/** Checks the camera yaw/pitch -> field position math against known answers. */
class ObjectProjectionTest {
  private static final double height = 0.075;

  /** What PhotonVision would report (yaw deg, pitch deg) for an object at a robot-relative spot. */
  private static double[] expectedYawPitch(Transform3d robotToCamera, Translation3d objectInRobot) {
    Translation3d inCamera =
        objectInRobot
            .minus(robotToCamera.getTranslation())
            .rotateBy(robotToCamera.getRotation().unaryMinus());
    double yaw = -Math.toDegrees(Math.atan2(inCamera.getY(), inCamera.getX()));
    double pitch = Math.toDegrees(Math.atan2(inCamera.getZ(), inCamera.getX()));
    return new double[] {yaw, pitch};
  }

  private static void checkRoundTrip(
      Pose2d robotPose, Transform3d robotToCamera, Translation2d objectInRobot) {
    double[] yawPitch =
        expectedYawPitch(
            robotToCamera, new Translation3d(objectInRobot.getX(), objectInRobot.getY(), height));
    Optional<Translation2d> result =
        ObjectDetection.fieldPositionFromTarget(
            robotPose, robotToCamera, yawPitch[0], yawPitch[1], height);
    Translation2d expected =
        robotPose.transformBy(new Transform2d(objectInRobot, Rotation2d.kZero)).getTranslation();
    assertTrue(result.isPresent());
    assertEquals(expected.getX(), result.get().getX(), 1e-6);
    assertEquals(expected.getY(), result.get().getY(), 1e-6);
  }

  @Test
  void forwardCameraAtOrigin() {
    var camera =
        new Transform3d(0.3, 0.0, 0.5, new Rotation3d(0.0, Units.degreesToRadians(20.0), 0.0));
    checkRoundTrip(Pose2d.kZero, camera, new Translation2d(2.0, 0.5));
    checkRoundTrip(Pose2d.kZero, camera, new Translation2d(1.0, -0.4));
  }

  @Test
  void robotMovedAndTurned() {
    var camera =
        new Transform3d(0.3, 0.0, 0.5, new Rotation3d(0.0, Units.degreesToRadians(20.0), 0.0));
    var robot = new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(90.0));
    checkRoundTrip(robot, camera, new Translation2d(2.0, 0.5));
  }

  @Test
  void sideMountedTiltedCamera() {
    // Like the AprilTag corner cameras: off to the side, yawed and pitched
    var camera =
        new Transform3d(
            0.28,
            0.28,
            0.4,
            new Rotation3d(0.0, Units.degreesToRadians(30.0), Units.degreesToRadians(45.0)));
    var robot = new Pose2d(5.0, 4.0, Rotation2d.fromDegrees(-30.0));
    checkRoundTrip(robot, camera, new Translation2d(1.5, 1.2));
  }

  @Test
  void aboveHorizonIsRejected() {
    var camera = new Transform3d(0.3, 0.0, 0.5, Rotation3d.kZero);
    assertTrue(
        ObjectDetection.fieldPositionFromTarget(Pose2d.kZero, camera, 0.0, 5.0, height).isEmpty());
  }

  @Test
  void tooFarIsRejected() {
    var camera = new Transform3d(0.3, 0.0, 0.5, Rotation3d.kZero);
    // Barely below the horizon = many meters away
    assertTrue(
        ObjectDetection.fieldPositionFromTarget(Pose2d.kZero, camera, 0.0, -0.5, height).isEmpty());
  }
}
