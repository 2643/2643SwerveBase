package frc.robot.subsystems.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

/**
 * Constants for the PhotonVision object detection camera.
 *
 * <p>Anything marked PLACEHOLDER has to be measured or set on the real robot before it is trusted.
 */
public class ObjectDetectionConstants {
  // PLACEHOLDER: must match the camera name in the PhotonVision web UI
  public static final String objectCameraName = "objcam";

  // PLACEHOLDER: camera mount, measured from robot center at floor level.
  // X = forward, Y = left, Z = up. Pitch positive = tilted DOWN (WPILib convention).
  private static final double objCamX = Units.inchesToMeters(12.0); // PLACEHOLDER
  private static final double objCamY = Units.inchesToMeters(0.0); // PLACEHOLDER
  private static final double objCamZ = Units.inchesToMeters(20.0); // PLACEHOLDER lens height
  private static final double objCamPitch = Units.degreesToRadians(20.0); // PLACEHOLDER
  private static final double objCamYaw = Units.degreesToRadians(0.0); // PLACEHOLDER 0 = forward

  public static final Transform3d robotToObjectCamera =
      new Transform3d(objCamX, objCamY, objCamZ, new Rotation3d(0.0, objCamPitch, objCamYaw));

  // PLACEHOLDER: class id of the game piece in your model's labels (-1 = accept any class)
  public static final int gamePieceClassId = 0;
  // Detections below this confidence (0 to 1) are ignored
  public static final double minConfidence = 0.5;

  // PLACEHOLDER: height of the game piece's center off the floor (half its height)
  public static final double gamePieceCenterHeightMeters = Units.inchesToMeters(5.91) / 2.0;
  // PLACEHOLDER: game piece diameter, only used by the simulator
  public static final double gamePieceDiameterMeters = Units.inchesToMeters(5.91);

  // Detections farther than this from the robot are thrown out (bad pitch = huge distance)
  public static final double maxDetectionDistanceMeters = 5.0;
  // Detections closer than this to an existing object update it instead of making a new one
  public static final double mergeDistanceMeters = 0.3;
  // How long an object stays on the map after the camera last saw it
  public static final double objectMemorySeconds = 0.75;

  // PLACEHOLDER: distance from robot center to where the intake grabs a piece (along robot X)
  public static final double intakeOffsetMeters = 0.45;

  // Drive-to-object tuning
  public static final double driveMaxSpeedMetersPerSec = 3.0;
  public static final double driveMaxAccelMetersPerSecSq = 3.0;
  public static final double driveKP = 3.0;
  public static final double turnKP = 5.0;
  public static final double turnKD = 0.2;
  public static final double positionToleranceMeters = 0.08;
  public static final Rotation2d headingTolerance = Rotation2d.fromDegrees(5.0);
  // Re-aim at the object only while farther than this (stops spinning when right on top of it)
  public static final double reaimDistanceMeters = 1.0;
  // Search spin speed when no object is seen
  public static final double searchSpinRadPerSec = 1.5;

  // Sim only: where the robot starts, and where game pieces are placed on the field
  public static final Pose2d simStartPose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
  public static final Translation2d[] simGamePieces =
      new Translation2d[] {
        new Translation2d(4.5, 4.4), new Translation2d(5.2, 2.8), new Translation2d(3.4, 6.0)
      };
  // Sim only: a piece within this distance of the intake point counts as picked up
  public static final double simIntakeRadiusMeters = 0.25;
}
