package frc.robot.commands;

import static frc.robot.subsystems.objectdetection.ObjectDetectionConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.objectdetection.ObjectDetection;
import org.littletonrobotics.junction.Logger;

/**
 * Drives to the game piece nearest the robot so it ends up in the intake.
 *
 * <p>Picks the nearest piece when it starts, then keeps following that same piece as new detections
 * update its position. It remembers the last position, so it still finishes when the piece drops
 * out of the camera's view right in front of the bumper. Speed ramps up and slows down smoothly
 * (trapezoid-like), and the robot turns to face the piece the whole way.
 *
 * <p>Ends right away if no piece is on the map when it starts.
 */
public class DriveToObject extends Command {
  private static final double loopPeriodSecs = 0.02;
  // A detection this close to the piece we're chasing is treated as the same piece
  private static final double reacquireDistanceMeters = 0.5;

  private final Drive drive;
  private final ObjectDetection objects;
  private final PIDController turnController = new PIDController(turnKP, 0.0, turnKD);

  private Translation2d target = null;
  private Rotation2d approachAngle = null;
  private Pose2d goalPose = null;
  private double lastSpeed = 0.0;

  public DriveToObject(Drive drive, ObjectDetection objects) {
    this.drive = drive;
    this.objects = objects;
    turnController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    Pose2d pose = drive.getPose();
    target = objects.getNearestObject(pose.getTranslation()).orElse(null);
    approachAngle = null;
    goalPose = null;
    lastSpeed = 0.0;
    turnController.reset();
  }

  @Override
  public void execute() {
    if (target == null) return;
    Pose2d pose = drive.getPose();

    // Update the piece's position from new sightings of it
    objects.getNearestObject(target, reacquireDistanceMeters).ifPresent(p -> target = p);

    // Face the piece. Stop re-aiming once close, or the heading would swing around at the end.
    Translation2d robotToObject = target.minus(pose.getTranslation());
    if (approachAngle == null || robotToObject.getNorm() > reaimDistanceMeters) {
      approachAngle = robotToObject.getAngle();
    }

    // Where the robot center has to be so the piece is at the intake
    goalPose =
        new Pose2d(
            target.minus(new Translation2d(intakeOffsetMeters, approachAngle)), approachAngle);
    Translation2d error = goalPose.getTranslation().minus(pose.getTranslation());
    double distance = error.getNorm();

    // Speed: capped, slows down near the goal, and can't jump up faster than max accel
    double speed =
        Math.min(
            driveMaxSpeedMetersPerSec,
            Math.min(driveKP * distance, Math.sqrt(2.0 * driveMaxAccelMetersPerSecSq * distance)));
    speed = Math.min(speed, lastSpeed + driveMaxAccelMetersPerSecSq * loopPeriodSecs);
    lastSpeed = speed;
    Translation2d velocity = distance > 1e-6 ? error.times(speed / distance) : Translation2d.kZero;

    double omega =
        MathUtil.clamp(
            turnController.calculate(pose.getRotation().getRadians(), approachAngle.getRadians()),
            -drive.getMaxAngularSpeedRadPerSec(),
            drive.getMaxAngularSpeedRadPerSec());

    drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), omega, pose.getRotation()));

    Logger.recordOutput("DriveToObject/Goal", new Pose2d[] {goalPose});
    Logger.recordOutput(
        "DriveToObject/Object", new Pose2d[] {new Pose2d(target, Rotation2d.kZero)});
    Logger.recordOutput("DriveToObject/DistanceMeters", distance);
  }

  @Override
  public boolean isFinished() {
    if (target == null) return true; // nothing to drive to
    if (goalPose == null) return false;
    Pose2d pose = drive.getPose();
    return pose.getTranslation().getDistance(goalPose.getTranslation()) < positionToleranceMeters
        && Math.abs(pose.getRotation().minus(goalPose.getRotation()).getRadians())
            < headingTolerance.getRadians();
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    // Piece should be in the intake now, so stop chasing its old spot
    if (!interrupted && target != null) {
      objects.forgetObjectsNear(target, mergeDistanceMeters);
    }
    Logger.recordOutput("DriveToObject/Goal", new Pose2d[] {});
    Logger.recordOutput("DriveToObject/Object", new Pose2d[] {});
  }
}
