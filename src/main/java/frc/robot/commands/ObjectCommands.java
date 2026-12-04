package frc.robot.commands;

import static frc.robot.subsystems.objectdetection.ObjectDetectionConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.objectdetection.ObjectDetection;
import java.util.Set;

/** Commands that use the object detection camera. */
public class ObjectCommands {
  private static final double searchTimeoutSecs = 3.0;
  private static final double driveTimeoutSecs = 5.0;
  // PathPlanner pathfinding stops this far short of the intake point, then DriveToObject finishes
  private static final double pathfindStandoffMeters = 0.5;
  private static final PathConstraints pathfindConstraints =
      new PathConstraints(3.0, 3.0, Units.degreesToRadians(540.0), Units.degreesToRadians(720.0));

  private ObjectCommands() {}

  /** Spins in place until a game piece is on the map (or it times out). */
  public static Command search(Drive drive, ObjectDetection objects) {
    return Commands.run(
            () -> drive.runVelocity(new ChassisSpeeds(0.0, 0.0, searchSpinRadPerSec)), drive)
        .until(objects::hasObjects)
        .withTimeout(searchTimeoutSecs)
        .finallyDo(drive::stop)
        .withName("SearchForObject");
  }

  /** Looks for a piece if none is seen, then drives the intake onto the nearest one. */
  public static Command searchAndDriveToNearest(Drive drive, ObjectDetection objects) {
    return Commands.sequence(
            Commands.either(Commands.none(), search(drive, objects), objects::hasObjects),
            new DriveToObject(drive, objects).withTimeout(driveTimeoutSecs))
        .withName("SearchAndDriveToObject");
  }

  /**
   * Same goal, but uses PathPlanner's on-the-fly pathfinding (avoids field obstacles from the nav
   * grid) to get near the piece, then DriveToObject for the last bit. Better when pieces are far
   * away or behind obstacles. The path is planned once, so a piece that moves isn't followed until
   * the final approach.
   */
  public static Command pathfindToNearest(Drive drive, ObjectDetection objects) {
    return Commands.defer(
            () -> {
              Pose2d pose = drive.getPose();
              var nearest = objects.getNearestObject(pose.getTranslation());
              if (nearest.isEmpty()) return Commands.none();
              var angle = nearest.get().minus(pose.getTranslation()).getAngle();
              Pose2d standoffPose =
                  new Pose2d(
                      nearest
                          .get()
                          .minus(
                              new Translation2d(
                                  intakeOffsetMeters + pathfindStandoffMeters, angle)),
                      angle);
              return AutoBuilder.pathfindToPose(standoffPose, pathfindConstraints)
                  .andThen(new DriveToObject(drive, objects).withTimeout(driveTimeoutSecs));
            },
            Set.of(drive))
        .withName("PathfindToObject");
  }

  /** Auto: picks up to "count" pieces, one after another, using the nearest one each time. */
  public static Command collectObjectsAuto(Drive drive, ObjectDetection objects, int count) {
    Command[] cycles = new Command[count];
    for (int i = 0; i < count; i++) {
      cycles[i] = searchAndDriveToNearest(drive, objects);
    }
    return Commands.sequence(cycles).finallyDo(drive::stop).withName("Collect Objects (Vision)");
  }
}
