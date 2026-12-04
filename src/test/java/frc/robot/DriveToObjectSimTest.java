package frc.robot;

import static frc.robot.subsystems.objectdetection.ObjectDetectionConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.DriveToObject;
import frc.robot.commands.ObjectCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.objectdetection.ObjectDetection;
import frc.robot.subsystems.objectdetection.ObjectDetectionIOPhotonVisionSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Runs the whole chain in sim: PhotonVision camera sim sees a game piece, ObjectDetection puts it
 * on the field, and the drive commands bring the intake onto it.
 */
class DriveToObjectSimTest {
  private static int cameraCount = 0;

  private Drive drive;
  private ObjectDetectionIOPhotonVisionSim cameraIO;
  private ObjectDetection objects;

  @BeforeAll
  static void setupHal() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
  }

  @BeforeEach
  void setup() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    drive =
        new Drive(
            new GyroIO() {},
            new ModuleIOSim(TunerConstants.FrontLeft),
            new ModuleIOSim(TunerConstants.FrontRight),
            new ModuleIOSim(TunerConstants.BackLeft),
            new ModuleIOSim(TunerConstants.BackRight));
    drive.setPose(simStartPose);
    // New camera name each test so NetworkTables results don't leak between tests
    String cameraName = "testobjcam" + (cameraCount++);
    cameraIO =
        new ObjectDetectionIOPhotonVisionSim(cameraName, robotToObjectCamera, drive::getPose);
    objects = new ObjectDetection(cameraIO, robotToObjectCamera, drive::getPose, drive::getPoseAt);
  }

  @AfterEach
  void cleanup() {
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  /** Runs the robot loop until the command ends or time runs out. Returns seconds used. */
  private double runUntilDone(Command command, double maxSeconds) {
    CommandScheduler.getInstance().schedule(command);
    int loops = 0;
    while (loops < maxSeconds / 0.02 && CommandScheduler.getInstance().isScheduled(command)) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
      loops++;
    }
    return loops * 0.02;
  }

  /** Lets the camera sim produce a few frames. */
  private void runLoops(int loops) {
    for (int i = 0; i < loops; i++) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }
  }

  @Test
  void seesPieceInRightPlace() {
    Translation2d piece = new Translation2d(4.0, 4.3);
    cameraIO.setGamePieces(piece);
    runLoops(15);

    assertTrue(objects.hasObjects(), "camera sim never saw the piece");
    Translation2d seen = objects.getNearestObject(drive.getPose().getTranslation()).get();
    System.out.println("Piece at " + piece + ", seen at " + seen);
    // Real-ish camera sim (pixel rounding, latency), so a few cm of error is normal
    assertEquals(piece.getX(), seen.getX(), 0.15);
    assertEquals(piece.getY(), seen.getY(), 0.15);
  }

  @Test
  void drivesIntakeOntoPiece() {
    Translation2d piece = new Translation2d(4.0, 4.6);
    cameraIO.setGamePieces(piece);
    runLoops(15);

    double seconds = runUntilDone(new DriveToObject(drive, objects), 6.0);
    Pose2d pose = drive.getPose();
    Translation2d intakePoint =
        pose.getTranslation().plus(new Translation2d(intakeOffsetMeters, pose.getRotation()));
    System.out.println(
        "DriveToObject took " + seconds + " s, end pose " + pose + ", intake at " + intakePoint);
    assertTrue(seconds < 6.0, "DriveToObject never finished");
    assertEquals(0, cameraIO.getGamePieceCount(), "sim intake never reached the piece");
    assertTrue(intakePoint.getDistance(piece) < simIntakeRadiusMeters);
  }

  @Test
  void collectAutoGetsAllPieces() {
    cameraIO.setGamePieces(simGamePieces);
    double seconds = runUntilDone(ObjectCommands.collectObjectsAuto(drive, objects, 3), 30.0);
    System.out.println(
        "Collect auto took "
            + seconds
            + " s, pieces left "
            + cameraIO.getGamePieceCount()
            + ", end pose "
            + drive.getPose());
    assertEquals(0, cameraIO.getGamePieceCount(), "auto left pieces on the field");
  }
}
