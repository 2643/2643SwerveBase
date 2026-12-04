package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Checks that the Choreo "test" path loads and that the sim drivetrain actually follows it. */
class ChoreoTestPathTest {
  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
  }

  @Test
  void testPathLoads() {
    Optional<Trajectory<SwerveSample>> traj = Choreo.loadTrajectory("test");
    assertTrue(traj.isPresent(), "deploy/choreo/test.traj did not load");
    assertTrue(traj.get().samples().size() > 2);
    assertTrue(traj.get().getTotalTime() > 0.5);
  }

  @Test
  void simDriveFollowsTestPath() {
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    Drive drive =
        new Drive(
            new GyroIO() {},
            new ModuleIOSim(TunerConstants.FrontLeft),
            new ModuleIOSim(TunerConstants.FrontRight),
            new ModuleIOSim(TunerConstants.BackLeft),
            new ModuleIOSim(TunerConstants.BackRight));
    AutoFactory autoFactory =
        new AutoFactory(drive::getPose, drive::setPose, drive::followTrajectory, true, drive);
    Pose2d endPose = Choreo.<SwerveSample>loadTrajectory("test").get().getFinalPose(false).get();

    Command auto =
        Commands.sequence(autoFactory.resetOdometry("test"), autoFactory.trajectoryCmd("test"));
    CommandScheduler.getInstance().schedule(auto);
    for (int i = 0; i < 250 && CommandScheduler.getInstance().isScheduled(auto); i++) {
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }

    assertTrue(!CommandScheduler.getInstance().isScheduled(auto), "path never finished");
    Pose2d pose = drive.getPose();
    System.out.println("Choreo test path end pose: " + pose + " target: " + endPose);
    assertEquals(endPose.getX(), pose.getX(), 0.15);
    assertEquals(endPose.getY(), pose.getY(), 0.15);
    assertEquals(
        0.0, pose.getRotation().minus(endPose.getRotation()).getDegrees(), 5.0, "heading off");
  }
}
