package frc.robot.subsystems.objectdetection;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer for a PhotonVision object detection camera. */
public interface ObjectDetectionIO {
  @AutoLog
  public static class ObjectDetectionIOInputs {
    public boolean connected = false;

    // Latest frame received this loop (only valid when hasNewFrame is true)
    public boolean hasNewFrame = false;
    public double timestampSeconds = 0.0; // FPGA time the image was captured

    // One entry per detected target in that frame
    public double[] yawDegrees = new double[0]; // positive = right of camera center
    public double[] pitchDegrees = new double[0]; // positive = above camera center
    public double[] areaPercent = new double[0]; // 0 to 100 percent of the image
    public int[] classIds = new int[0]; // index into the model's labels
    public double[] confidences = new double[0]; // 0 to 1
  }

  public default void updateInputs(ObjectDetectionIOInputs inputs) {}
}
