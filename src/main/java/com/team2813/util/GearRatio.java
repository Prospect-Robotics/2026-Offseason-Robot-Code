package com.team2813.util;

/**
 * An immutable wrapper class around a gear ratio, in order to ensure gear ratios are created
 * correctly, and ready for simulation.
 */
public class GearRatio {

  private final int numberOfDrivenTeeth;
  private final int numberOfDrivingTeeth;
  private final double gearRatio;

  private final GearRatioType gearRatioType;

  /**
   * Constructs a gear ratio from the given input. WARNING: Design uses the ratio of input:output
   * for their gear ratios, but WPI uses output:input.
   *
   * @param numberOfDrivenTeeth Number of teeth on the driven (output) gear.
   * @param numberOfDrivingTeeth Number of teeth on the driving (input) gear.
   */
  public GearRatio(int numberOfDrivenTeeth, int numberOfDrivingTeeth) {
    this.numberOfDrivenTeeth = numberOfDrivenTeeth;
    this.numberOfDrivingTeeth = numberOfDrivingTeeth;

    gearRatio = (double) numberOfDrivenTeeth / numberOfDrivingTeeth;

    if (gearRatio > 1.0) {
      gearRatioType = GearRatioType.UNDERDRIVE;
    } else if (gearRatio == 1.0) {
      gearRatioType = GearRatioType.DIRECT_DRIVE;
    } else if (gearRatio < 1.0) {
      gearRatioType = GearRatioType.OVERDRIVE;
    } else {
      throw new RuntimeException(
          "\"Math ain't mathing,\" gearRatio: \""
              + gearRatio
              + "\" is invalid, and some how not a number!");
    }
  }

  /**
   * The gear ratio from the ensuing two gears, in the ratio of "driven:driving." This is also known
   * as the "reduction" between the two gears. This field will work for WPILib's <a
   * href=https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/LinearSystemSim.html>LinearSystemSim</a>
   * classes.
   */
  public double getGearRatio() {
    return gearRatio;
  }

  /** Number of teeth on the driven (output) gear. */
  public int getNumberOfDrivenTeeth() {
    return numberOfDrivenTeeth;
  }

  /** Number of teeth on the driving (input) gear. */
  public int getNumberOfDrivingTeeth() {
    return numberOfDrivingTeeth;
  }

  /**
   * Will multiply the ratio of the gears in a compound drivetrain. Meaning where the output gear's
   * shaft of one gearbox is attached to the shaft of the input gear of another gearbox. <br>
   * <br>
   * In cases where there is a middle gear that receives input from the input gear and powers the
   * output gear, the gear ratio will still be {@code driven:driving}.
   *
   * @param gearRatio Gear ratio whose input is attached via a shaft to the output gear's shaft of
   *     this gear ratio, or vice versa, as multiplication does not care about order.
   * @return The new product as a gear ratio.
   */
  public GearRatio addGearRatio(GearRatio gearRatio) {
    return new GearRatio(
        this.numberOfDrivenTeeth * gearRatio.numberOfDrivenTeeth,
        this.numberOfDrivingTeeth * gearRatio.numberOfDrivingTeeth);
  }

  /**
   * The type of gear ratio this object is.
   *
   * @see GearRatioType
   */
  public GearRatioType getGearRatioType() {
    return gearRatioType;
  }

  /**
   * Represents the different types of gear ratios (reduction/underdrive, direct drive, and
   * overdrive).
   */
  public enum GearRatioType {
    /** Gear reduction, input smaller than the output, so the ratio is &gt; 1:1 (e.g. 2:1, 3:1) */
    UNDERDRIVE,
    /**
     * The ratio is 1:1, so there is no difference in torque or speed, except the driven gear spins
     * opposite the driving gear.
     */
    DIRECT_DRIVE,
    /** Input is larger than the output, so the ratio is &lt; 1:1 (e.g 0.8:1, 0.75:1) */
    OVERDRIVE
  }
}
