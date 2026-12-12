package frc.robot.configs;

/**
 * Configuration interface providing access to all hardware configurations for a specific robot.
 *
 * <p>This interface abstracts away robot-specific configurations (e.g., REBLITZ vs simulation) and
 * provides a unified API for subsystems to access their motor configs, camera configs, etc.
 */
public interface RobotConfiguration {

  /**
   * Get the swerve drivetrain base frame constants (track width, wheelbase, etc.).
   *
   * @return the SwerveDrivetrainConstants
   */
  // SwerveDrivetrainConstants getSwerveDrivetrainConstants();

  /**
   * Get the array of swerve module configurations (one per module: FL, FR, BL, BR).
   *
   * @return array of SwerveModuleConstants
   */
  // SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>[]
  // getModuleConstants();

  /**
   * Get the list of all vision camera configurations.
   *
   * @return list of CameraConfiguration instances
   */
  // List<CameraConfiguration> getCameraConfigurations();

  /**
   * Get the elevator subsystem configuration.
   *
   * @return the ElevatorConfiguration
   */
  ElevatorConfig getElevatorConfiguration();

  // EndEffectorRollerConfig getEndEffectorRollerConfig();

  // EndEffectorWristConfig getEndEffectorWristConfig();

  /**
   * Factory method to retrieve the appropriate configuration instance for a robot identity.
   *
   * @param robot the RobotIdentity indicating which robot configuration to load
   * @return the RobotConfiguration for the specified robot
   */
  static RobotConfiguration getRobotConfiguration(RobotIdentity robot) {
    return switch (robot) {
      case MAMDANI ->
      // ignore warning here this is set as such to make implementing robot switching logic easier
      // to see
      new Mamdani();
      default -> new Mamdani();
    };
  }
}
