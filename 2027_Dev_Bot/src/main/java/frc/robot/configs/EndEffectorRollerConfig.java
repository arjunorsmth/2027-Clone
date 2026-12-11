package frc.robot.configs;

import frc.robot.subsystems.base.roller.RollerMotorSubsystemConfig;

public class EndEffectorRollerConfig {
  private final RollerMotorSubsystemConfig rollerConfig;

  public EndEffectorRollerConfig(final RollerMotorSubsystemConfig rollerConfig) {
    this.rollerConfig = rollerConfig;
  }

  /**
   * Get the servo subsystem configuration.
   *
   * @return the motor config
   */
  public RollerMotorSubsystemConfig getRollerConfig() {
    return rollerConfig; 
  }
}
