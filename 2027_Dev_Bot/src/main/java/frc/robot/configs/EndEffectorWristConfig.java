package frc.robot.configs;

import frc.robot.subsystems.base.servo.ServoMotorSubsystemConfig;

public class EndEffectorWristConfig {
  private final ServoMotorSubsystemConfig servoConfig;

  public EndEffectorWristConfig(final ServoMotorSubsystemConfig servoConfig) {
    this.servoConfig = servoConfig;
  }

  /**
   * Get the servo subsystem configuration.
   *
   * @return the motor config
   */
  public ServoMotorSubsystemConfig getServoConfig() {
    return servoConfig;
  }
}
