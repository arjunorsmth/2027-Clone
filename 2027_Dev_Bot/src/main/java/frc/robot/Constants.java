package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;

public class Constants {

  @SuppressWarnings("unused")
  public static final Mode simMode = Mode.SIM;

  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final boolean useMapleSim = false;
  public static final boolean tuningMode = false;
  public static boolean disableHAL = false;

  public static class BaseSubsystems {
    public static final double BASE_MOTOR_DEFAULT_ROTOR_TO_SENSOR_RATIO = 1.0;
  }

  public static class IntakeConstants {
    public static final double INTAKE_DEPLOY_ANGLE = 0.0;
    public static final double INTAKE_RETRACT_ANGLE = 0.0;
    public static final double INTAKE_HOME_ZERO = 0.0;

    public static final double INTAKE_DEPLOY_GEAR_RATIO_WITH_UNIT_CONVERSIONS = 0.0;
    public static final double INTAKE_ROLLER_GEAR_RATIO = 0.0;

    public static final double INTAKE_KP = 0.0;
    public static final double INTAKE_KI = 0.0;
    public static final double INTAKE_KD = 0.0;
    public static final double INTAKE_KS = 0.0;
    public static final double INTAKE_KV = 0.0;
    public static final double INTAKE_KG = 0.0;

    public static final double INTAKE_MOTIONMAGIC_VEL = 0.0;
    public static final double INTAKE_MOTIONMAGIC_ACCEL = 0.0;

    public static final double INTAKE_DEPLOY_STATOR_LIMIT = 0.0;
    public static final double INTAKE_DEPLOY_SUPPLY_LIMIT = 0.0;
    public static final double INTAKE_ROLLER_STATOR_LIMIT = 0.0;
    public static final double INTAKE_ROLLER_SUPPLY_LIMIT = 0.0;
  }

  public static class ElevatorConstants {
    public static final double ELEVATOR_ZERO = 0.0;
    public static final double ELEVATOR_L1 = 0.2;
    public static final double ELEVATOR_L2 = 0.4;
    public static final double ELEVATOR_L3 = 0.6;
    public static final double ELEVATOR_L4 = 1.5;
    public static final double ELEVATOR_BARGE = 1.5;

    public static final double ELEVATOR_GEAR_RATIO_WITH_UNIT_CONVERSIONS = 29.167;

    public static final double ELEVATOR_KP = 70.0;
    public static final double ELEVATOR_KI = 0.0;
    public static final double ELEVATOR_KD = 0.0;
    public static final double ELEVATOR_KS = 0.0;
    public static final double ELEVATOR_KV = 0.0;
    public static final double ELEVATOR_KG = 0.0;

    public static final double ELEVATOR_MOTIONMAGIC_VEL = 20;
    public static final double ELEVATOR_MOTIONMAGIC_ACCEL = 10;

    public static final double ELEVATOR_STATOR_LIMIT = 60;
    public static final double ELEVATOR_SUPPLY_LIMIT = 80;

    public static final double ELEVATOR_POSITION_TOLERANCE = 0.03;
    public static final double ELEVATOR_VELOCITY_TOLERANCE = 0.1;
  }

  public static class EndEffectorWristConstants {
    public static final double END_EFFECTOR_ZERO = 0.0;
    public static final double END_EFFECTOR_P1 = 20; //degrees
    public static final double END_EFFECTOR_P2 = 40;
    public static final double END_EFFECTOR_P3 = 60;
    public static final double END_EFFECTOR_P4 = 90;
    public static final double END_EFFECTOR_P5 = 120;

    public static final double END_EFFECTOR_GEAR_RATIO_WITH_UNIT_CONVERSIONS = 40.0/360.0;

    public static final double END_EFFECTOR_KP = 0.0;
    public static final double END_EFFECTOR_KI = 0.0;
    public static final double END_EFFECTOR_KD = 0.0;
    public static final double END_EFFECTOR_KS = 0.0;
    public static final double END_EFFECTOR_KV = 0.0;
    public static final double END_EFFECTOR_KG = 0.0;

    public static final double END_EFFECTOR_MOTIONMAGIC_VEL = 0.0;
    public static final double END_EFFECTOR_MOTIONMAGIC_ACCEL = 0.0;

    public static final double END_EFFECTOR_STATOR_LIMIT = 60;
    public static final double END_EFFECTOR_SUPPLY_LIMIT = 80;

    public static final double END_EFFECTOR_POSITION_TOLERANCE = 0.0;
    public static final double END_EFFECTOR_VELOCITY_TOLERANCE = 0.0;
  }

  public static final class EndEffectorRollerConstants {
    public static final double SCORING_VOLTAGE_OUTPUT = 1.0;
    public static final double END_EFFECTOR_ROLLER_GEAR_RATIO = 2.0;
  }

  public static final class FieldConstants {
    public static final Pose2d exampleScoringPose = new Pose2d(1,1,Rotation2d.k180deg);
  }

}
