package frc.robot.subsystems.base;

import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

public interface FusedCANCoderIO {

  @AutoLog
  class FusedCANCoderIOInputs {
    public Angle absolutePosition;
    public AngularVelocity angularVelocity;
  }

  void updateInputs(FusedCANCoderIOInputs inputs);

  void setZeroPoint();
}
