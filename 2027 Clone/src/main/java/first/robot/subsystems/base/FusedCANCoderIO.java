package first.robot.subsystems.base;

import org.littletonrobotics.junction.AutoLog;

import org.wpilib.units.measure.*;

public interface FusedCANCoderIO {
    
    @AutoLog
    class FusedCANCoderIOInputs {
        public Angle absolutePosition;
        public AngularVelocity angularVelocity;
    }

    void updateInputs(FusedCANCoderIOInputs inputs);

    void setZeroPoint();
}
