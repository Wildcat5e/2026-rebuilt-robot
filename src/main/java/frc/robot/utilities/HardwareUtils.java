package frc.robot.utilities;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.*;

/**
 * import static frc.robot.utilities.HardwareUtils.*;
 */
public interface HardwareUtils {

    /** Resets the motor config to factory default settings. */
    static void resetMotorConfig(TalonFX... motors) {
        for (var motor : motors) {
            var config = new TalonFXConfiguration();
            motor.getConfigurator().apply(config);
        }
    }

    /**
     * Applies a gear ratio to a TalonFX motor so that getPosition(), getVelocity(), etc., automatically return
     * mechanism rotations instead of motor revolutions.
     * 
     * @param gearRatio The gear ratio to apply.
     * @param motors The TalonFX motor(s) to configure.
     */
    static void applyGearRatio(double gearRatio, TalonFX... motors) {
        for (var motor : motors) {
            var feedbackConfig = new FeedbackConfigs();
            motor.getConfigurator().refresh(feedbackConfig);
            feedbackConfig.SensorToMechanismRatio = gearRatio;
            motor.getConfigurator().apply(feedbackConfig);
        }
    }

    /**
     * Sets the rotational direction of the motor used for all controls and readings. Motor defaults to
     * CounterClockwise_Positive. Direction as seen from the front of the motor.
     */
    static void setMotorInversion(InvertedValue direction, TalonFX... motors) {
        for (var motor : motors) {
            var motorOutputConfig = new MotorOutputConfigs();
            motor.getConfigurator().refresh(motorOutputConfig);
            motorOutputConfig.Inverted = direction;
            motor.getConfigurator().apply(motorOutputConfig);
        }
    }

    /** Calls {@link TalonFX#setNeutralMode(neutralMode)} on each motor. */
    static void setNeutralMode(NeutralModeValue neutralMode, TalonFX... motors) {
        for (var motor : motors) {
            motor.setNeutralMode(neutralMode); // Code below is equivalent.
            // var motorOutputConfig = new MotorOutputConfigs();
            // motor.getConfigurator().refresh(motorOutputConfig);
            // motorOutputConfig.NeutralMode = neutralMode;
            // motor.getConfigurator().apply(motorOutputConfig);
        }
    }

    /**
     * Replaces all config in Slot0 with whatever Slot0 config you provide. This is basically only for configuring
     * onboard feedforward/PID on the motor controllers.
     */
    static void applyFeedforward(Slot0Configs feedforwardConfig, TalonFX... motors) {
        for (var motor : motors) {
            // We're replacing the entirety of Slot0 so all we need to do is apply.
            motor.getConfigurator().apply(feedforwardConfig);
            // feedforwardConfig.clone(); // Should probably clone the object (shallow copy is fine).

            // This variable has to be inside the loop since when we set config.Slot0 = feedforwardConfig we are
            // working with references and having this config variable not limited to the loop scope results in failing
            // to make the config changes to later motors in the loop due to resetting the value of feedforwardConfig.
            // var config = new TalonFXConfiguration();
            // motor.getConfigurator().refresh(config);
            // config.Slot0 = feedforwardConfig;
            // motor.getConfigurator().apply(feedforwardConfig);
        }
    }

    /**
     * Sets velocity for motor using motor controller for feedforward (VelocityVoltage). Requires kS in volts in Slot0.
     */
    static void setVelocity(double velocity, TalonFX... motors) {
        var request = new VelocityVoltage(velocity).withSlot(0);
        for (var motor : motors) {
            motor.setControl(request);
        }
    }
}
