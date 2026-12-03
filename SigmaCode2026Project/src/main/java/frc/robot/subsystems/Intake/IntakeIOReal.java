package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

public class IntakeIOReal implements IntakeIO {
  // Instantiates the Speed Controller
  private SparkFlex roller;
  private SparkFlexConfig rollerConfig = new SparkFlexConfig();

  public IntakeIOReal() {
    // Assigns the Speed Controller to the specified CAN ID and CAN Bus
    roller = new SparkFlex(IntakeConstants.rollerID, MotorType.kBrushless);
    // Enables and sets max current limit for the speed controller
    rollerConfig.smartCurrentLimit(IntakeConstants.rollerCurrentLimit);
    // Sets the speed controller neutral mode
    rollerConfig.idleMode(IdleMode.kCoast);
    // Applies the speed controller configurations
    roller.configure(rollerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.intakeRollerVoltage = roller.getAppliedOutput();
    inputs.intakeRollerCurrent = roller.getOutputCurrent();
    inputs.intakeRollerDisconnected = !roller.hasActiveFault();
  }

  @Override
  public void setIntakeRollerSpeed(double speed) {
    roller.set(speed);
  }

  @Override
  public void setRollerVoltage(double voltage) {
    roller.setVoltage(voltage);
  }
}
