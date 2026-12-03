package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import java.util.Arrays;
import java.util.Queue;
import java.util.function.DoubleSupplier;

public class ModuleIOMix implements ModuleIO {
  // The variable that keeps track of the encoder's zero offset
  private final Rotation2d zeroRotation;
  // Instantiates the speed controllers for the module
  private final SparkFlex driveMotor;
  private final SparkBase turnMotor;

  // Instantiates the Absolute Encoder for the module
  private final RelativeEncoder driveEncoder;
  private final AbsoluteEncoder turnEncoder;
  // Constructs the velocity voltage controller for the drive motor
  private final SparkClosedLoopController driveController;
  // Constructs the PID Controller for the turn motor
  private final SparkClosedLoopController turnController;
  // Queues to keep track of the timestamp, drive positions, and turn positions for better accuracy
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;
  // Debouncers
  private final Debouncer driveConnectedDebounce = new Debouncer(0.5);
  private final Debouncer turnConnectedDebounce = new Debouncer(0.5);
  // Constructing the caching for the given information that will be taken from the motors

  public ModuleIOMix(int module) {
    zeroRotation =
        switch (module) {
          case 0 -> frontLeftZeroRotation;
          case 1 -> frontRightZeroRotation;
          case 2 -> backLeftZeroRotation;
          case 3 -> backRightZeroRotation;
          default -> new Rotation2d();
        };
    driveMotor =
        new SparkFlex(
            switch (module) {
              case 0 -> frontLeftDriveCanId;
              case 1 -> frontRightDriveCanId;
              case 2 -> backLeftDriveCanId;
              case 3 -> backRightDriveCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    turnMotor =
        new SparkMax(
            switch (module) {
              case 0 -> frontLeftTurnCanId;
              case 1 -> frontRightTurnCanId;
              case 2 -> backLeftTurnCanId;
              case 3 -> backRightTurnCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    // Assigns the Absolute Encoder and PID Controller to the turn motor's internal PID Controller
    // and the Abs Enc thats connected to the speed controller
    turnEncoder = turnMotor.getAbsoluteEncoder();
    turnController = turnMotor.getClosedLoopController();
    driveEncoder = driveMotor.getEncoder();
    driveController = driveMotor.getClosedLoopController();
    // Drive Motor Configs
    var driveConfig = new SparkFlexConfig();
    driveConfig.idleMode(IdleMode.kBrake);
    driveConfig.smartCurrentLimit(driveMotorCurrentLimit);
    driveConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    driveConfig.closedLoop.pid(driveKp, 0, driveKd);
    driveMotor.configure(driveConfig,ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    driveEncoder.setPosition(0);
    // Turn Motor Configurations
    var turnConfig = new SparkMaxConfig();
    turnConfig
        .inverted(turnInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(turnMotorCurrentLimit)
        .voltageCompensation(12.0);
    turnConfig
        .absoluteEncoder
        .inverted(turnEncoderInverted)
        .positionConversionFactor(turnEncoderPositionFactor)
        .velocityConversionFactor(turnEncoderVelocityFactor)
        .averageDepth(2);
    turnConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(turnPIDMinInput, turnPIDMaxInput)
        .pid(turnKp, 0.0, turnKd);
    turnConfig
        .signals
        .absoluteEncoderPositionAlwaysOn(true)
        .absoluteEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .absoluteEncoderVelocityAlwaysOn(true)
        .absoluteEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    // Tries to apply the configurations to the turn motor 5 times
    tryUntilOk(
        turnMotor,
        5,
        () ->
            turnMotor.configure(
                turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    // Registers the signals for the drive motor position and turn motor position into the odometry
    // thread for faster processing
    timestampQueue = SparkXPhoenixOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        SparkXPhoenixOdometryThread.getInstance().registerSignal(driveMotor, driveEncoder::getPosition);
    turnPositionQueue =
        SparkXPhoenixOdometryThread.getInstance()
            .registerSignal(turnMotor, turnEncoder::getPosition);
    // Assigns the cache variables to the motors specific Status Signal data
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    sparkStickyFault = false;
    inputs.drivePositionRad = driveEncoder.getPosition() * 2 * Math.PI;
    inputs.driveVelocityRadPerSec = driveEncoder.getVelocity() * 2 * Math.PI;
    inputs.driveAppliedVolts = driveMotor.getAppliedOutput();
    inputs.driveCurrentAmps = driveMotor.getOutputCurrent();
    inputs.driveConnected = true;

    sparkStickyFault = false;
    ifOk(
        turnMotor,
        turnEncoder::getPosition,
        (value) -> inputs.turnPosition = new Rotation2d(value).minus(zeroRotation));
    ifOk(turnMotor, turnEncoder::getVelocity, (value) -> inputs.turnVelocityRadPerSec = value);
    ifOk(
        turnMotor,
        new DoubleSupplier[] {turnMotor::getAppliedOutput, turnMotor::getBusVoltage},
        (values) -> inputs.turnAppliedVolts = values[0] * values[1]);
    ifOk(turnMotor, turnMotor::getOutputCurrent, (value) -> inputs.turnCurrentAmps = value);
    inputs.turnConnected = turnMotor.getLastError() == REVLibError.kOk;

    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad =
        drivePositionQueue.stream().mapToDouble((Double value) -> value * 2 * Math.PI).toArray();
    inputs.odometryTurnPositions =
        turnPositionQueue.stream()
            .map((Double value) -> new Rotation2d(value).minus(zeroRotation))
            .toArray(Rotation2d[]::new);

    int n =
        Math.min(
            inputs.odometryTimestamps.length,
            Math.min(inputs.odometryDrivePositionsRad.length, inputs.odometryTurnPositions.length));

    if (n < inputs.odometryTimestamps.length) {
      inputs.odometryTimestamps = Arrays.copyOf(inputs.odometryTimestamps, n);
    }
    if (n < inputs.odometryDrivePositionsRad.length) {
      inputs.odometryDrivePositionsRad = Arrays.copyOf(inputs.odometryDrivePositionsRad, n);
    }
    if (n < inputs.odometryTurnPositions.length) {
      inputs.odometryTurnPositions = Arrays.copyOf(inputs.odometryTurnPositions, n);
    }

    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveMotor.setVoltage(output);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnMotor.setVoltage(output);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
   driveController.setSetpoint(velocityRadPerSec, ControlType.kVelocity);
  }

  @Override
  public void setTurnPos(Rotation2d rotation) {
    double setpoint =
        MathUtil.inputModulus(
            rotation.plus(zeroRotation).getRadians(), turnPIDMinInput, turnPIDMaxInput);
    turnController.setSetpoint(setpoint, ControlType.kPosition);
  }
}
