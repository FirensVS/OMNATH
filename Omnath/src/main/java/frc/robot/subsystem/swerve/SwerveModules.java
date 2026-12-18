// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystem.swerve;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.subsystem.utils.Constants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import com.ctre.phoenix6.controls.PositionVoltage;

public class SwerveModules extends SubsystemBase {

  private final TalonFX DriveMotor;
  private final TalonFX SteerMotor;
  private final CANcoder ABSEncoder;

  private TalonFXConfiguration DriveMotorConfig; 
  private TalonFXConfiguration SteerMotorConfig; 

  private static Constants constantes = RobotContainer.constants_sbs;

  private final VelocityVoltage driveRequest = new VelocityVoltage(0).withSlot(0);
  private final PositionVoltage steerRequest = new PositionVoltage(0).withSlot(0);

  // private static SwerveModulePosition DrivePos;
  // private static SwerveModuleState SteerVel;

  // public void double DrivePos () {

  //   return DrivePos.getPosition();

  // }

  // public void double SteerVel () {

  //   return SteerVel.();

  // }


  public SwerveModules(int MotorDriveID, int MotorSteerID, int ABSEncoderID, String SwerveCAN) 
  {
    DriveMotor = new TalonFX(MotorDriveID, SwerveCAN);
    SteerMotor = new TalonFX(MotorSteerID, SwerveCAN);
    ABSEncoder = new CANcoder(ABSEncoderID, SwerveCAN);

    DriveConfig();
    SteerConfig();

  }

  public void DriveConfig()
  {
    DriveMotorConfig = new TalonFXConfiguration();
    DriveMotorConfig.Slot0
      .withKP(constantes.Drive_Kp)
      .withKI(constantes.Drive_Ki)
      .withKD(constantes.Drive_Kd)                                                                                                                                                                                                                                                                                
      .withKA(constantes.Drive_Ka)  
      .withKP(constantes.Drive_Kv);

    DriveMotorConfig.CurrentLimits
      .withStatorCurrentLimit(70)
      .withStatorCurrentLimitEnable(true);

    DriveMotorConfig.Feedback
      .withSensorToMechanismRatio(Constants.DRIVE_GEAR_RATIO);

  }

  public void SteerConfig() {

    SteerMotorConfig = new TalonFXConfiguration();
    SteerMotorConfig.Slot0
    .withKP(constantes.Steer_Kp)
    .withKI(constantes.Steer_Ki)
    .withKD(constantes.Steer_Kd)
    .withKA(constantes.Steer_Ka)
    .withKP(constantes.Steer_Kv);

    SteerMotorConfig.CurrentLimits
    .withStatorCurrentLimit(70)
    .withStatorCurrentLimitEnable(true);

    SteerMotorConfig.Feedback
      .withFusedCANcoder(ABSEncoder)
      .withRotorToSensorRatio(Constants.STEER_GEAR_RATIO)
      .withSensorToMechanismRatio(1.0);

    SteerMotorConfig.ClosedLoopGeneral
    .withContinuousWrap(true);
    
  }

  public void DriveMotorSet(double DriveSpeed)
  {
    DriveMotor.set(DriveSpeed);
  }

  public void SteerMotorSet(double SteerSpeed)
  {
    SteerMotor.set(SteerSpeed);
  }

  public double GetDriveVel(){

    return DriveMotor.getVelocity().getValueAsDouble();

  }

  public double getDrivePositionMeters() {

    return DriveMotor.getPosition().getValueAsDouble() * Constants.WHEEL_CIRCUMFERENCE;

  }

    public double getDriveVelocityMPS() {

      return GetDriveVel() * Constants.WHEEL_CIRCUMFERENCE;
      
    }

  public double GetSteerPos(){
    return SteerMotor.getPosition().getValueAsDouble();
  }

  public Rotation2d getSteerAngle() {
    return Rotation2d.fromRotations(GetSteerPos());
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(getDriveVelocityMPS(), getSteerAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getDrivePositionMeters(), getSteerAngle());
  } 

  public void setDesiredState(SwerveModuleState state) {

    state.optimize(getSteerAngle());

    double driveVelocityRps = state.speedMetersPerSecond / Constants.WHEEL_CIRCUMFERENCE;

    DriveMotor.setControl(driveRequest.withVelocity(driveVelocityRps));

    SteerMotor.setControl(steerRequest.withPosition(state.angle.getRotations()));

  } 

  @Override
  public void periodic() 
  {
    
  }
}
