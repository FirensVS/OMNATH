// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystem.utils;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Constants extends SubsystemBase {


  // CONFIG PID DRIVE 18/12/26 - v1
  public final double Drive_Kp = 0.0;
  public final double Drive_Ki = 0.0;
  public final double Drive_Kd = 0.0;
  public final double Drive_Ka = 0.0;
  public final double Drive_Kv = 0.0;
  
  // CONFIG PID STEER 18/12/26 - v1
  public final double Steer_Kp = 0.0;
  public final double Steer_Ki = 0.0;
  public final double Steer_Kd = 0.0;
  public final double Steer_Ka = 0.0;
  public final double Steer_Kv = 0.0;
  
  public final static double DRIVE_GEAR_RATIO = 5.2734375;
  public final static double STEER_GEAR_RATIO = 287.0 / 11.0;

  public final static double WHEEL_DIAMETER = 0.1016;
  public final static double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * Math.PI;

  /** Creates a new Constants. */
  public Constants() 
  {


  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
