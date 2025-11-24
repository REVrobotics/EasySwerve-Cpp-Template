// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc/kinematics/SwerveModulePosition.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <rev/SparkMax.h>

using namespace rev::spark;

class EasySwerveModule {
 public:
  /**
   * Constructs an EasySwerveModule and configures the driving and turning motor,
   * encoder, and PID controller. This configuration is specific to the REV
   * MaxSwerve Module built with NEOs, SPARKS Max, and a Through Bore
   * Encoder.
   */
  EasySwerveModule(int driveCANId,
                   int turningCANId,
                   double chassisAngularOffset,
                   bool drivingMotorOnBottom,
                   bool turningMotorOnBottom);

  /**
   * Returns the current state of the module.
   *
   * @return The current state of the module.
   */
  frc::SwerveModuleState GetState() const;

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  frc::SwerveModulePosition GetPosition() const;

  /**
   * Sets the desired state for the module.
   *
   * @param desiredState Desired state with speed and angle.
   */
  void SetDesiredState(const frc::SwerveModuleState& state);

  /**
   * Zeroes all the SwerveModule encoders.
   */
  void ResetEncoders();

 private:
  SparkMax m_drivingSpark;
  SparkMax m_turningSpark;

  SparkRelativeEncoder m_drivingEncoder;
  SparkAbsoluteEncoder m_turningAbsoluteEncoder;

  SparkClosedLoopController m_drivingClosedLoopController;
  SparkClosedLoopController m_turningClosedLoopController;

  double m_chassisAngularOffset{0};
  frc::SwerveModuleState m_desiredState{units::meters_per_second_t{0.0},
                                        frc::Rotation2d()};
};
