// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <rev/SparkAbsoluteEncoder.h>
#include <rev/SparkClosedLoopController.h>
#include <rev/SparkMax.h>
#include <rev/SparkRelativeEncoder.h>
#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/kinematics/SwerveModulePosition.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>

using namespace rev::spark;

class EasySwerveModule {
 public:
  /**
   * Constructs an EasySwerveModule and configures the driving and turning motor,
   * encoder, and PID controller. This configuration is specific to the REV
   * MaxSwerve Module built with NEOs, SPARKS Max, and a Through Bore
   * Encoder.
   */
  EasySwerveModule(wpi::CANPort busCANId,
                   int driveCANId,
                   int turningCANId,
                   double chassisAngularOffset,
                   bool drivingMotorOnBottom,
                   bool turningMotorOnBottom);

  /**
   * Returns the current velocity of the module.
   *
   * @return The current velocity of the module.
   */
  wpi::math::SwerveModuleVelocity GetVelocity() const;

  /**
   * Returns the current position of the module.
   *
   * @return The current position of the module.
   */
  wpi::math::SwerveModulePosition GetPosition() const;

  /**
   * Sets the desired velocity for the module.
   *
   * @param desiredVelocity Desired velocity with velocity and angle.
   */
  void SetDesiredVelocity(const wpi::math::SwerveModuleVelocity& desiredVelocity);

  /**
   * Zeroes all the SwerveModule encoders.
   */
  void ResetEncoders();

 private:
  /**
   * Returns the turning encoder angle in radians, without the chassis offset.
   */
  wpi::units::radian_t GetTurningAngle() const;

  SparkMax m_drivingSpark;
  SparkMax m_turningSpark;

  SparkRelativeEncoder m_drivingEncoder;
  SparkAbsoluteEncoder m_turningAbsoluteEncoder;

  SparkClosedLoopController m_drivingClosedLoopController;
  SparkClosedLoopController m_turningClosedLoopController;

  double m_chassisAngularOffset{0};
  wpi::math::SwerveModuleVelocity m_desiredVelocity{
      wpi::units::meters_per_second_t{0.0}, wpi::math::Rotation2d()};
};
