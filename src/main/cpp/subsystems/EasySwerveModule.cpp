// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/EasySwerveModule.h"

#include <frc/geometry/Rotation2d.h>

#include "Configs.h"

using namespace rev::spark;

EasySwerveModule::EasySwerveModule(
    const int drivingCANId,
    const int turningCANId,
    const double chassisAngularOffset,
    const bool drivingMotorOnBottom,
    const bool turningMotorOnBottom)
    : m_drivingSpark{drivingCANId, SparkMax::MotorType::kBrushless},
      m_turningSpark{turningCANId, SparkMax::MotorType::kBrushless},
      m_drivingEncoder{m_drivingSpark.GetEncoder()},
      m_turningAbsoluteEncoder{m_turningSpark.GetAbsoluteEncoder()},
      m_drivingClosedLoopController{m_drivingSpark.GetClosedLoopController()},
      m_turningClosedLoopController{m_turningSpark.GetClosedLoopController()} {
  // Apply the respective configurations to the SPARKS. Reset parameters before
  // applying the configuration to bring the SPARK to a known good state.
  // Persist the settings to the SPARK to avoid losing them on a power cycle.
    SparkMaxConfig& drivingConfig = Configs::EasySwerveModule::DrivingConfig();
    drivingConfig.Inverted(drivingMotorOnBottom);
    m_drivingSpark.Configure(drivingConfig,
                             rev::ResetMode::kResetSafeParameters,
                             rev::PersistMode::kPersistParameters);


    SparkMaxConfig& turningConfig = Configs::EasySwerveModule::TurningConfig();
    turningConfig.Inverted(!turningMotorOnBottom);
    m_turningSpark.Configure(turningConfig,
                             rev::ResetMode::kResetSafeParameters,
                             rev::PersistMode::kPersistParameters);

    m_chassisAngularOffset = chassisAngularOffset;
    m_desiredState.angle =
        frc::Rotation2d(units::radian_t{m_turningAbsoluteEncoder.GetPosition()});
    m_drivingEncoder.SetPosition(0);
}

frc::SwerveModuleState EasySwerveModule::GetState() const {
  return {units::meters_per_second_t{m_drivingEncoder.GetVelocity()},
          units::radian_t{m_turningAbsoluteEncoder.GetPosition() -
                          m_chassisAngularOffset}};
}

frc::SwerveModulePosition EasySwerveModule::GetPosition() const {
  return {units::meter_t{m_drivingEncoder.GetPosition()},
          units::radian_t{m_turningAbsoluteEncoder.GetPosition() -
                          m_chassisAngularOffset}};
}

void EasySwerveModule::SetDesiredState(
    const frc::SwerveModuleState& desiredState) {
  // Apply chassis angular offset to the desired state.
  frc::SwerveModuleState correctedDesiredState{};
  correctedDesiredState.speed = desiredState.speed;
  correctedDesiredState.angle =
      desiredState.angle +
      frc::Rotation2d(units::radian_t{m_chassisAngularOffset});

  // Optimize the reference state to avoid spinning further than 90 degrees.
  correctedDesiredState.Optimize(
      frc::Rotation2d(units::radian_t{m_turningAbsoluteEncoder.GetPosition()}));

  m_drivingClosedLoopController.SetSetpoint(
      (double)correctedDesiredState.speed, SparkMax::ControlType::kVelocity);
  m_turningClosedLoopController.SetSetpoint(
      correctedDesiredState.angle.Radians().value(),
      SparkMax::ControlType::kPosition);

  m_desiredState = desiredState;
}

void EasySwerveModule::ResetEncoders() { m_drivingEncoder.SetPosition(0); }
