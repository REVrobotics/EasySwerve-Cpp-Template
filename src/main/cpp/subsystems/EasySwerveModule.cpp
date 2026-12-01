// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/EasySwerveModule.h"

#include "Configs.h"

using namespace rev::spark;

EasySwerveModule::EasySwerveModule(
    const wpi::CANPort busCANId,
    const int drivingCANId,
    const int turningCANId,
    const double chassisAngularOffset,
    const bool drivingMotorOnBottom,
    const bool turningMotorOnBottom)
    : m_drivingSpark{busCANId, drivingCANId, SparkMax::MotorType::kBrushless},
      m_turningSpark{busCANId, turningCANId, SparkMax::MotorType::kBrushless},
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
    m_desiredVelocity.angle = wpi::math::Rotation2d(GetTurningAngle());
    m_drivingEncoder.SetPosition(0);
}

wpi::units::radian_t EasySwerveModule::GetTurningAngle() const {
  return wpi::units::radian_t{m_turningAbsoluteEncoder.GetPosition().Get() *
                              ModuleConstants::kTurningEncoderPositionFactor};
}

wpi::math::SwerveModuleVelocity EasySwerveModule::GetVelocity() const {
  return {wpi::units::meters_per_second_t{
              m_drivingEncoder.GetVelocity().Get() *
              ModuleConstants::kDrivingEncoderVelocityFactor},
          GetTurningAngle() - wpi::units::radian_t{m_chassisAngularOffset}};
}

wpi::math::SwerveModulePosition EasySwerveModule::GetPosition() const {
  return {wpi::units::meter_t{m_drivingEncoder.GetPosition().Get() *
                              ModuleConstants::kDrivingEncoderPositionFactor},
          GetTurningAngle() - wpi::units::radian_t{m_chassisAngularOffset}};
}

void EasySwerveModule::SetDesiredVelocity(
    const wpi::math::SwerveModuleVelocity& desiredVelocity) {
  // Apply chassis angular offset to the desired velocity.
  wpi::math::SwerveModuleVelocity correctedDesiredVelocity{};
  correctedDesiredVelocity.velocity = desiredVelocity.velocity;
  correctedDesiredVelocity.angle =
      desiredVelocity.angle +
      wpi::math::Rotation2d(wpi::units::radian_t{m_chassisAngularOffset});

  wpi::math::Rotation2d encoderRotation{GetTurningAngle()};

  // Optimize the desired velocity to avoid spinning further than 90 degrees,
  // then scale velocity by cosine of angle error. This scales down movement
  // perpendicular to the desired direction of travel that can occur when
  // modules change directions. This results in smoother driving.
  auto velocity =
      correctedDesiredVelocity.Optimize(encoderRotation).CosineScale(encoderRotation);

  // The SPARK closed loop runs in native units (RPM and rotations).
  m_drivingClosedLoopController.SetSetpoint(
      velocity.velocity.value() / ModuleConstants::kDrivingEncoderVelocityFactor,
      SparkMax::ControlType::kVelocity);
  m_turningClosedLoopController.SetSetpoint(
      velocity.angle.Radians().value() /
          ModuleConstants::kTurningEncoderPositionFactor,
      SparkMax::ControlType::kPosition);

  m_desiredVelocity = desiredVelocity;
}

void EasySwerveModule::ResetEncoders() { m_drivingEncoder.SetPosition(0); }
