// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <numbers>

#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/trajectory/TrapezoidProfile.hpp>

#include <wpi/units/acceleration.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/velocity.hpp>


#pragma once

/**
 * The Constants header provides a convenient place for teams to hold robot-wide
 * numerical or bool constants.  This should not be used for any other purpose.
 *
 * It is generally a good idea to place constants into subsystem- or
 * command-specific namespaces within this header, which can then be used where
 * they are needed.
 */

namespace DriveConstants {
// Driving Parameters - Note that these are not the maximum capable speeds of
// the robot, rather the allowed maximum speeds
constexpr wpi::units::meters_per_second_t kMaxVelocity = 4.8_mps;
constexpr wpi::units::radians_per_second_t kMaxAngularVelocity{2 * std::numbers::pi};

// Chassis configuration
// Distance between centers of right and left wheels on robot
constexpr wpi::units::meter_t kTrackWidth = 22.5_in;
// Distance between centers of front and back wheels on robot
constexpr wpi::units::meter_t kWheelBase = 23.0_in;

// Angular offsets of the modules relative to the chassis in radians
constexpr double kEasySwerveAngularOffsetCompensation = std::numbers::pi / 4;
constexpr double kFrontLeftChassisAngularOffset = (-std::numbers::pi / 2) + kEasySwerveAngularOffsetCompensation;
constexpr double kFrontRightChassisAngularOffset = 0 + kEasySwerveAngularOffsetCompensation;
constexpr double kRearLeftChassisAngularOffset = std::numbers::pi + kEasySwerveAngularOffsetCompensation;
constexpr double kRearRightChassisAngularOffset = (std::numbers::pi / 2) + kEasySwerveAngularOffsetCompensation;

// The EasySwerve module allows installation of the motors either on top or bottom of the module.
// These constants configure the location of the motors. The default configuration is with both
// motors on the bottom of the module.
constexpr bool kFrontLeftDrivingMotorOnBottom = true;
constexpr bool kRearLeftDrivingMotorOnBottom = true;
constexpr bool kFrontRightDrivingMotorOnBottom = true;
constexpr bool kRearRightDrivingMotorOnBottom = true;

constexpr bool kFrontLeftTurningMotorOnBottom = true;
constexpr bool kRearLeftTurningMotorOnBottom = true;
constexpr bool kFrontRightTurningMotorOnBottom = true;
constexpr bool kRearRightTurningMotorOnBottom = true;

// SPARK MAX CAN bus ports
constexpr wpi::CANPort kFrontLeftBusId = wpi::CANPort::CAN_S0;
constexpr wpi::CANPort kRearLeftBusId = wpi::CANPort::CAN_S0;
constexpr wpi::CANPort kFrontRightBusId = wpi::CANPort::CAN_S0;
constexpr wpi::CANPort kRearRightBusId = wpi::CANPort::CAN_S0;

// SPARK MAX CAN IDs
constexpr int kFrontLeftDrivingCanId = 9;
constexpr int kRearLeftDrivingCanId = 15;
constexpr int kFrontRightDrivingCanId = 11;
constexpr int kRearRightDrivingCanId = 13;

constexpr int kFrontLeftTurningCanId = 8;
constexpr int kRearLeftTurningCanId = 14;
constexpr int kFrontRightTurningCanId = 10;
constexpr int kRearRightTurningCanId = 12;
}  // namespace DriveConstants

namespace NeoMotorConstants {
constexpr auto kFreeSpeed = 5676_rpm;
}  // NeoMotorConstants

namespace ModuleConstants {
// The EasySwerve module can only be configured with one pinion gears: 12T.
constexpr int kDrivingMotorPinionTeeth = 12;

// Calculations required for driving motor conversion factors and feed forward
constexpr double kDrivingMotorFreeSpeedRps = NeoMotorConstants::kFreeSpeed.value() / 60;
constexpr wpi::units::meter_t kWheelDiameter = 4_in;
constexpr wpi::units::meter_t kWheelCircumference = kWheelDiameter * std::numbers::pi;
// 45 teeth on the wheel's bevel gear, 30 teeth on the first-stage spur gear,
// 15 teeth on the bevel pinion
constexpr double kDrivingWheelBevelGearTeeth = 45.0;
constexpr double kDrivingWheelFirstStageSpurGearTeeth = 30.0;
constexpr double kDrivingMotorBevelPinionTeeth = 15.0;
constexpr double kDrivingMotorReduction =
    (kDrivingWheelBevelGearTeeth * kDrivingWheelFirstStageSpurGearTeeth)
    / (kDrivingMotorPinionTeeth * kDrivingMotorBevelPinionTeeth);
constexpr double kDriveWheelFreeSpeedRps =
    (kDrivingMotorFreeSpeedRps * kWheelCircumference.value()) /
    kDrivingMotorReduction;

// SPARK encoders report native units (rotations and RPM), so these factors
// convert them to mechanism units.
constexpr double kDrivingEncoderPositionFactor =
    kWheelCircumference.value() / kDrivingMotorReduction;  // meters per rotation
constexpr double kDrivingEncoderVelocityFactor =
    kDrivingEncoderPositionFactor / 60.0;  // meters per second per RPM
constexpr double kTurningEncoderPositionFactor =
    2 * std::numbers::pi;  // radians per rotation
}  // namespace ModuleConstants

namespace AutoConstants {
constexpr auto kMaxVelocity = 3_mps;
constexpr auto kMaxAcceleration = 3_mps_sq;
constexpr auto kMaxAngularVelocity = 3.142_rad_per_s;
constexpr auto kMaxAngularAcceleration = 3.142_rad_per_s_sq;

constexpr double kPXController = 1.0;
constexpr double kPYController = 1.0;
constexpr double kPThetaController = 1.0;

constexpr wpi::math::TrapezoidProfile<wpi::units::radians>::Constraints
    kThetaControllerConstraints{ kMaxAngularVelocity, kMaxAngularAcceleration };
}  // namespace AutoConstants

namespace OIConstants {
constexpr int kDriverControllerPort = 0;
constexpr double kDriveDeadband = 0.05;
}  // namespace OIConstants
