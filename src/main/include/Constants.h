// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <numbers>

#include <frc/trajectory/TrapezoidProfile.h>

#include <units/acceleration.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
// #include <units/current.h>
#include <units/length.h>
// #include <units/velocity.h>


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
constexpr units::meters_per_second_t kMaxSpeed = 4.8_mps;
constexpr units::radians_per_second_t kMaxAngularSpeed{2 * std::numbers::pi};

// Chassis configuration
// Distance between centers of right and left wheels on robot
constexpr units::meter_t kTrackWidth = 22.5_in;
// Distance between centers of front and back wheels on robot
constexpr units::meter_t kWheelBase = 23.0_in;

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
constexpr units::meter_t kWheelDiameter = 4_in;
constexpr units::meter_t kWheelCircumference = kWheelDiameter * std::numbers::pi;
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
}  // namespace ModuleConstants

namespace AutoConstants {
constexpr auto kMaxSpeed = 3_mps;
constexpr auto kMaxAcceleration = 3_mps_sq;
constexpr auto kMaxAngularSpeed = 3.142_rad_per_s;
constexpr auto kMaxAngularAcceleration = 3.142_rad_per_s_sq;

constexpr double kPXController = 1.0;
constexpr double kPYController = 1.0;
constexpr double kPThetaController = 1.0;

constexpr frc::TrapezoidProfile<units::radians>::Constraints
    kThetaControllerConstraints{ kMaxAngularSpeed, kMaxAngularAcceleration };
}  // namespace AutoConstants

namespace OIConstants {
constexpr int kDriverControllerPort = 0;
constexpr double kDriveDeadband = 0.05;
}  // namespace OIConstants
