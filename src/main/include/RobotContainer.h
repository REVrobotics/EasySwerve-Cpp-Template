// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/driverstation/NiDsXboxController.hpp>
#include <wpi/units/time.hpp>

#include "Constants.h"
#include "subsystems/DriveSubsystem.h"

/**
 * This class is where the bulk of the robot should be declared.  Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls).  Instead, the structure of the robot (including subsystems,
 * commands, and button mappings) should be declared here.
 */
class RobotContainer {
 public:
  RobotContainer() = delete;

  explicit RobotContainer(wpi::units::second_t period);

  wpi::cmd::CommandPtr GetAutonomousCommand();

 private:
     // The driver's controller
     wpi::NiDsXboxController m_driverController{OIConstants::kDriverControllerPort};

     // The robot's main loop period, used to discretize drive commands
     const wpi::units::second_t m_period;

     // The robot's subsystems and commands are defined here...

     // The robot's subsystems
     DriveSubsystem m_drive;

     void ConfigureBindings();
};
