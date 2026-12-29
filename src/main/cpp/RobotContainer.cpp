// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <wpi/commands2/InstantCommand.hpp>
#include <wpi/commands2/RunCommand.hpp>
#include <wpi/commands2/button/JoystickButton.hpp>
#include <wpi/math/util/MathUtil.hpp>

#include "Constants.h"

RobotContainer::RobotContainer(wpi::units::second_t period) : m_period{period} {
    // Initialize all of your commands and subsystems here

    // Configure the button bindings
    ConfigureBindings();

    // Configure default commands
    m_drive.SetDefaultCommand(wpi::cmd::RunCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        [this] {
            m_drive.Drive(
                -wpi::units::meters_per_second_t{ wpi::math::ApplyDeadband(
                    m_driverController.GetLeftY(), OIConstants::kDriveDeadband) },
                -wpi::units::meters_per_second_t{ wpi::math::ApplyDeadband(
                    m_driverController.GetLeftX(), OIConstants::kDriveDeadband) },
                -wpi::units::radians_per_second_t{ wpi::math::ApplyDeadband(
                    m_driverController.GetRightX(), OIConstants::kDriveDeadband) },
                true,
                m_period);
        },
        { &m_drive }));

}

/**
 * Use this method to define your button->command mappings.
 */
void RobotContainer::ConfigureBindings() {
    wpi::cmd::JoystickButton(&m_driverController, static_cast<int>(wpi::XboxController::Button::RIGHT_BUMPER))
        .WhileTrue(new wpi::cmd::RunCommand([this] { m_drive.SetX(); }, { &m_drive }));
}

/**
 * Use this to pass the autonomous command to the main {@link Robot} class.
 *
 * @return the command to run in autonomous
 */
wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
    // no auto
    return wpi::cmd::InstantCommand(
        [this]() { m_drive.Drive(0_mps, 0_mps, 0_rad_per_s, false, m_period); }).ToPtr();
}
