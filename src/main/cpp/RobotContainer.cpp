// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <utility>

#include <frc/controller/ProfiledPIDController.h>
#include <frc/trajectory/Trajectory.h>
#include <frc/trajectory/TrajectoryGenerator.h>
#include <frc2/command/button/JoystickButton.h>
#include <frc2/command/Commands.h>
#include <frc2/command/RunCommand.h>
#include <frc2/command/SequentialCommandGroup.h>
#include <frc2/command/SwerveControllerCommand.h>

#include "Constants.h"

RobotContainer::RobotContainer() : m_driverController{ OIConstants::kDriverControllerPort } {
    // Initialize all of your commands and subsystems here

    // Configure the button bindings
    ConfigureBindings();

    // Configure default commands
    m_drive.SetDefaultCommand(frc2::RunCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        [this] {
            m_drive.Drive(
                -units::meters_per_second_t{ frc::ApplyDeadband(
                    m_driverController.GetLeftY(), OIConstants::kDriveDeadband) },
                -units::meters_per_second_t{ frc::ApplyDeadband(
                    m_driverController.GetLeftX(), OIConstants::kDriveDeadband) },
                -units::radians_per_second_t{ frc::ApplyDeadband(
                    m_driverController.GetRightX(), OIConstants::kDriveDeadband) },
                true);
        },
        { &m_drive }));

}

/**
 * Use this method to define your button->command mappings.
 */
void RobotContainer::ConfigureBindings() {
    frc2::JoystickButton(&m_driverController, frc::XboxController::Button::kRightBumper)
        .WhileTrue(new frc2::RunCommand([this] { m_drive.SetX(); }, { &m_drive }));
}

/**
 * Use this to pass the autonomous command to the main {@link Robot} class.
 *
 * @return the command to run in autonomous
 */
frc2::CommandPtr RobotContainer::GetAutonomousCommand() {
    // Set up config for trajectory
    frc::TrajectoryConfig config(
        AutoConstants::kMaxSpeed,
        AutoConstants::kMaxAcceleration);
    // Add kinematics to ensure max speed is actually obeyed
    config.SetKinematics(m_drive.kDriveKinematics);

    // An example trajectory to follow.  All units in meters.
    auto exampleTrajectory = frc::TrajectoryGenerator::GenerateTrajectory(
        // Start at the origin facing the +X direction
        frc::Pose2d{ 0_m, 0_m, 0_deg },
        // Pass through these two interior waypoints, making an 's' curve path
        { frc::Translation2d{1_m, 1_m}, frc::Translation2d{2_m, -1_m} },
        // End 3 meters straight ahead of where we started, facing forward
        frc::Pose2d{ 3_m, 0_m, 0_deg },
        // Pass the config
        config);

    frc::ProfiledPIDController<units::radians> thetaController{
        AutoConstants::kPThetaController, 0, 0,
        AutoConstants::kThetaControllerConstraints };

    thetaController.EnableContinuousInput(
        units::radian_t{ -std::numbers::pi },
        units::radian_t{ std::numbers::pi });

    frc2::CommandPtr swerveControllerCommand = frc2::SwerveControllerCommand<4>(
        exampleTrajectory, [this]() { return m_drive.GetPose(); },

        m_drive.kDriveKinematics,

        frc::PIDController{ AutoConstants::kPXController, 0, 0 },
        frc::PIDController{ AutoConstants::kPYController, 0, 0 }, thetaController,

        [this](auto moduleStates) { m_drive.SetModuleStates(moduleStates); },

        { &m_drive })
        .ToPtr();

    // Reset odometry to the starting pose of the trajectory.
    m_drive.ResetOdometry(exampleTrajectory.InitialPose());

    // no auto
    return frc2::cmd::Sequence(
        std::move(swerveControllerCommand),
        frc2::InstantCommand(
            [this]() { m_drive.Drive(0_mps, 0_mps, 0_rad_per_s, false); }, {}).ToPtr());
}
