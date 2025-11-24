#pragma once

#include <rev/config/SparkMaxConfig.h>

#include "Constants.h"

using namespace rev::spark;

namespace Configs {
class EasySwerveModule {
 public:
  static SparkMaxConfig& DrivingConfig() {
    static SparkMaxConfig drivingConfig{};

    // Use module constants to calculate conversion factors and feed forward
    // gain.
    constexpr double drivingFactor = ModuleConstants::kWheelDiameter.value() *
                                     std::numbers::pi /
                                     ModuleConstants::kDrivingMotorReduction;

    constexpr double nominalVoltage{12.0};
    constexpr double drivingVelocityFeedForward = nominalVoltage / ModuleConstants::kDriveWheelFreeSpeedRps;

    drivingConfig
        .SetIdleMode(SparkBaseConfig::IdleMode::kBrake)
        .SmartCurrentLimit(50);     // 70 for SparkFlex
    drivingConfig
        .encoder
            .PositionConversionFactor(drivingFactor)          // meters
            .VelocityConversionFactor(drivingFactor / 60.0);  // meters per second
    drivingConfig
        .closedLoop
            .SetFeedbackSensor(FeedbackSensor::kPrimaryEncoder)
            // These are example gains you may need to them for your own robot!
            .Pid(0.04, 0, 0)
            .OutputRange(-1, 1)
            .feedForward
                .kV(drivingVelocityFeedForward);

    return drivingConfig;
  }

  static SparkMaxConfig& TurningConfig() {
    static SparkMaxConfig turningConfig{};

    // Use module constants to calculate conversion factor
    constexpr double turningFactor = 2 * std::numbers::pi;

    turningConfig
        .SetIdleMode(SparkBaseConfig::IdleMode::kBrake)
        .SmartCurrentLimit(20);     // 70 for SparkFlex

    turningConfig
        .absoluteEncoder
            // Do not invert the turning encoder, since the output shaft rotates in the same
            // direction as the steering motor in the EasySwerve Module.
            .Inverted(false)
            .PositionConversionFactor(turningFactor)          // radians
            .VelocityConversionFactor(turningFactor / 60.0)   // radians per second
            // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for V1):
            .Apply(AbsoluteEncoderConfig::Presets::REV_ThroughBoreEncoderV2());
            
    turningConfig
        .closedLoop
            .SetFeedbackSensor(FeedbackSensor::kAbsoluteEncoder)
            // These are example gains you may need to them for your own robot!
            .Pid(1, 0, 0)
            .OutputRange(-1, 1)
            // Enable PID wrap around for the turning motor. This will allow the
            // PID controller to go through 0 to get to the setpoint i.e. going
            // from 350 degrees to 10 degrees will go through 0 rather than the
            // other direction which is a longer route.
            .PositionWrappingEnabled(true)
            .PositionWrappingInputRange(0, turningFactor);

    return turningConfig;
  }
};
}  // namespace Configs
