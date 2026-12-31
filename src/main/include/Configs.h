#pragma once

#include <rev/config/SparkMaxConfig.h>

#include "Constants.h"

using namespace rev::spark;

namespace Configs {
class EasySwerveModule {
 public:
  static SparkMaxConfig& DrivingConfig() {
    static SparkMaxConfig drivingConfig{};

    // Use module constants to calculate the feed forward gain. The SPARK
    // closed loop runs in native units (RPM), so kV is volts per motor RPM.
    constexpr double nominalVoltage{12.0};
    constexpr double drivingVelocityFeedForward =
        nominalVoltage / (ModuleConstants::kDrivingMotorFreeSpeedRps * 60.0);

    drivingConfig
        .SetIdleMode(SparkBaseConfig::IdleMode::kBrake)
        .SmartCurrentLimit(50);     // 70 for SparkFlex
    drivingConfig
        .closedLoop
            .SetFeedbackSensor(FeedbackSensor::kPrimaryEncoder)
            // These are example gains you may need to them for your own robot!
            // P is tuned per m/s of error, then scaled to the native units (RPM)
            // that the SPARK uses.
            .Pid(0.04 * ModuleConstants::kDrivingEncoderVelocityFactor, 0, 0)
            .OutputRange(-1, 1)
            .feedForward
                .kV(drivingVelocityFeedForward);

    return drivingConfig;
  }

  static SparkMaxConfig& TurningConfig() {
    static SparkMaxConfig turningConfig{};

    turningConfig
        .SetIdleMode(SparkBaseConfig::IdleMode::kBrake)
        .SmartCurrentLimit(20);     // 70 for SparkFlex

    turningConfig
        .absoluteEncoder
            // This applies to REV Through Bore Encoder V2 (use kREV_ThroughBoreEncoder for V1):
            .Apply(rev::EncoderPreset::kREV_ThroughBoreEncoderV2)
            // Do not invert the turning encoder, since the output shaft rotates in the same
            // direction as the steering motor in the EasySwerve Module.
            .Inverted(false);

    turningConfig
        .closedLoop
            .SetFeedbackSensor(FeedbackSensor::kAbsoluteEncoder)
            // These are example gains you may need to them for your own robot!
            // P is tuned per radian of error, then scaled to native units
            // (rotations).
            .Pid(1 * ModuleConstants::kTurningEncoderPositionFactor, 0, 0)
            .OutputRange(-1, 1)
            // Enable PID wrap around for the turning motor. This will allow the
            // PID controller to go through 0 to get to the setpoint i.e. going
            // from 350 degrees to 10 degrees will go through 0 rather than the
            // other direction which is a longer route. The range is in native
            // units (rotations).
            .PositionWrappingEnabled(true)
            .PositionWrappingInputRange(0, 1);

    return turningConfig;
  }
};
}  // namespace Configs
