#include <Arduino.h>

#include "AppConfig.h"
#include "ControlMapper.h"

namespace
{
    int16_t scaleAxis(
        int axisValue,
        int16_t maximumValue,
        int8_t direction
    )
    {
        axisValue = constrain(
            axisValue,
            -1000,
            1000
        );

        long scaled =
            static_cast<long>(axisValue) *
            maximumValue *
            direction;

        if (scaled >= 0)
        {
            scaled += 500;
        }
        else
        {
            scaled -= 500;
        }

        return static_cast<int16_t>(
            scaled / 1000
        );
    }
}

void ControlMapper::update(
    const GimbalState& gimbal,
    ControlCommand& command
)
{
    // Trục ga từ bản này là vận tốc Z mục tiêu -100...+100 cm/s.
    command.throttleCommand = scaleAxis(
        gimbal.gimbal2Y.output,
        AppConfig::MAX_VERTICAL_VELOCITY_CMS,
        AppConfig::VERTICAL_VELOCITY_DIRECTION
    );

    command.yawRateDps10 = scaleAxis(
        gimbal.gimbal2X.output,
        AppConfig::MAX_YAW_RATE_DPS10,
        AppConfig::YAW_DIRECTION
    );

    command.pitchAngleCd = scaleAxis(
        gimbal.gimbal1Y.output,
        AppConfig::MAX_PITCH_ANGLE_CD,
        AppConfig::PITCH_DIRECTION
    );

    command.rollAngleCd = scaleAxis(
        gimbal.gimbal1X.output,
        AppConfig::MAX_ROLL_ANGLE_CD,
        AppConfig::ROLL_DIRECTION
    );
}
