#include <Arduino.h>

#include "Pins.h"
#include "AppConfig.h"
#include "Gimbal.h"

namespace
{
    struct AxisConfig
    {
        int minSat;
        int centerLow;
        int centerHigh;
        int maxSat;
        int pointHold;
        int zeroSnap;
        bool invert;
    };

    class AxisFilter
    {
    public:
        explicit AxisFilter(const AxisConfig& config)
            : cfg(config)
        {
        }

        int update(int averagedRaw)
        {
            if (averagedRaw <= cfg.minSat)
            {
                lastOutput = applyInvert(-1000);
                initialized = true;
                return lastOutput;
            }

            if (averagedRaw >= cfg.maxSat)
            {
                lastOutput = applyInvert(1000);
                initialized = true;
                return lastOutput;
            }

            if (
                averagedRaw >= cfg.centerLow &&
                averagedRaw <= cfg.centerHigh
            )
            {
                lastOutput = 0;
                initialized = true;
                return 0;
            }

            int targetOutput = 0;

            if (averagedRaw < cfg.centerLow)
            {
                targetOutput = map(
                    averagedRaw,
                    cfg.minSat,
                    cfg.centerLow,
                    -1000,
                    0
                );
            }
            else
            {
                targetOutput = map(
                    averagedRaw,
                    cfg.centerHigh,
                    cfg.maxSat,
                    0,
                    1000
                );
            }

            targetOutput = constrain(
                targetOutput,
                -1000,
                1000
            );

            targetOutput = applyInvert(targetOutput);

            if (abs(targetOutput) <= cfg.zeroSnap)
            {
                lastOutput = 0;
                initialized = true;
                return 0;
            }

            if (!initialized)
            {
                lastOutput = targetOutput;
                initialized = true;
                return lastOutput;
            }

            const int difference = abs(
                targetOutput - lastOutput
            );

            if (difference <= cfg.pointHold)
            {
                return lastOutput;
            }

            lastOutput = targetOutput;
            return lastOutput;
        }

    private:
        AxisConfig cfg;
        int lastOutput = 0;
        bool initialized = false;

        int applyInvert(int value) const
        {
            return cfg.invert ? -value : value;
        }
    };

        const AxisConfig g1XConfig =
        {
            500, 1967, 2057, 3330, 6, 30, false
        };

        const AxisConfig g1YConfig =
        {
            450, 1986, 2086, 3300, 6, 30, false
        };

        const AxisConfig g2XConfig =
        {
            500, 1945, 2000, 3310, 6, 30, false
        };

        const AxisConfig g2YConfig =
        {
            460, 2042, 2127, 3460, 6, 30, false
        };

    //const AxisConfig g1XConfig =
    //{
    //    550, 1950, 2040, 3550, 6, 30, false
    //};

    //const AxisConfig g1YConfig =
    //{
    //    500, 1950, 2050, 3550, 6, 30, false
    //};

    //const AxisConfig g2XConfig =
    //{
    //    550, 1935, 1990, 3550, 6, 30, false
    //};

    //const AxisConfig g2YConfig =
    //{
    //    500, 1995, 2080, 3750, 6, 30, false
    //};

    AxisFilter g1FilterX(g1XConfig);
    AxisFilter g1FilterY(g1YConfig);
    AxisFilter g2FilterX(g2XConfig);
    AxisFilter g2FilterY(g2YConfig);
}

void Gimbal::begin()
{
    analogReadResolution(12);

    pinMode(Pins::GIMBAL1_X, INPUT);
    pinMode(Pins::GIMBAL1_Y, INPUT);
    pinMode(Pins::GIMBAL2_X, INPUT);
    pinMode(Pins::GIMBAL2_Y, INPUT);
}

void Gimbal::update(GimbalState& state)
{
    uint32_t sumG1X = 0;
    uint32_t sumG1Y = 0;
    uint32_t sumG2X = 0;
    uint32_t sumG2Y = 0;

    for (
        uint8_t i = 0;
        i < AppConfig::ADC_AVERAGE_SAMPLES;
        i++
    )
    {
        state.gimbal1X.raw = analogRead(Pins::GIMBAL1_X);
        state.gimbal1Y.raw = analogRead(Pins::GIMBAL1_Y);
        state.gimbal2X.raw = analogRead(Pins::GIMBAL2_X);
        state.gimbal2Y.raw = analogRead(Pins::GIMBAL2_Y);

        sumG1X += state.gimbal1X.raw;
        sumG1Y += state.gimbal1Y.raw;
        sumG2X += state.gimbal2X.raw;
        sumG2Y += state.gimbal2Y.raw;

        delayMicroseconds(AppConfig::ADC_SAMPLE_DELAY_US);
    }

    state.gimbal1X.average =
        sumG1X / AppConfig::ADC_AVERAGE_SAMPLES;

    state.gimbal1Y.average =
        sumG1Y / AppConfig::ADC_AVERAGE_SAMPLES;

    state.gimbal2X.average =
        sumG2X / AppConfig::ADC_AVERAGE_SAMPLES;

    state.gimbal2Y.average =
        sumG2Y / AppConfig::ADC_AVERAGE_SAMPLES;

    state.gimbal1X.output =
        g1FilterX.update(state.gimbal1X.average);

    state.gimbal1Y.output =
        g1FilterY.update(state.gimbal1Y.average);

    state.gimbal2X.output =
        g2FilterX.update(state.gimbal2X.average);

    state.gimbal2Y.output =
        g2FilterY.update(state.gimbal2Y.average);
    // =====================================================
    // TELEPLOT DEBUG - chỉ in 20 Hz để không spam Serial
    // =====================================================
    static uint32_t lastTeleplotMs = 0;
    const uint32_t nowMs = millis();

    if (nowMs - lastTeleplotMs >= 50)
    {
        lastTeleplotMs = nowMs;

        Serial.printf(
            ">g1x_adc:%d\n"
            ">g1y_adc:%d\n"
            ">g2x_adc:%d\n"
            ">g2y_adc:%d\n"
            ">g1x_out:%d\n"
            ">g1y_out:%d\n"
            ">g2x_out:%d\n"
            ">g2y_out:%d\n",
            state.gimbal1X.average,
            state.gimbal1Y.average,
            state.gimbal2X.average,
            state.gimbal2Y.average,
            state.gimbal1X.output,
            state.gimbal1Y.output,
            state.gimbal2X.output,
            state.gimbal2Y.output
        );
    }
}
