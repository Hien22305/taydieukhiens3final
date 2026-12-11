#include <Arduino.h>
#include <math.h>

#include "Pins.h"
#include "ControllerInputs.h"


namespace
{
    // ========================================================
    // ĐỌC PIN
    // ========================================================

    constexpr uint32_t BATTERY_UPDATE_INTERVAL_MS =
        100;

    constexpr uint8_t BATTERY_SAMPLE_COUNT =
        12;


    // Cầu chia:
    //
    // Pin 2S+ -- 20k -- GPIO3 -- 10k -- GND
    //
    // Vpin thật = Vadc * (20k + 10k) / 10k
    //           = Vadc * 3
    constexpr float BATTERY_DIVIDER_SCALE =
        3.0f;


    // Sau này đo đồng hồ rồi chỉnh biến này.
    //
    // Ví dụ màn báo 8.20V nhưng đồng hồ là 8.10V:
    // calibration = 8.10 / 8.20
    constexpr float BATTERY_CALIBRATION =
        1.030f;


    // Lọc EMA điện áp.
    // Cập nhật 10 Hz, alpha 0.10 tương đối mượt.
    constexpr float BATTERY_FILTER_ALPHA =
        0.10f;


    // ========================================================
    // DEBOUNCE CÔNG TẮC
    // ========================================================

    constexpr uint32_t SWITCH_DEBOUNCE_MS =
        25;


    bool lastRawArmLevel = HIGH;
    bool stableArmLevel = HIGH;

    bool lastRawModeLevel = HIGH;
    bool stableModeLevel = HIGH;

    uint32_t armChangeTimeMs = 0;
    uint32_t modeChangeTimeMs = 0;


    // ========================================================
    // TRẠNG THÁI PIN
    // ========================================================

    uint32_t lastBatteryUpdateMs = 0;

    float filteredBatteryVoltage = 0.0f;

    bool batteryFilterInitialized = false;


    struct BatteryCurvePoint
    {
        float voltage;
        uint8_t percent;
    };


    // Bảng xấp xỉ pin LiPo 2S khi tải nhẹ.
    constexpr BatteryCurvePoint BATTERY_CURVE[] =
    {
        {7.00f,   0},
        {7.20f,   5},
        {7.40f,  15},
        {7.60f,  35},
        {7.80f,  55},
        {8.00f,  75},
        {8.20f,  90},
        {8.40f, 100}
    };


    uint8_t voltageToPercent(
        float voltage
    )
    {
        constexpr size_t pointCount =
            sizeof(BATTERY_CURVE) /
            sizeof(BATTERY_CURVE[0]);


        if (
            voltage <=
            BATTERY_CURVE[0].voltage
        )
        {
            return 0;
        }


        if (
            voltage >=
            BATTERY_CURVE[pointCount - 1].voltage
        )
        {
            return 100;
        }


        for (
            size_t i = 1;
            i < pointCount;
            i++
        )
        {
            if (
                voltage <=
                BATTERY_CURVE[i].voltage
            )
            {
                const BatteryCurvePoint& lower =
                    BATTERY_CURVE[i - 1];

                const BatteryCurvePoint& upper =
                    BATTERY_CURVE[i];


                const float ratio =
                    (
                        voltage -
                        lower.voltage
                    ) /
                    (
                        upper.voltage -
                        lower.voltage
                    );


                const float percent =
                    lower.percent +
                    ratio *
                    (
                        upper.percent -
                        lower.percent
                    );


                return static_cast<uint8_t>(
                    constrain(
                        lroundf(percent),
                        0,
                        100
                    )
                );
            }
        }


        return 0;
    }


    void updateDebouncedSwitch(
        uint8_t pin,
        bool& lastRawLevel,
        bool& stableLevel,
        uint32_t& changeTimeMs,
        uint32_t nowMs
    )
    {
        const bool currentRawLevel =
            digitalRead(pin);


        if (
            currentRawLevel !=
            lastRawLevel
        )
        {
            lastRawLevel =
                currentRawLevel;

            changeTimeMs =
                nowMs;
        }


        if (
            stableLevel !=
                lastRawLevel &&

            nowMs - changeTimeMs >=
                SWITCH_DEBOUNCE_MS
        )
        {
            stableLevel =
                lastRawLevel;
        }
    }


    float readBatteryVoltage()
    {
        uint32_t sumMillivolts = 0;


        for (
            uint8_t i = 0;
            i < BATTERY_SAMPLE_COUNT;
            i++
        )
        {
            sumMillivolts +=
                analogReadMilliVolts(
                    Pins::BATTERY_ADC
                );


            delayMicroseconds(
                80
            );
        }


        const float adcVoltage =
            (
                sumMillivolts /
                static_cast<float>(
                    BATTERY_SAMPLE_COUNT
                )
            ) /
            1000.0f;


        return
            adcVoltage *
            BATTERY_DIVIDER_SCALE *
            BATTERY_CALIBRATION;
    }
}


// ============================================================
// KHỞI TẠO
// ============================================================

void ControllerInputs::begin(
    ControllerInputState& state
)
{
    pinMode(
        Pins::BUTTON_ARM,
        INPUT_PULLUP
    );

    pinMode(
        Pins::BUTTON_MODE,
        INPUT_PULLUP
    );

    pinMode(
        Pins::BATTERY_ADC,
        INPUT
    );


    analogReadResolution(
        12
    );


    // Pin đầy 8.4V qua chia áp còn 2.8V,
    // cần attenuation 11 dB.
    analogSetPinAttenuation(
        Pins::BATTERY_ADC,
        ADC_11db
    );


    lastRawArmLevel =
        digitalRead(
            Pins::BUTTON_ARM
        );

    stableArmLevel =
        lastRawArmLevel;


    lastRawModeLevel =
        digitalRead(
            Pins::BUTTON_MODE
        );

    stableModeLevel =
        lastRawModeLevel;


    armChangeTimeMs =
        millis();

    modeChangeTimeMs =
        millis();


    // Ép đọc pin ngay lần đầu.
    lastBatteryUpdateMs =
        millis() -
        BATTERY_UPDATE_INTERVAL_MS;


    ControllerInputs::update(
        state
    );
}


// ============================================================
// CẬP NHẬT
// ============================================================

void ControllerInputs::update(
    ControllerInputState& state
)
{
    const uint32_t nowMs =
        millis();


    updateDebouncedSwitch(
        Pins::BUTTON_ARM,
        lastRawArmLevel,
        stableArmLevel,
        armChangeTimeMs,
        nowMs
    );


    updateDebouncedSwitch(
        Pins::BUTTON_MODE,
        lastRawModeLevel,
        stableModeLevel,
        modeChangeTimeMs,
        nowMs
    );


    // Active LOW.
    state.armEnabled =
        stableArmLevel == LOW;


    state.flightMode =
        stableModeLevel == LOW
            ? FlightMode::PositionHold
            : FlightMode::AltitudeHold;


    if (
        nowMs - lastBatteryUpdateMs <
        BATTERY_UPDATE_INTERVAL_MS
    )
    {
        return;
    }


    lastBatteryUpdateMs =
        nowMs;


    const float measuredVoltage =
        readBatteryVoltage();


    if (!batteryFilterInitialized)
    {
        filteredBatteryVoltage =
            measuredVoltage;

        batteryFilterInitialized =
            true;
    }
    else
    {
        filteredBatteryVoltage +=
            BATTERY_FILTER_ALPHA *
            (
                measuredVoltage -
                filteredBatteryVoltage
            );
    }


    state.batteryVoltage =
        filteredBatteryVoltage;


    state.batteryPercent =
        voltageToPercent(
            filteredBatteryVoltage
        );
}