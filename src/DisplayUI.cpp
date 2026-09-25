#include <Arduino.h>
#include <SPI.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h> // 🔥 BỔ SUNG THƯ VIỆN CẢM ỨNG

#include "Pins.h"
#include "DisplayUI.h"
#include "WebTuning.h"           // 🔥 BỔ SUNG ĐỂ GỌI HÀM LƯU FLASH


// ============================================================
// TFT & TOUCH OBJECT
// ============================================================

namespace
{
    Adafruit_ST7789 tft(
        &SPI,
        Pins::TFT_CS,
        Pins::TFT_DC,
        Pins::TFT_RST
    );

    // 🔥 Khai báo màn hình cảm ứng
    XPT2046_Touchscreen touch(Pins::TOUCH_CS);

    // ========================================================
    // TỌA ĐỘ CẢM ỨNG (Lấy từ Calibration File của mày)
    // ========================================================
    constexpr int32_t TOUCH_RAW_X_LEFT  = 3603;
    constexpr int32_t TOUCH_RAW_X_RIGHT = 422;
    constexpr int32_t TOUCH_RAW_Y_TOP    = 589;
    constexpr int32_t TOUCH_RAW_Y_BOTTOM = 3551;
    constexpr int16_t TOUCH_CAL_MARGIN = 20;
    constexpr int16_t TOUCH_MIN_Z = 100;

    // ========================================================
    // KÍCH THƯỚC MÀN HÌNH LANDSCAPE
    // ========================================================

    constexpr int16_t SCREEN_W = 320;
    constexpr int16_t SCREEN_H = 240;

    constexpr uint32_t DISPLAY_UPDATE_INTERVAL_MS = 100;

    // ========================================================
    // BỐ CỤC 4 Ô MÀN HÌNH CHÍNH
    // ========================================================
    constexpr int16_t HEADER_H = 34;
    constexpr int16_t STATUS_Y = 35;
    constexpr int16_t STATUS_H = 29;
    constexpr int16_t CARD_W = 148;
    constexpr int16_t CARD_H = 78;
    constexpr int16_t LEFT_X  = 8;
    constexpr int16_t RIGHT_X = 164;
    constexpr int16_t TOP_Y    = 68;
    constexpr int16_t BOTTOM_Y = 155;

    // ========================================================
    // 🔥 UI STATE MACHINE & NÚT BẤM (BUTTONS)
    // ========================================================
    enum class UiState
    {
        MAIN_SCREEN,
        TRIM_SCREEN,
        YAW_SCREEN
    };
    UiState currentUiState = UiState::MAIN_SCREEN;

    bool forceRedrawMain = false; 
    float originalRollOffset = 0.0f;
    float originalPitchOffset = 0.0f;

    struct ButtonRect {
        int16_t x, y, w, h;
        bool contains(int16_t tx, int16_t ty) const {
            return (tx >= x && tx <= x + w && ty >= y && ty <= y + h);
        }
    };

    // Vùng chạm nút [ TRIM ] ở màn hình chính
    ButtonRect btnTrimMain = {210, 2, 45, 30}; 
    ButtonRect btnViewMain = {58, 2, 44, 30};
    ButtonRect btnBackYaw  = {260, 2, 55, 30};

    // Các nút trên màn hình TRIM
    ButtonRect btnRollMinus  = {20,  60, 60, 40};
    ButtonRect btnRollPlus   = {240, 60, 60, 40};
    ButtonRect btnPitchMinus = {20, 120, 60, 40};
    ButtonRect btnPitchPlus  = {240,120, 60, 40};
    ButtonRect btnReset      = {120, 90, 80, 40};
    ButtonRect btnCancel     = {20, 190, 130, 40};
    ButtonRect btnSave       = {170,190, 130, 40};

    // ========================================================
    // 🔥 THUẬT TOÁN ĐỌC CẢM ỨNG (Tránh lỗi scale và xoay 90 độ)
    // ========================================================
    int32_t mapTouchValue(int32_t value, int32_t inputMin, int32_t inputMax, int32_t outputMin, int32_t outputMax)
    {
        if (inputMin == inputMax) return outputMin;
        int64_t numerator = static_cast<int64_t>(value - inputMin) * static_cast<int64_t>(outputMax - outputMin);
        int64_t denominator = static_cast<int64_t>(inputMax - inputMin);
        return outputMin + static_cast<int32_t>(numerator / denominator);
    }

    bool getTouchScreenPosition(int16_t& screenX, int16_t& screenY)
    {
        if (!touch.touched()) return false;
        TS_Point point = touch.getPoint();
        if (point.z < TOUCH_MIN_Z) return false;

        // Ép ngược trục theo đúng cấu hình panel của mày
        int32_t mappedX = mapTouchValue(point.y, TOUCH_RAW_X_LEFT, TOUCH_RAW_X_RIGHT, TOUCH_CAL_MARGIN, SCREEN_W - 1 - TOUCH_CAL_MARGIN);
        int32_t mappedY = mapTouchValue(point.x, TOUCH_RAW_Y_TOP, TOUCH_RAW_Y_BOTTOM, TOUCH_CAL_MARGIN, SCREEN_H - 1 - TOUCH_CAL_MARGIN);

        screenX = constrain(mappedX, 0, SCREEN_W - 1);
        screenY = constrain(mappedY, 0, SCREEN_H - 1);
        return true;
    }

    // ========================================================
    // VẼ CHỮ CĂN GIỮA
    // ========================================================
    void drawCenteredText(const char* text, int16_t areaX, int16_t areaY, int16_t areaW, uint8_t textSize)
    {
        int16_t textX1 = 0, textY1 = 0;
        uint16_t textW = 0, textH = 0;
        tft.setTextSize(textSize);
        tft.getTextBounds(text, 0, 0, &textX1, &textY1, &textW, &textH);
        const int16_t textX = areaX + (areaW - static_cast<int16_t>(textW)) / 2;
        tft.setCursor(textX, areaY);
        tft.print(text);
    }

    // ========================================================
    // VẼ NÚT CẢM ỨNG
    // ========================================================
    void drawButton(ButtonRect b, const char* label, uint16_t color, uint16_t textColor, uint8_t textSize = 2)
    {
        tft.fillRoundRect(b.x, b.y, b.w, b.h, 6, color);
        tft.drawRoundRect(b.x, b.y, b.w, b.h, 6, ST77XX_WHITE);
        tft.setTextColor(textColor, color);
        drawCenteredText(label, b.x, b.y + (b.h / 2) - (textSize == 2 ? 7 : 4), b.w, textSize);
    }

    // ========================================================
    // GIAO DIỆN TRIM MENU
    // ========================================================
    void drawTrimValues(const ControllerState& state)
    {
        char buf[32];
        tft.fillRect(90, 60, 140, 40, ST77XX_BLACK);
        snprintf(buf, sizeof(buf), "R: %+.2f", state.imuTuning.rollMountOffsetDeg);
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(buf, 90, 72, 140, 2);

        tft.fillRect(90, 120, 140, 40, ST77XX_BLACK);
        snprintf(buf, sizeof(buf), "P: %+.2f", state.imuTuning.pitchMountOffsetDeg);
        drawCenteredText(buf, 90, 132, 140, 2);
    }

    void drawTrimMenu(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("IMU OFFSET TRIM", 0, 12, SCREEN_W, 2);
        tft.drawFastHLine(0, 40, SCREEN_W, ST77XX_WHITE);

        drawButton(btnRollMinus, "-", 0x4208, ST77XX_WHITE);  // 0x4208 là màu Dark Grey
        drawButton(btnRollPlus, "+", 0x4208, ST77XX_WHITE);
        
        drawButton(btnPitchMinus, "-", 0x4208, ST77XX_WHITE);
        drawButton(btnPitchPlus, "+", 0x4208, ST77XX_WHITE);

        drawButton(btnReset, "0.00", ST77XX_BLUE, ST77XX_WHITE);

        drawButton(btnCancel, "HUY", ST77XX_RED, ST77XX_WHITE);
        drawButton(btnSave, "LUU", ST77XX_GREEN, ST77XX_BLACK);

        drawTrimValues(state);
    }

    void handleTrimMenuTouch(ControllerState& state, bool justTouched, int16_t tx, int16_t ty)
    {
        if (!justTouched) return;
        // ========================================================
        // 🔥 CHỐT AN TOÀN: CHẶN CẢM ỨNG NẾU ĐANG ARM
        // ========================================================
        if (state.inputs.armEnabled || state.radio.droneArmed) 
        {
            // Báo màu đỏ chót lên màn hình để phi công biết
            tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
            drawCenteredText("DISARM TO TRIM!", 0, 170, SCREEN_W, 2);

            // CHỈ cho phép bấm nút HUY để thoát, liệt toàn bộ các nút khác
            if (btnCancel.contains(tx, ty)) 
            {
                currentUiState = UiState::MAIN_SCREEN;
                forceRedrawMain = true;
            }
            return; // Thoát hàm lập tức, đéo cho chạy xuống đoạn cộng/trừ/lưu bên dưới!
        }

        bool changed = false;

        if (btnRollMinus.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg -= 0.01f; 
            changed = true;
        } else if (btnRollPlus.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg += 0.01f; 
            changed = true;
        } else if (btnPitchMinus.contains(tx, ty)) {
            state.imuTuning.pitchMountOffsetDeg -= 0.01f; 
            changed = true;
        } else if (btnPitchPlus.contains(tx, ty)) {
            state.imuTuning.pitchMountOffsetDeg += 0.01f; 
            changed = true;
        } else if (btnReset.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg = 0.0f;
            state.imuTuning.pitchMountOffsetDeg = 0.0f;
            changed = true;
        } 
        else if (btnCancel.contains(tx, ty)) 
        {
            // Trả lại RAM trị số cũ, cút về màn hình chính, không lưu Flash
            state.imuTuning.rollMountOffsetDeg = originalRollOffset;
            state.imuTuning.pitchMountOffsetDeg = originalPitchOffset;
            state.imuTuning.revision++;
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        } 
        else if (btnSave.contains(tx, ty)) 
        {
            // Gọi lệnh lưu Flash, cút về màn hình chính
            WebTuning::save();
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }

        if (changed) {
            // Giới hạn max/min
            state.imuTuning.rollMountOffsetDeg = constrain(state.imuTuning.rollMountOffsetDeg, -15.0f, 15.0f);
            state.imuTuning.pitchMountOffsetDeg = constrain(state.imuTuning.pitchMountOffsetDeg, -15.0f, 15.0f);
            
            // Kích hoạt chuông báo cho RadioLink bắn NRF sang Drone!
            state.imuTuning.revision++;
            state.imuTuning.pidRevision++;
            
            // Vẽ lại số mới lên màn hình Trim
            drawTrimValues(state);
        }
    }

    // ========================================================
    // CÁC HÀM VẼ GIAO DIỆN CHÍNH CŨ GIỮ NGUYÊN
    // ========================================================
    void drawLinkIndicator(bool linkActive, uint8_t qualityPercent, uint8_t signalBars)
    {
        // 🔥 GIẢM CHIỀU RỘNG XÓA TỪ 108 XUỐNG 104 ĐỂ KHÔNG CHẠM VÀO NÚT MENU
        tft.fillRect(105, 1, 104, 31, ST77XX_BLACK); 
        tft.fillRect(258, 1, 62, 31, ST77XX_BLACK);  // Vùng vạch sóng giữ nguyên

        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        tft.setTextSize(2);
        tft.setCursor(110, 8);

        if (!linkActive)
        {
            tft.print("LOST");
        }
        else
        {
            char linkText[16];
            snprintf(linkText, sizeof(linkText), "LINK %3u%%", qualityPercent);
            tft.print(linkText);
        }

        constexpr int16_t BAR_START_X = 262;
        constexpr int16_t BAR_BOTTOM_Y = 27;
        constexpr int16_t BAR_W = 10;
        constexpr int16_t BAR_GAP = 3;
        const int16_t barHeights[4] = { 6, 10, 14, 18 };

        for (uint8_t i = 0; i < 4; i++)
        {
            const int16_t x = BAR_START_X + i * (BAR_W + BAR_GAP);
            const int16_t height = barHeights[i];
            const int16_t y = BAR_BOTTOM_Y - height;

            if (linkActive && i < signalBars)
                tft.fillRect(x, y, BAR_W, height, ST77XX_WHITE);
            else
                tft.drawRect(x, y, BAR_W, height, ST77XX_WHITE);
        }
    }

    void drawCardFrame(int16_t x, int16_t y, const char* title, const char* unit)
    {
        tft.drawRoundRect(x, y, CARD_W, CARD_H, 7, ST77XX_WHITE);
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(title, x, y + 8, CARD_W, 2);
        drawCenteredText(unit, x, y + 64, CARD_W, 1);
    }

    void clearCardValue(int16_t x, int16_t y)
    {
        tft.fillRect(x + 5, y + 25, CARD_W - 10, 34, ST77XX_BLACK);
    }

    void drawCardValueSized(int16_t x, int16_t y, const char* value, uint8_t textSize)
    {
        clearCardValue(x, y);
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(value, x, y + 32, CARD_W, textSize);
    }

    void drawCardValue(int16_t x, int16_t y, const char* value)
    {
        drawCardValueSized(x, y, value, 3);
    }

    void drawBatteryStatus(uint8_t percent, float voltage)
    {
        tft.fillRect(1, STATUS_Y + 1, 106, STATUS_H - 2, ST77XX_BLACK);
        uint16_t color = ST77XX_GREEN;
        if (percent <= 20) color = ST77XX_RED;
        else if (percent <= 50) color = ST77XX_YELLOW;

        tft.drawRect(5, STATUS_Y + 7, 25, 13, color);
        tft.fillRect(30, STATUS_Y + 10, 3, 7, color);

        const int16_t fillWidth = static_cast<int16_t>(percent * 21 / 100);
        if (fillWidth > 0) tft.fillRect(7, STATUS_Y + 9, fillWidth, 9, color);

        char batteryText[20];
        snprintf(batteryText, sizeof(batteryText), "%3u%% %.2fV", percent, voltage);
        tft.setTextColor(color, ST77XX_BLACK);
        tft.setTextSize(1);
        tft.setCursor(38, STATUS_Y + 10);
        tft.print(batteryText);
    }

    void drawArmStatus(bool armEnabled)
    {
        constexpr int16_t ARM_X = 109;
        constexpr int16_t ARM_W = 88;
        tft.fillRect(ARM_X, STATUS_Y + 1, ARM_W, STATUS_H - 2, ST77XX_BLACK);
        const char* text = armEnabled ? "ARM ON" : "LOCKED";
        tft.setTextColor(armEnabled ? ST77XX_RED : ST77XX_GREEN, ST77XX_BLACK);
        drawCenteredText(text, ARM_X, STATUS_Y + 7, ARM_W, 2);
    }

    void drawModeStatus(FlightMode mode)
    {
        constexpr int16_t MODE_X = 199;
        constexpr int16_t MODE_W = 121;
        tft.fillRect(MODE_X, STATUS_Y + 1, MODE_W, STATUS_H - 2, ST77XX_BLACK);
        const bool positionHold = mode == FlightMode::PositionHold;
        tft.setTextColor(positionHold ? ST77XX_MAGENTA : ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText(positionHold ? "POS HOLD" : "ALT HOLD", MODE_X, STATUS_Y + 7, MODE_W, 2);
    }

    void drawDronePower(bool valid, float voltage, float current)
    {
        tft.fillRect(0, 1, 55, 31, ST77XX_BLACK);
        tft.setTextSize(1);
        if (!valid)
        {
            tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
            tft.setCursor(5, 12);
            tft.print("NO TELEMETRY");
            return;
        }
        char text[20];
        tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
        snprintf(text, sizeof(text), "D %.2fV", voltage);
        tft.setCursor(5, 4);
        tft.print(text);

        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        snprintf(text, sizeof(text), "I %.1fA", current);
        tft.setCursor(5, 18);
        tft.print(text);
    }
    void drawYawScreen(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);

        // ----------------------------
        // Header
        // ----------------------------
        drawDronePower(
            state.radio.telemetryValid,
            state.radio.droneBatteryMillivolts / 1000.0f,
            state.radio.droneCurrentMilliamps / 1000.0f
        );

        drawButton(
            btnBackYaw,
            "BACK",
            ST77XX_BLUE,
            ST77XX_WHITE,
            1
        );

        tft.drawFastHLine(
            0,
            HEADER_H - 1,
            SCREEN_W,
            ST77XX_WHITE
        );

        // ----------------------------
        // Tiêu đề
        // ----------------------------
        tft.setTextColor(
            ST77XX_CYAN,
            ST77XX_BLACK
        );

        drawCenteredText(
            "DRONE HEADING",
            0,
            43,
            SCREEN_W,
            2
        );

        // ----------------------------
        // Vòng hướng
        // ----------------------------
        constexpr int16_t CX = 160;
        constexpr int16_t CY = 125;
        constexpr int16_t R = 55;

        tft.drawCircle(
            CX,
            CY,
            R,
            ST77XX_WHITE
        );

        // 0° = mũi drone hướng lên màn hình.
        //
        // yaw + = CCW.
        const float yawRad =
    -state.radio.droneYawDeg * 0.01745329252f;

        const float sinYaw = sinf(yawRad);
        const float cosYaw = cosf(yawRad);

        const int16_t tipX =
            CX + static_cast<int16_t>(
                lroundf(sinYaw * R)
            );

        const int16_t tipY =
            CY - static_cast<int16_t>(
                lroundf(cosYaw * R)
            );

        // Trục tâm
        tft.drawLine(
            CX,
            CY,
            tipX,
            tipY,
            ST77XX_GREEN
        );

        // Đầu mũi tên
        constexpr float ARROW_ANGLE = 0.45f;
        constexpr float ARROW_LENGTH = 15.0f;

        const float leftAngle =
            yawRad + ARROW_ANGLE;

        const float rightAngle =
            yawRad - ARROW_ANGLE;

        const int16_t leftX =
            tipX - static_cast<int16_t>(
                lroundf(
                    sinf(leftAngle) *
                    ARROW_LENGTH
                )
            );

        const int16_t leftY =
            tipY + static_cast<int16_t>(
                lroundf(
                    cosf(leftAngle) *
                    ARROW_LENGTH
                )
            );

        const int16_t rightX =
            tipX - static_cast<int16_t>(
                lroundf(
                    sinf(rightAngle) *
                    ARROW_LENGTH
                )
            );

        const int16_t rightY =
            tipY + static_cast<int16_t>(
                lroundf(
                    cosf(rightAngle) *
                    ARROW_LENGTH
                )
            );

        tft.drawLine(
            tipX,
            tipY,
            leftX,
            leftY,
            ST77XX_GREEN
        );

        tft.drawLine(
            tipX,
            tipY,
            rightX,
            rightY,
            ST77XX_GREEN
        );

        // ----------------------------
        // YAW
        // ----------------------------
        char yawText[24];

        if (state.radio.telemetryValid)
        {
            snprintf(
                yawText,
                sizeof(yawText),
                "YAW %+.1f deg",
                state.radio.droneYawDeg
            );
        }
        else
        {
            snprintf(
                yawText,
                sizeof(yawText),
                "YAW --"
            );
        }

        tft.setTextColor(
            ST77XX_WHITE,
            ST77XX_BLACK
        );

        drawCenteredText(
            yawText,
            0,
            185,
            SCREEN_W,
            2
        );

        // ----------------------------
        // ALTITUDE
        // ----------------------------
        char altText[24];

        if (state.radio.telemetryValid)
        {
            snprintf(
                altText,
                sizeof(altText),
                "ALT %.0f cm",
                state.radio.droneAltitudeEstimateCm
            );
        }
        else
        {
            snprintf(
                altText,
                sizeof(altText),
                "ALT --"
            );
        }

        drawCenteredText(
            altText,
            0,
            212,
            SCREEN_W,
            2
        );
    }
    void updateYawScreen(const ControllerState& state)
{
    constexpr int16_t CX = 160;
    constexpr int16_t CY = 125;
    constexpr int16_t R  = 55;

    // Xóa riêng vùng mũi tên cũ
    tft.fillCircle(
        CX,
        CY,
        R - 1,
        ST77XX_BLACK
    );

    // Vẽ lại vòng ngoài
    tft.drawCircle(
        CX,
        CY,
        R,
        ST77XX_WHITE
    );

    // Yaw + = CCW nên phải đảo dấu khi chuyển sang
    // hệ tọa độ màn hình.
    const float yawRad =
        -state.radio.droneYawDeg *
        0.01745329252f;

    const int16_t tipX =
        CX + static_cast<int16_t>(
            lroundf(sinf(yawRad) * R)
        );

    const int16_t tipY =
        CY - static_cast<int16_t>(
            lroundf(cosf(yawRad) * R)
        );

    tft.drawLine(
        CX,
        CY,
        tipX,
        tipY,
        ST77XX_GREEN
    );

    constexpr float ARROW_ANGLE = 0.45f;
    constexpr float ARROW_LENGTH = 15.0f;

    const float leftAngle =
        yawRad + ARROW_ANGLE;

    const float rightAngle =
        yawRad - ARROW_ANGLE;

    const int16_t leftX =
        tipX - static_cast<int16_t>(
            lroundf(
                sinf(leftAngle) *
                ARROW_LENGTH
            )
        );

    const int16_t leftY =
        tipY + static_cast<int16_t>(
            lroundf(
                cosf(leftAngle) *
                ARROW_LENGTH
            )
        );

    const int16_t rightX =
        tipX - static_cast<int16_t>(
            lroundf(
                sinf(rightAngle) *
                ARROW_LENGTH
            )
        );

    const int16_t rightY =
        tipY + static_cast<int16_t>(
            lroundf(
                cosf(rightAngle) *
                ARROW_LENGTH
            )
        );

    tft.drawLine(
        tipX,
        tipY,
        leftX,
        leftY,
        ST77XX_GREEN
    );

    tft.drawLine(
        tipX,
        tipY,
        rightX,
        rightY,
        ST77XX_GREEN
    );

    // ----------------------------
    // YAW text
    // ----------------------------

    tft.fillRect(
        90,
        180,
        140,
        25,
        ST77XX_BLACK
    );

    char yawText[24];

    if (state.radio.telemetryValid)
    {
        snprintf(
            yawText,
            sizeof(yawText),
            "YAW %+.1f deg",
            state.radio.droneYawDeg
        );
    }
    else
    {
        snprintf(
            yawText,
            sizeof(yawText),
            "YAW --"
        );
    }

    tft.setTextColor(
        ST77XX_WHITE,
        ST77XX_BLACK
    );

    drawCenteredText(
        yawText,
        0,
        185,
        SCREEN_W,
        2
    );

    // ----------------------------
    // ALT text
    // ----------------------------

    tft.fillRect(
        90,
        208,
        140,
        25,
        ST77XX_BLACK
    );

    char altText[24];

    if (state.radio.telemetryValid)
    {
        snprintf(
            altText,
            sizeof(altText),
            "ALT %.0f cm",
            state.radio.droneAltitudeEstimateCm
        );
    }
    else
    {
        snprintf(
            altText,
            sizeof(altText),
            "ALT --"
        );
    }

    drawCenteredText(
        altText,
        0,
        212,
        SCREEN_W,
        2
    );
}

    void drawStaticLayout()
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);

        drawDronePower(false, 0.0f, 0.0f);
        drawLinkIndicator(false, 0, 0);

        // VIEW nằm cạnh vùng pin/dòng drone
        drawButton(
            btnViewMain,
            "VIEW",
            ST77XX_BLUE,
            ST77XX_WHITE,
            1
        );

        // MENU giữ nguyên
        drawButton(
            btnTrimMain,
            "MENU",
            ST77XX_BLUE,
            ST77XX_WHITE,
            1
        );

        tft.drawFastHLine(0, HEADER_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastHLine(0, STATUS_Y + STATUS_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastVLine(108, STATUS_Y, STATUS_H, ST77XX_WHITE);
        tft.drawFastVLine(198, STATUS_Y, STATUS_H, ST77XX_WHITE);

        drawBatteryStatus(0, 0.0f);
        drawArmStatus(false);
        drawModeStatus(FlightMode::AltitudeHold);

        drawCardFrame(LEFT_X, TOP_Y, "ALTITUDE", "cm");
        drawCardFrame(RIGHT_X, TOP_Y, "YAW RATE", "deg/s");
        drawCardFrame(LEFT_X, BOTTOM_Y, "PITCH", "degree");
        drawCardFrame(RIGHT_X, BOTTOM_Y, "ROLL", "degree");
    }
}


// ============================================================
// KHỞI TẠO MÀN HÌNH & CẢM ỨNG
// ============================================================
void DisplayUI::begin()
{
    pinMode(Pins::TFT_CS, OUTPUT);
    pinMode(Pins::TOUCH_CS, OUTPUT);
    digitalWrite(Pins::TFT_CS, HIGH);
    digitalWrite(Pins::TOUCH_CS, HIGH);

    SPI.begin(Pins::TFT_SCK, Pins::TFT_MISO, Pins::TFT_MOSI, Pins::TFT_CS);
    
    tft.init(240, 320, SPI_MODE0);
    tft.setRotation(1);
    tft.invertDisplay(false);

    // 🔥 Khởi tạo Touch
    touch.begin(SPI);
    touch.setRotation(0); 

    drawStaticLayout();

    drawCardValue(LEFT_X, TOP_Y, "--");
    drawCardValue(RIGHT_X, TOP_Y, "+0.0");
    drawCardValue(LEFT_X, BOTTOM_Y, "+0.00");
    drawCardValue(RIGHT_X, BOTTOM_Y, "+0.00");
}


// ============================================================
// CẬP NHẬT GIAO DIỆN & XỬ LÝ TOUCH
// ============================================================
void DisplayUI::update(ControllerState& state) // ĐÃ BỎ CONST!
{
    static uint32_t lastUpdateTime = 0;
    static bool lastTelemetryValid = false;
    static uint16_t lastDroneBatteryMv = 65535;
    static uint16_t lastDroneCurrentMa = 65535;
    static bool lastAltitudeTelemetryValid = false;
    static int16_t lastAltitudeEstimateCm = INT16_MIN;
    static int16_t lastYawRateDps10 = INT16_MIN;
    static int16_t lastPitchAngleCd = INT16_MIN;
    static int16_t lastRollAngleCd = INT16_MIN;
    static bool linkWasDrawn = false;
    static bool lastLinkActive = false;
    static uint8_t lastLinkQuality = 255;
    static uint8_t lastSignalBars = 255;
    static uint8_t lastBatteryPercent = 255;
    static int16_t lastBatteryCentivolts = INT16_MIN;
    static bool inputStatusWasDrawn = false;
    static bool lastArmEnabled = false;
    static FlightMode lastFlightMode = FlightMode::AltitudeHold;

    const uint32_t now = millis();

    // ========================================================
    // 🔥 1. ĐỌC VÀ XỬ LÝ SỰ KIỆN CHẠM CẢM ỨNG TRƯỚC TIÊN
    // ========================================================
    int16_t touchX, touchY;
    bool isTouched = getTouchScreenPosition(touchX, touchY);
    static bool wasTouched = false;
    bool justTouched = (isTouched && !wasTouched);
    wasTouched = isTouched;

    // 🔥 2. ĐIỀU HƯỚNG MÀN HÌNH (STATE MACHINE)
    if (currentUiState == UiState::MAIN_SCREEN)
    {
        // Khi vừa bấm từ Trim trở về, phải ép vẽ lại toàn bộ màn hình chính
        if (forceRedrawMain) 
        {
            drawStaticLayout();
            
            // Ép các biến lưu vết về trạng thái sai để vòng if bên dưới bắt buộc phải vẽ lại
            lastTelemetryValid = !state.radio.telemetryValid; 
            lastAltitudeEstimateCm = INT16_MIN;
            lastYawRateDps10 = INT16_MIN;
            lastPitchAngleCd = INT16_MIN;
            lastRollAngleCd = INT16_MIN;
            linkWasDrawn = false;
            lastBatteryPercent = 255;
            inputStatusWasDrawn = false;
            lastArmEnabled = !state.inputs.armEnabled;

            forceRedrawMain = false;
        }

        // Bắt sự kiện bấm nút [ TRIM ]
        if (justTouched && btnTrimMain.contains(touchX, touchY)) 
        {
            currentUiState = UiState::TRIM_SCREEN;
            originalRollOffset = state.imuTuning.rollMountOffsetDeg;
            originalPitchOffset = state.imuTuning.pitchMountOffsetDeg;
            drawTrimMenu(state); // Sang màn hình Trim
            return; // Dừng cập nhật 4 ô Telemetry
        }
        if (justTouched && btnViewMain.contains(touchX, touchY))
        {
            currentUiState = UiState::YAW_SCREEN;
            drawYawScreen(state);
            return;
        }
    }
    else if (currentUiState == UiState::YAW_SCREEN)
    {
        if (
            justTouched &&
            btnBackYaw.contains(touchX, touchY)
        )
        {
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }

        // Cập nhật liên tục nhưng không vẽ lại toàn bộ màn hình.
        static uint32_t lastYawUpdateMs = 0;

        if (
            static_cast<uint32_t>(
                now - lastYawUpdateMs
            ) >= 50
        )
        {
            lastYawUpdateMs = now;
            updateYawScreen(state);
        }

        return;
    }
    else if (currentUiState == UiState::TRIM_SCREEN)
    {
        // Xử lý các nút bấm trên màn hình Trim
        handleTrimMenuTouch(state, justTouched, touchX, touchY);
        return; // Khóa không cho chạy code Update bên dưới khi đang ở menu
    }


    // ========================================================
    // 3. CODE CŨ GIỮ NGUYÊN (CHỈ CHẠY KHI Ở MÀN HÌNH CHÍNH)
    // ========================================================
    if (now - lastUpdateTime < DISPLAY_UPDATE_INTERVAL_MS) return;
    lastUpdateTime = now;

    const int16_t altitudeEstimateCm = static_cast<int16_t>(constrain(lroundf(state.radio.droneAltitudeEstimateCm), -32768L, 32767L));

    char textBuffer[16];

    if (state.radio.telemetryValid != lastAltitudeTelemetryValid || altitudeEstimateCm != lastAltitudeEstimateCm)
    {
        lastAltitudeTelemetryValid = state.radio.telemetryValid;
        lastAltitudeEstimateCm = altitudeEstimateCm;
        if (!state.radio.telemetryValid) snprintf(textBuffer, sizeof(textBuffer), "--");
        else snprintf(textBuffer, sizeof(textBuffer), "%d", altitudeEstimateCm);
        drawCardValue(LEFT_X, TOP_Y, textBuffer);
    }

    if (state.command.yawRateDps10 != lastYawRateDps10)
    {
        lastYawRateDps10 = state.command.yawRateDps10;
        const float yawRateDps = state.command.yawRateDps10 / 10.0f;
        snprintf(textBuffer, sizeof(textBuffer), "%+.1f", yawRateDps);
        drawCardValue(RIGHT_X, TOP_Y, textBuffer);
    }

    if (state.command.pitchAngleCd != lastPitchAngleCd)
    {
        lastPitchAngleCd = state.command.pitchAngleCd;
        const float pitchDeg = state.command.pitchAngleCd / 100.0f;
        snprintf(textBuffer, sizeof(textBuffer), "%+.2f", pitchDeg);
        drawCardValue(LEFT_X, BOTTOM_Y, textBuffer);
    }

    if (state.command.rollAngleCd != lastRollAngleCd)
    {
        lastRollAngleCd = state.command.rollAngleCd;
        const float rollDeg = state.command.rollAngleCd / 100.0f;
        snprintf(textBuffer, sizeof(textBuffer), "%+.2f", rollDeg);
        drawCardValue(RIGHT_X, BOTTOM_Y, textBuffer);
    }

    const int16_t batteryCentivolts = static_cast<int16_t>(lroundf(state.inputs.batteryVoltage * 100.0f));

    if (state.inputs.batteryPercent != lastBatteryPercent || batteryCentivolts != lastBatteryCentivolts)
    {
        lastBatteryPercent = state.inputs.batteryPercent;
        lastBatteryCentivolts = batteryCentivolts;
        drawBatteryStatus(state.inputs.batteryPercent, state.inputs.batteryVoltage);
    }

    if (!inputStatusWasDrawn || state.inputs.armEnabled != lastArmEnabled)
    {
        lastArmEnabled = state.inputs.armEnabled;
        drawArmStatus(state.inputs.armEnabled);
    }

    if (!inputStatusWasDrawn || state.inputs.flightMode != lastFlightMode)
    {
        lastFlightMode = state.inputs.flightMode;
        drawModeStatus(state.inputs.flightMode);
    }

    if (state.radio.telemetryValid != lastTelemetryValid ||
        state.radio.droneBatteryMillivolts != lastDroneBatteryMv ||
        state.radio.droneCurrentMilliamps != lastDroneCurrentMa)
    {
        lastTelemetryValid = state.radio.telemetryValid;
        lastDroneBatteryMv = state.radio.droneBatteryMillivolts;
        lastDroneCurrentMa = state.radio.droneCurrentMilliamps;

        const float droneVoltage = state.radio.droneBatteryMillivolts / 1000.0f;
        const float droneCurrent = state.radio.droneCurrentMilliamps / 1000.0f;
        drawDronePower(state.radio.telemetryValid, droneVoltage, droneCurrent);
    }

    inputStatusWasDrawn = true;

    if (!linkWasDrawn ||
        state.radio.linkActive != lastLinkActive ||
        state.radio.linkQualityPercent != lastLinkQuality ||
        state.radio.signalBars != lastSignalBars)
    {
        linkWasDrawn = true;
        lastLinkActive = state.radio.linkActive;
        lastLinkQuality = state.radio.linkQualityPercent;
        lastSignalBars = state.radio.signalBars;
        drawLinkIndicator(state.radio.linkActive, state.radio.linkQualityPercent, state.radio.signalBars);
    }
}