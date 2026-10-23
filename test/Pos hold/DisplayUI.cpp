#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>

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
    // BỐ CỤC MÀN HÌNH CHÍNH
    // ========================================================
    constexpr int16_t HEADER_H = 34;
    constexpr int16_t STATUS_Y = 35;
    constexpr int16_t STATUS_H = 29;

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

    bool forceRedrawMain = true; 
    float originalRollOffset = 0.0f;
    float originalPitchOffset = 0.0f;

    struct ButtonRect {
        int16_t x, y, w, h;
        bool contains(int16_t tx, int16_t ty) const {
            return (tx >= x && tx <= x + w && ty >= y && ty <= y + h);
        }
    };

    // Vùng chạm nút [ TRIM ] ở màn hình chính
    ButtonRect btnTrimMain = {266, 2, 50, 30}; 
    ButtonRect btnViewMain = {212, 2, 50, 30};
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
        (void)signalBars;
        tft.fillRect(88, 1, 120, 15, ST77XX_BLACK); // Keep the SAT line below.
        tft.setTextColor(linkActive ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
        char text[16];
        if (linkActive) snprintf(text, sizeof(text), "LINK %u%%", qualityPercent);
        else snprintf(text, sizeof(text), "LOST");
        drawCenteredText(text, 88, 5, 120, 1);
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
        tft.fillRect(0, 1, 86, 31, ST77XX_BLACK);
        char text[20];
        tft.setTextSize(1);
        tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
        if (valid) snprintf(text, sizeof(text), "D %.2fV", voltage);
        else snprintf(text, sizeof(text), "D -- V");
        tft.setCursor(5, 4); tft.print(text);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        if (valid) snprintf(text, sizeof(text), "I %.1fA", current);
        else snprintf(text, sizeof(text), "I -- A");
        tft.setCursor(5, 18); tft.print(text);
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
        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneYawDeg)) {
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

        }

        // ----------------------------
        // YAW
        // ----------------------------
        
        char yawText[24];

        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneYawDeg))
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

        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneAltitudeEstimateCm))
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
        // Repaint only the heading body; header power must remain live too.
        // drawYawScreen uses a full redraw only when entering this page.
        constexpr int16_t CX = 160, CY = 125, R = 55;
        tft.fillRect(100, 65, 121, 116, ST77XX_BLACK);
        tft.drawCircle(CX, CY, R, ST77XX_WHITE);
        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneYawDeg))
        {
            const float a = -state.radio.droneYawDeg * 0.01745329252f;
            const int16_t x = CX + lroundf(sinf(a) * R);
            const int16_t y = CY - lroundf(cosf(a) * R);
            tft.drawLine(CX, CY, x, y, ST77XX_GREEN);
            tft.drawLine(x, y, x - lroundf(sinf(a + 0.45f) * 15),
                         y + lroundf(cosf(a + 0.45f) * 15), ST77XX_GREEN);
            tft.drawLine(x, y, x - lroundf(sinf(a - 0.45f) * 15),
                         y + lroundf(cosf(a - 0.45f) * 15), ST77XX_GREEN);
        }
        tft.fillRect(0, 182, SCREEN_W, 23, ST77XX_BLACK);
        tft.fillRect(0, 208, SCREEN_W, 25, ST77XX_BLACK);
        char text[32];
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneYawDeg)) snprintf(text, sizeof(text), "YAW %+.1f deg", state.radio.droneYawDeg);
        else snprintf(text, sizeof(text), "YAW --");
        drawCenteredText(text, 0, 185, SCREEN_W, 2);
        if (TelemetryStatus::uiFresh(state.radio,millis()) && isfinite(state.radio.droneAltitudeEstimateCm)) snprintf(text, sizeof(text), "ALT %.0f cm", state.radio.droneAltitudeEstimateCm);
        else snprintf(text, sizeof(text), "ALT --");
        drawCenteredText(text, 0, 212, SCREEN_W, 2);
        drawDronePower(state.radio.telemetryValid, state.radio.droneBatteryMillivolts / 1000.0f,
                       state.radio.droneCurrentMilliamps / 1000.0f);
    }

    struct FlightCard { int16_t x, y, w; const char* label; const char* unit; uint16_t color; };
    const FlightCard flightCards[] = {
        {6, 68, 202, "ALTITUDE", "cm", ST77XX_WHITE},
        {6, 125, 202, "VZ - LEN / XUONG", "cm/s", ST77XX_CYAN},
        {6, 182, 202, "VXY - BAY NGANG", "cm/s", ST77XX_GREEN},
        {214, 68, 100, "YAW RATE", "deg/s", ST77XX_WHITE},
        {214, 125, 100, "PITCH", "deg", ST77XX_WHITE},
        {214, 182, 100, "ROLL", "deg", ST77XX_WHITE}
    };
    char lastCardText[6][24] = {};

    void drawFlightValue(uint8_t index, const char* value)
    {
        if (strcmp(lastCardText[index], value) == 0) return;
        snprintf(lastCardText[index], sizeof(lastCardText[index]), "%s", value);
        const FlightCard& c = flightCards[index];
        tft.fillRect(c.x + 2, c.y + 17, c.w - 4, 26, ST77XX_BLACK);
        tft.setTextColor(c.color, ST77XX_BLACK);
        uint8_t size = index < 3 ? 3 : 2;
        while (size > 1 && strlen(value) * 6 * size > static_cast<unsigned>(c.w - 8)) --size;
        drawCenteredText(value, c.x, c.y + 18, c.w, size);
    }

    void drawStaticLayout()
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);
        memset(lastCardText, 0, sizeof(lastCardText));
        drawButton(btnViewMain, "VIEW", ST77XX_BLUE, ST77XX_WHITE, 1);
        drawButton(btnTrimMain, "MENU", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, HEADER_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastHLine(0, STATUS_Y + STATUS_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastVLine(108, STATUS_Y, STATUS_H, ST77XX_WHITE);
        tft.drawFastVLine(198, STATUS_Y, STATUS_H, ST77XX_WHITE);
        for (uint8_t i = 0; i < 6; ++i)
        {
            const FlightCard& c = flightCards[i];
            tft.drawRect(c.x, c.y, c.w, 54, ST77XX_WHITE);
            tft.setTextColor(c.color, ST77XX_BLACK);
            drawCenteredText(c.label, c.x, c.y + 5, c.w, 1);
            drawCenteredText(c.unit, c.x, c.y + 44, c.w, 1);
            drawFlightValue(i, "--");
        }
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


}


// ============================================================
// CẬP NHẬT GIAO DIỆN & XỬ LÝ TOUCH
// ============================================================
void DisplayUI::update(ControllerState& state)
{
    static uint32_t lastUpdateTime = 0;
    static bool wasTouched = false;
    static RadioState lastRadio;
    static ControllerInputState lastInputs;
    int16_t tx = 0, ty = 0;
    const bool touched = getTouchScreenPosition(tx, ty);
    const bool pressed = touched && !wasTouched;
    wasTouched = touched;
    const uint32_t now = millis();

    if (currentUiState == UiState::TRIM_SCREEN)
    {
        handleTrimMenuTouch(state, pressed, tx, ty);
        return;
    }
    if (currentUiState == UiState::YAW_SCREEN)
    {
        if (pressed && btnBackYaw.contains(tx, ty))
        {
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }
        if (now - lastUpdateTime >= 50)
        {
            lastUpdateTime = now;
            updateYawScreen(state);
        }
        return;
    }
    if (pressed && btnTrimMain.contains(tx, ty))
    {
        originalRollOffset = state.imuTuning.rollMountOffsetDeg;
        originalPitchOffset = state.imuTuning.pitchMountOffsetDeg;
        currentUiState = UiState::TRIM_SCREEN;
        drawTrimMenu(state);
        return;
    }
    if (pressed && btnViewMain.contains(tx, ty))
    {
        currentUiState = UiState::YAW_SCREEN;
        drawYawScreen(state);
        return;
    }
    const bool redraw = forceRedrawMain;
    if (!redraw && now - lastUpdateTime < DISPLAY_UPDATE_INTERVAL_MS) return;
    lastUpdateTime = now;
    if (redraw) { drawStaticLayout(); forceRedrawMain = false; }
    const RadioState& r = state.radio;
    if (redraw || r.telemetryValid != lastRadio.telemetryValid ||
        r.droneBatteryMillivolts != lastRadio.droneBatteryMillivolts ||
        r.droneCurrentMilliamps != lastRadio.droneCurrentMilliamps)
        drawDronePower(r.telemetryValid, r.droneBatteryMillivolts / 1000.0f, r.droneCurrentMilliamps / 1000.0f);
    if (redraw || r.linkActive != lastRadio.linkActive ||
        r.linkQualityPercent != lastRadio.linkQualityPercent ||
        r.telemetryValid != lastRadio.telemetryValid || r.tuneTelemetryValid != lastRadio.tuneTelemetryValid)
    {
        drawLinkIndicator(r.linkActive, r.linkQualityPercent, r.signalBars);

    }
    const uint16_t displayGpsFlags = TelemetryStatus::gpsFlags(r, now);
    const bool displayGpsFresh = TelemetryStatus::gpsFresh(r, now);
    const uint8_t displayGpsUsed = r.gpsTimeTelemetry.satellitesUsed;
    const uint8_t displayGpsView = r.gpsTimeTelemetry.satellitesView;
    static uint16_t previousGpsFlags = 0;
    static bool previousGpsFresh = false;
    static uint8_t previousGpsUsed = 0, previousGpsView = 0;
    if (redraw || displayGpsFlags != previousGpsFlags || displayGpsFresh != previousGpsFresh ||
        displayGpsUsed != previousGpsUsed || displayGpsView != previousGpsView)
    {
        previousGpsFlags=displayGpsFlags; previousGpsFresh=displayGpsFresh;
        previousGpsUsed=displayGpsUsed; previousGpsView=displayGpsView;
        char status[24], seen[5], used[5];
        uint16_t color = ST77XX_YELLOW;
        if (!displayGpsFresh) { snprintf(status, sizeof(status), "NO DATA"); color = ST77XX_RED; }
        else if (!(displayGpsFlags & RcProtocol::GPS_LINK)) { snprintf(status, sizeof(status), "GPS LOST"); color = ST77XX_RED; }
        else {
            if (displayGpsFlags & RcProtocol::GPS_VIEW) snprintf(seen, sizeof(seen), "%u", displayGpsView);
            else snprintf(seen, sizeof(seen), "--");
            if (displayGpsFlags & RcProtocol::GPS_USED) snprintf(used, sizeof(used), "%u", displayGpsUsed);
            else snprintf(used, sizeof(used), "--");
            const bool fixed = (displayGpsFlags & RcProtocol::GPS_FIX) != 0;
            snprintf(status, sizeof(status), "SAT %s/%s %s", used, seen, fixed ? "FIX" : "WAIT");
            if (fixed) color = ST77XX_GREEN;
        }
        // Erase the whole old string (including FIX -> WAIT and digit changes).
        tft.fillRect(88, 18, 120, 13, ST77XX_BLACK);
        tft.setTextColor(color, ST77XX_BLACK);
        drawCenteredText(status, 88, 20, 120, 1);
    }
    if (redraw || state.inputs.batteryPercent != lastInputs.batteryPercent ||
        lroundf(state.inputs.batteryVoltage * 100) != lroundf(lastInputs.batteryVoltage * 100))
        drawBatteryStatus(state.inputs.batteryPercent, state.inputs.batteryVoltage);
    // These two labels retain their original meaning: pilot switch selections.
    if (redraw || state.inputs.armEnabled != lastInputs.armEnabled) drawArmStatus(state.inputs.armEnabled);
    if (redraw || state.inputs.flightMode != lastInputs.flightMode) drawModeStatus(state.inputs.flightMode);

    char text[24];
    if (TelemetryStatus::uiFresh(r,now) && isfinite(r.droneAltitudeEstimateCm)) snprintf(text, sizeof(text), "%.0f", r.droneAltitudeEstimateCm);
    else snprintf(text, sizeof(text), "--");
    drawFlightValue(0, text);
    if (TelemetryStatus::uiFresh(r,now) && isfinite(r.droneVerticalVelocityCms)) snprintf(text, sizeof(text), "%+.1f", r.droneVerticalVelocityCms);
    else snprintf(text, sizeof(text), "--");
    drawFlightValue(1, text);
    static bool useGpsSpeed=false, speedSelectionInitialized=false;
    const float speed=TelemetryStatus::horizontalSpeedCms(r,now,useGpsSpeed,speedSelectionInitialized);
    if (isfinite(speed)) snprintf(text,sizeof(text),"%.1f",speed);
    else snprintf(text,sizeof(text),"--");
    drawFlightValue(2,text);
    // Label only; both sources remain cm/s. Redraw when source changes.
    static uint8_t lastSpeedSource=255;
    const uint8_t source=speedSelectionInitialized ? (useGpsSpeed?2:1) : 0;
    if (redraw || source!=lastSpeedSource) {
        const FlightCard& c=flightCards[2];
        tft.fillRect(c.x+2,c.y+2,c.w-4,14,ST77XX_BLACK);
        tft.setTextColor(c.color,ST77XX_BLACK);
        drawCenteredText(source==2 ? "VXY - GPS" : (source==1 ? "VXY - FLOW" : "VXY - NO SOURCE"),
            c.x,c.y+5,c.w,1);
        lastSpeedSource=source;
    }
    snprintf(text, sizeof(text), "%+.1f", state.command.yawRateDps10 / 10.0f);
    drawFlightValue(3, text);
    snprintf(text, sizeof(text), "%+.2f", state.command.pitchAngleCd / 100.0f);
    drawFlightValue(4, text);
    snprintf(text, sizeof(text), "%+.2f", state.command.rollAngleCd / 100.0f);
    drawFlightValue(5, text);
    lastRadio = r;
    lastInputs = state.inputs;
}
