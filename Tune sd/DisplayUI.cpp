#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h> // 🔥 BỔ SUNG THƯ VIỆN CẢM ỨNG

#include "Pins.h"
#include "DisplayUI.h"
#include "TelemetryUdp.h"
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
        MENU_SCREEN,
        TRIM_SCREEN,
        SD_LOG_SCREEN,
        WIFI_SCREEN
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

    // Vùng chạm nút MENU ở màn hình chính
    ButtonRect btnTrimMain = {266, 2, 50, 30};
    ButtonRect btnWifiMain = {212, 2, 50, 30};
    ButtonRect btnBackWifi  = {260, 2, 55, 30};
    ButtonRect btnMenuTrim  = {18, 72, 134, 58};
    ButtonRect btnMenuSd    = {168, 72, 134, 58};
    ButtonRect btnSdRecord  = {20, 176, 130, 42};
    ButtonRect btnSdStop    = {170, 176, 130, 42};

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
    void drawLinkIndicator(bool linkActive, bool statsValid, uint8_t ackPercent,
                           uint32_t retriesLastSecond, uint8_t powerLevel)
    {
        tft.fillRect(88, 1, 120, 10, ST77XX_BLACK); // Header rows: LINK, SAT, HOME.
        tft.setTextColor(linkActive ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
        static const char* const powerNames[] = {"MI", "LO", "HI", "MA"};
        const char* powerName = powerLevel < 4 ? powerNames[powerLevel] : "--";
        char text[32];
        if (linkActive && statsValid)
            snprintf(text, sizeof(text), "A%u%% R%lu %s", unsigned(ackPercent),
                     static_cast<unsigned long>(retriesLastSecond), powerName);
        else if (!linkActive && statsValid)
            snprintf(text, sizeof(text), "LOST R%lu %s",
                     static_cast<unsigned long>(retriesLastSecond), powerName);
        else
            snprintf(text, sizeof(text), "%s R-- %s", linkActive ? "A--" : "LOST", powerName);
        drawCenteredText(text, 88, 2, 120, 1);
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

    void drawModeStatus(FlightMode mode,bool active=true)
    {
        constexpr int16_t MODE_X = 199;
        constexpr int16_t MODE_W = 121;
        tft.fillRect(MODE_X, STATUS_Y + 1, MODE_W, STATUS_H - 2, ST77XX_BLACK);
        const bool positionHold = mode == FlightMode::PositionHold;
        tft.setTextColor(positionHold ? ST77XX_MAGENTA : ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText(positionHold ? (active?"POS HOLD":"POS WAIT") : "ALT HOLD", MODE_X, STATUS_Y + 7, MODE_W, 2);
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
    void drawSdIndicator(const RadioState& r, uint32_t now, bool force)
    {
        static bool previousValid = false;
        static uint8_t previousFlags = 0, previousError = 0;
        static bool previousRequested = false;
        const bool fresh = r.sdStatusValid && uint32_t(now - r.lastSdStatusMs) < 1500U;
        const uint8_t flags = fresh ? r.sdStatusFlags : 0;
        const uint8_t error = fresh ? r.sdStatusError : 0;
        if (!force && fresh == previousValid && flags == previousFlags &&
            error == previousError && r.sdLogRequested == previousRequested) return;
        previousValid = fresh;
        previousFlags = flags;
        previousError = error;
        previousRequested = r.sdLogRequested;

        tft.fillRect(61, 1, 24, 12, ST77XX_BLACK);
        uint16_t color = ST77XX_RED;
        if (fresh && (flags & RcProtocol::SD_STATUS_ERROR)) color = ST77XX_RED;
        else if (fresh && (flags & RcProtocol::SD_STATUS_RECORDING)) color = ST77XX_YELLOW;
        else if (fresh && (flags & RcProtocol::SD_STATUS_CARD_READY)) color = ST77XX_GREEN;
        else if (r.sdLogRequested) color = ST77XX_YELLOW;
        tft.setTextColor(color, ST77XX_BLACK);
        tft.setTextSize(1);
        tft.setCursor(64, 4);
        tft.print("SD");
    }

    void drawMenuScreen()
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("MENU", 0, 12, SCREEN_W, 2);
        drawButton(btnBackWifi, "BACK", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, 38, SCREEN_W, ST77XX_WHITE);
        drawButton(btnMenuTrim, "TRIM IMU", 0x4208, ST77XX_WHITE, 2);
        drawButton(btnMenuSd, "SD LOG", ST77XX_BLUE, ST77XX_WHITE, 2);
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText("OFFSET / FLIGHT RECORD", 0, 151, SCREEN_W, 1);
    }

    bool sdStatusFresh(const RadioState& r, uint32_t now)
    {
        return r.sdStatusValid && uint32_t(now - r.lastSdStatusMs) < 1500U;
    }

    void drawSdLogStatus(const ControllerState& state, bool force)
    {
        static uint32_t lastDrawMs = 0;
        static uint8_t lastFlags = 255, lastError = 255;
        static bool lastFresh = false, lastRequested = false, lastLocked = false;
        static uint32_t lastElapsed = UINT32_MAX, lastRows = UINT32_MAX, lastDropped = UINT32_MAX;
        const uint32_t now = millis();
        if (!force && uint32_t(now - lastDrawMs) < 250U) return;
        const bool fresh = sdStatusFresh(state.radio, now);
        const uint8_t flags = fresh ? state.radio.sdStatusFlags : 0;
        const uint8_t error = fresh ? state.radio.sdStatusError : 0;
        const uint32_t elapsed = fresh ? state.radio.sdElapsedMs : 0;
        const uint32_t rows = fresh ? state.radio.sdRowsWritten : 0;
        const uint32_t dropped = fresh ? state.radio.sdDroppedSamples : 0;
        const bool locked = state.inputs.armEnabled || state.radio.droneArmed ||
            (fresh && (flags & RcProtocol::SD_STATUS_ARMED));
        if (!force && fresh == lastFresh && flags == lastFlags && error == lastError &&
            state.radio.sdLogRequested == lastRequested && locked == lastLocked &&
            elapsed == lastElapsed && rows == lastRows && dropped == lastDropped) return;
        lastDrawMs = now;
        lastFresh = fresh; lastFlags = flags; lastError = error;
        lastRequested = state.radio.sdLogRequested; lastLocked = locked;
        lastElapsed = elapsed; lastRows = rows; lastDropped = dropped;

        tft.fillRect(8, 43, 304, 121, ST77XX_BLACK);
        char text[48];
        uint16_t color = ST77XX_RED;
        if (!fresh) {
            snprintf(text, sizeof(text), "SD STATUS: WAIT / LOST");
        } else if (flags & RcProtocol::SD_STATUS_ERROR) {
            const char* reason = error == RcProtocol::SD_LOG_ERROR_INIT ? "INIT/CARD" :
                error == RcProtocol::SD_LOG_ERROR_OPEN ? "OPEN FILE" :
                error == RcProtocol::SD_LOG_ERROR_WRITE ? "WRITE" : "UNKNOWN";
            snprintf(text, sizeof(text), "SD ERROR: %s", reason);
        } else if (!(flags & RcProtocol::SD_STATUS_CARD_READY)) {
            snprintf(text, sizeof(text), "NO CARD / MOUNT FAILED");
        } else if (flags & RcProtocol::SD_STATUS_RECORDING) {
            snprintf(text, sizeof(text), "RECORDING");
            color = ST77XX_YELLOW;
        } else if (state.radio.sdLogRequested) {
            snprintf(text, sizeof(text), "START REQUEST SENT...");
            color = ST77XX_YELLOW;
        } else {
            snprintf(text, sizeof(text), "CARD READY / STOPPED");
            color = ST77XX_GREEN;
        }
        tft.setTextColor(color, ST77XX_BLACK);
        drawCenteredText(text, 8, 49, 304, 1);

        if (fresh) {
            const unsigned long minutes = static_cast<unsigned long>(elapsed / 60000U);
            const unsigned long seconds = static_cast<unsigned long>((elapsed / 1000U) % 60U);
            snprintf(text, sizeof(text), "TIME %02lu:%02lu   ROWS %lu", minutes, seconds,
                static_cast<unsigned long>(rows));
            tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText(text, 8, 75, 304, 2);
            snprintf(text, sizeof(text), "BUFFER %u / %u", unsigned(state.radio.sdQueueDepth), 512U);
            drawCenteredText(text, 8, 105, 304, 1);
            snprintf(text, sizeof(text), "DROPPED %lu", static_cast<unsigned long>(dropped));
            tft.setTextColor(dropped ? ST77XX_RED : ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText(text, 8, 125, 304, 1);
        } else {
            tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText("WAITING FOR FLIGHT CONTROLLER", 8, 85, 304, 1);
        }

        const bool cardReady = fresh && (flags & RcProtocol::SD_STATUS_CARD_READY) &&
            error != RcProtocol::SD_LOG_ERROR_INIT;
        const bool recording = fresh && (flags & RcProtocol::SD_STATUS_RECORDING);
        const bool canStart = !locked && cardReady && !recording && !state.radio.sdLogRequested;
        const bool canStop = !locked && (recording || state.radio.sdLogRequested);
        drawButton(btnSdRecord, "GHI", canStart ? ST77XX_GREEN : 0x4208,
            canStart ? ST77XX_BLACK : ST77XX_WHITE, 2);
        drawButton(btnSdStop, "DUNG", canStop ? ST77XX_RED : 0x4208, ST77XX_WHITE, 2);
        if (locked) {
            tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
            drawCenteredText("DISARM DE GHI / DUNG LOG", 0, 224, SCREEN_W, 1);
        } else {
            tft.fillRect(0, 221, SCREEN_W, 17, ST77XX_BLACK);
        }
    }

    void drawSdLogScreen(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("SD LOG", 0, 12, SCREEN_W, 2);
        drawButton(btnBackWifi, "BACK", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, 38, SCREEN_W, ST77XX_WHITE);
        drawSdLogStatus(state, true);
    }

    // Four saved profiles: selecting a row requests the connection immediately.
    ButtonRect wifiRows[] = {
        {8, 43, 304, 30}, {8, 77, 304, 30},
        {8, 111, 304, 30}, {8, 145, 304, 30}
    };

    void drawWifiStatus(const ControllerState& state, bool force)
    {
        static uint32_t lastStatusMs = 0;
        static TelemetryUdp::WifiState previousState = TelemetryUdp::WifiState::Off;
        static int8_t previousSelection = -2;
        static bool previousLocked = false;
        static String previousIp;
        static String previousPc;
        const uint32_t now = millis();
        if (!force && uint32_t(now - lastStatusMs) < 200) return;
        lastStatusMs = now;
        const auto status = TelemetryUdp::wifiState();
        const int8_t selected = TelemetryUdp::selectedNetwork();
        const bool locked = state.inputs.armEnabled || state.radio.droneArmed;
        const String ip = TelemetryUdp::localAddress();
        const String pc = selected >= 0 ? TelemetryUdp::computerAddress(selected) : "";
        if (!force && status == previousState && selected == previousSelection &&
            locked == previousLocked && ip == previousIp && pc == previousPc) return;
        previousState = status;
        previousSelection = selected;
        previousLocked = locked;
        previousIp = ip;
        previousPc = pc;
        for (uint8_t i = 0; i < TelemetryUdp::networkCount() && i < 4; ++i)
        {
            const bool active = selected == static_cast<int8_t>(i);
            const uint16_t color = active ? (status == TelemetryUdp::WifiState::Connected ?
                0x0320 : ST77XX_BLUE) : 0x4208;
            drawButton(wifiRows[i], TelemetryUdp::networkName(i), color, ST77XX_WHITE, 2);
        }
        tft.fillRect(0, 181, SCREEN_W, 59, ST77XX_BLACK);
        const char* label = "CHUA CHON MANG";
        uint16_t color = ST77XX_YELLOW;
        switch (status)
        {
            case TelemetryUdp::WifiState::Connecting: label = "DANG KET NOI..."; break;
            case TelemetryUdp::WifiState::Connected: label = "DA KET NOI"; color = ST77XX_GREEN; break;
            case TelemetryUdp::WifiState::Failed: label = "THAT BAI - SE THU LAI"; color = ST77XX_RED; break;
            case TelemetryUdp::WifiState::Reconnecting: label = "MAT MANG - DANG NOI LAI"; break;
            case TelemetryUdp::WifiState::Off: break;
        }
        tft.setTextColor(color, ST77XX_BLACK);
        drawCenteredText(label, 0, 183, SCREEN_W, 1);
        char text[48];
        if (status == TelemetryUdp::WifiState::Connected)
        {
            snprintf(text, sizeof(text), "IP: %s", ip.c_str());
            tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText(text, 0, 197, SCREEN_W, 1);
            snprintf(text, sizeof(text), "PC: %s:8080", TelemetryUdp::computerAddress(selected));
            drawCenteredText(text, 0, 210, SCREEN_W, 1);
        }
        else
        {
            tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText("UDP / WEB CHI BAT KHI CO WIFI", 0, 202, SCREEN_W, 1);
        }
        tft.setTextColor(locked ? ST77XX_RED : ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(locked ? "DISARM DE CHON MANG" : "CHAM TEN MANG DE KET NOI", 0, 228, SCREEN_W, 1);
    }

    void drawWifiScreen(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("CHON WIFI", 8, 12, 240, 2);
        drawButton(btnBackWifi, "BACK", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, 36, SCREEN_W, ST77XX_WHITE);
        drawWifiStatus(state, true);
    }

    struct FlightCard { int16_t x, y, w; const char* label; const char* unit; uint16_t color; };
    const FlightCard flightCards[] = {
        {6, 68, 98, "ALTITUDE", "cm", ST77XX_WHITE},
        {6, 125, 202, "VZ - LEN / XUONG", "cm/s", ST77XX_CYAN},
        {6, 182, 202, "VXY - BAY NGANG", "cm/s", ST77XX_GREEN},
        {214, 68, 100, "YAW RATE", "deg/s", ST77XX_WHITE},
        {214, 125, 100, "PITCH", "deg", ST77XX_WHITE},
        {214, 182, 100, "ROLL", "deg", ST77XX_WHITE},
        {110, 68, 98, "D START", "m", ST77XX_YELLOW}
    };
    char lastCardText[7][24] = {};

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
        drawButton(btnWifiMain, "WIFI", ST77XX_BLUE, ST77XX_WHITE, 1);
        drawButton(btnTrimMain, "MENU", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, HEADER_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastHLine(0, STATUS_Y + STATUS_H - 1, SCREEN_W, ST77XX_WHITE);
        tft.drawFastVLine(108, STATUS_Y, STATUS_H, ST77XX_WHITE);
        tft.drawFastVLine(198, STATUS_Y, STATUS_H, ST77XX_WHITE);
        for (uint8_t i = 0; i < 7; ++i)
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
    if (currentUiState == UiState::MENU_SCREEN)
    {
        if (pressed && btnBackWifi.contains(tx, ty))
        {
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }
        if (pressed && btnMenuTrim.contains(tx, ty))
        {
            originalRollOffset = state.imuTuning.rollMountOffsetDeg;
            originalPitchOffset = state.imuTuning.pitchMountOffsetDeg;
            currentUiState = UiState::TRIM_SCREEN;
            drawTrimMenu(state);
            return;
        }
        if (pressed && btnMenuSd.contains(tx, ty))
        {
            currentUiState = UiState::SD_LOG_SCREEN;
            drawSdLogScreen(state);
            return;
        }
        return;
    }
    if (currentUiState == UiState::SD_LOG_SCREEN)
    {
        const bool locked = state.inputs.armEnabled || state.radio.droneArmed;
        if (pressed && btnBackWifi.contains(tx, ty))
        {
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }
        if (pressed && btnSdRecord.contains(tx, ty) && !locked &&
            sdStatusFresh(state.radio, now) &&
            (state.radio.sdStatusFlags & RcProtocol::SD_STATUS_CARD_READY) &&
            state.radio.sdStatusError != RcProtocol::SD_LOG_ERROR_INIT &&
            !(state.radio.sdStatusFlags & RcProtocol::SD_STATUS_RECORDING) &&
            !state.radio.sdLogRequested)
        {
            state.radio.sdLogRequested = true;
            drawSdLogStatus(state, true);
        }
        else if (pressed && btnSdStop.contains(tx, ty) && !locked &&
            (state.radio.sdLogRequested ||
             (sdStatusFresh(state.radio, now) &&
              (state.radio.sdStatusFlags & RcProtocol::SD_STATUS_RECORDING))))
        {
            state.radio.sdLogRequested = false;
            drawSdLogStatus(state, true);
        }
        drawSdLogStatus(state, false);
        return;
    }
    if (currentUiState == UiState::WIFI_SCREEN)
    {
        if (pressed && btnBackWifi.contains(tx, ty))
        {
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }
        if (pressed && !state.inputs.armEnabled && !state.radio.droneArmed)
        {
            for (uint8_t i = 0; i < TelemetryUdp::networkCount() && i < 4; ++i)
            {
                if (wifiRows[i].contains(tx, ty))
                {
                    TelemetryUdp::connectNetwork(i);
                    drawWifiStatus(state, true);
                    break;
                }
            }
        }
        drawWifiStatus(state, false);
        return;
    }
    if (pressed && btnTrimMain.contains(tx, ty))
    {
        currentUiState = UiState::MENU_SCREEN;
        drawMenuScreen();
        return;
    }
    if (pressed && btnWifiMain.contains(tx, ty))
    {
        currentUiState = UiState::WIFI_SCREEN;
        drawWifiScreen(state);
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
    drawSdIndicator(r, now, redraw);
    if (redraw || r.linkActive != lastRadio.linkActive ||
        r.ackSuccessPercent != lastRadio.ackSuccessPercent ||
        r.linkStatsValid != lastRadio.linkStatsValid ||
        r.retriesLastSecond != lastRadio.retriesLastSecond ||
        r.radioPowerLevel != lastRadio.radioPowerLevel ||
        r.telemetryValid != lastRadio.telemetryValid || r.tuneTelemetryValid != lastRadio.tuneTelemetryValid)
    {
        drawLinkIndicator(r.linkActive, r.linkStatsValid, r.ackSuccessPercent,
                          r.retriesLastSecond, r.radioPowerLevel);

    }
    // SAT/FIX belongs to the frequent UIT4 status snapshot. Native GPS
    // position/time/accuracy packets retain their own TTL for UDP consumers.
    const uint32_t displayGpsAge = uint32_t(now - r.lastTelemetryTimeMs);
    const bool displayGpsFresh =
        (r.telemetryValid || r.lastTelemetryTimeMs != 0) && displayGpsAge < 1000U;
    const bool displayGpsStale = displayGpsFresh && displayGpsAge >= 300U;
    const uint16_t displayGpsFlags = displayGpsFresh ? r.gpsUiFlags : 0;
    const uint8_t displayGpsUsed = displayGpsFresh ? r.gpsSatellitesUsed : 0;
    const uint8_t displayGpsView = displayGpsFresh ? r.gpsSatellitesView : 0;
    static uint16_t previousGpsFlags = 0;
    static bool previousGpsFresh = false;
    static bool previousGpsStale = false;
    static uint8_t previousGpsUsed = 0, previousGpsView = 0;
    if (redraw || displayGpsFlags != previousGpsFlags ||
    displayGpsFresh != previousGpsFresh ||
    displayGpsStale != previousGpsStale ||
    displayGpsUsed != previousGpsUsed || displayGpsView != previousGpsView)
    {
        previousGpsFlags=displayGpsFlags; previousGpsFresh=displayGpsFresh;
        previousGpsStale=displayGpsStale;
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
            if (fixed && !displayGpsStale) color = ST77XX_GREEN;
        }
        // Erase the whole old string (including FIX -> WAIT and digit changes).
        tft.fillRect(88, 11, 120, 11, ST77XX_BLACK);
        tft.setTextColor(color, ST77XX_BLACK);
        drawCenteredText(status, 88, 13, 120, 1);
    }
    // HOME_TFT_BEGIN: UI ownership only. Tune/debug packets must never keep
    // this indicator fresh or resurrect READY after radio telemetry expires.
    const uint8_t displayOriginState = uint8_t((r.uiSensorFlags & RcProtocol::UI_ORIGIN_STATE_MASK) >>
        RcProtocol::UI_ORIGIN_STATE_SHIFT);
    const uint8_t displayOriginProgress = uint8_t((r.uiSensorFlags & RcProtocol::UI_ORIGIN_PROGRESS_MASK) >>
        RcProtocol::UI_ORIGIN_PROGRESS_SHIFT);
    const bool displayOriginValid = TelemetryStatus::uiFresh(r, now) &&
        (r.uiSensorFlags & RcProtocol::UI_ORIGIN_PRESENT) &&
        displayOriginState <= RcProtocol::UI_ORIGIN_READY && displayOriginProgress <= 100 &&
        (displayOriginState != RcProtocol::UI_ORIGIN_READY || displayOriginProgress == 100);
    static bool previousOriginValid = false;
    static uint8_t previousOriginState = 0, previousOriginProgress = 0;
    if (redraw || displayOriginValid != previousOriginValid ||
        (displayOriginValid && (displayOriginState != previousOriginState ||
         displayOriginProgress != previousOriginProgress)))
    {
        previousOriginValid = displayOriginValid;
        previousOriginState = displayOriginState;
        previousOriginProgress = displayOriginProgress;
        char homeStatus[20];
        uint16_t homeColor = ST77XX_YELLOW;
        if (!displayOriginValid) { snprintf(homeStatus, sizeof(homeStatus), "HOME --"); homeColor = ST77XX_RED; }
        else if (displayOriginState == RcProtocol::UI_ORIGIN_READY) {
            snprintf(homeStatus, sizeof(homeStatus), "HOME READY"); homeColor = ST77XX_GREEN;
        }
        else if (displayOriginState == RcProtocol::UI_ORIGIN_COLLECT)
            snprintf(homeStatus, sizeof(homeStatus), "HOME %u%%", displayOriginProgress);
        else snprintf(homeStatus, sizeof(homeStatus), "HOME WAIT");
        tft.fillRect(88, 22, 120, 11, ST77XX_BLACK);
        tft.setTextColor(homeColor, ST77XX_BLACK);
        drawCenteredText(homeStatus, 88, 24, 120, 1);
    }
    // HOME_TFT_END
    if (redraw || state.inputs.batteryPercent != lastInputs.batteryPercent ||
        lroundf(state.inputs.batteryVoltage * 100) != lroundf(lastInputs.batteryVoltage * 100))
        drawBatteryStatus(state.inputs.batteryPercent, state.inputs.batteryVoltage);
    // These two labels retain their original meaning: pilot switch selections.
    if (redraw || state.inputs.armEnabled != lastInputs.armEnabled) drawArmStatus(state.inputs.armEnabled);
    const bool posActive=TelemetryStatus::imuFresh(r,now)&&(r.imuTelemetry.statusFlags&RcProtocol::STATE_POS_HOLD);
    static bool lastPosActive=false;
    if (redraw || state.inputs.flightMode != lastInputs.flightMode || posActive!=lastPosActive)
        drawModeStatus(state.inputs.flightMode,posActive);
    lastPosActive=posActive;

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
    const uint16_t speedFlags=TelemetryStatus::motionFlags(r,now);
    const bool predicted=(speedFlags&RcProtocol::MOTION_PREDICTED)!=0;
    const bool mixed=(speedFlags&(RcProtocol::MOTION_SOURCE_FLOW|RcProtocol::MOTION_SOURCE_GPS))==
        (RcProtocol::MOTION_SOURCE_FLOW|RcProtocol::MOTION_SOURCE_GPS);
    const uint8_t source=speedSelectionInitialized ? (predicted?3:(mixed?4:(useGpsSpeed?2:1))) : 0;
    if (redraw || source!=lastSpeedSource) {
        const FlightCard& c=flightCards[2];
        tft.fillRect(c.x+2,c.y+2,c.w-4,14,ST77XX_BLACK);
        tft.setTextColor(c.color,ST77XX_BLACK);
        drawCenteredText(source==4 ? "VXY - KF MIX" : source==2 ? "VXY - KF GPS" : (source==3 ? "VXY - KF PRED" :
            (source==1 ? "VXY - KF FLOW" : "VXY - NO SOURCE")),
            c.x,c.y+5,c.w,1);
        lastSpeedSource=source;
    }
    const float distance=TelemetryStatus::distanceFromStartM(r,now);
    if(isfinite(distance))snprintf(text,sizeof(text),"%.1f",distance);
    else snprintf(text,sizeof(text),"--");
    drawFlightValue(6,text);
    static uint16_t lastDistanceLabel=0xFFFFU;
    const uint16_t motionFlags=TelemetryStatus::motionFlags(r,now);
    const uint16_t distanceLabel=motionFlags&(RcProtocol::MOTION_SOURCE_GPS|RcProtocol::MOTION_SOURCE_FLOW|RcProtocol::MOTION_LOCAL_REFERENCE|RcProtocol::MOTION_PREDICTED);
    if(redraw||distanceLabel!=lastDistanceLabel) {
        lastDistanceLabel=distanceLabel;
        const FlightCard& c=flightCards[6];
        char label[20];
        snprintf(label,sizeof(label),"D %s - %s",(motionFlags&RcProtocol::MOTION_LOCAL_REFERENCE)?"LOCAL":"START",
            (motionFlags&RcProtocol::MOTION_PREDICTED)?"PRED":
            ((motionFlags&(RcProtocol::MOTION_SOURCE_GPS|RcProtocol::MOTION_SOURCE_FLOW))==
             (RcProtocol::MOTION_SOURCE_GPS|RcProtocol::MOTION_SOURCE_FLOW))?"MIX":
            (motionFlags&RcProtocol::MOTION_SOURCE_GPS)?"GPS":((motionFlags&RcProtocol::MOTION_SOURCE_FLOW)?"FLOW":"--"));
        tft.fillRect(c.x+2,c.y+2,c.w-4,14,ST77XX_BLACK);
        tft.setTextColor(c.color,ST77XX_BLACK);drawCenteredText(label,c.x,c.y+5,c.w,1);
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
