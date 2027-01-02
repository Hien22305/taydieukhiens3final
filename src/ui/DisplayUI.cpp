#include <Arduino.h>
#include <SPI.h>
#include <math.h>
#include <string.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h> // 🔥 BỔ SUNG THƯ VIỆN CẢM ỨNG

#include "TxConfig.h"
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
        TRIM_SCREEN,
        WIFI_SCREEN
    };
    UiState currentUiState = UiState::MAIN_SCREEN;

    bool forceRedrawMain = true; 
    float originalRollOffset = 0.0f;
    float originalPitchOffset = 0.0f;
    uint16_t originalRthAltitudeM = 15;

    struct ButtonRect {
        int16_t x, y, w, h;
        bool contains(int16_t tx, int16_t ty) const {
            return (tx >= x && tx <= x + w && ty >= y && ty <= y + h);
        }
    };

    // Vùng chạm nút ở màn hình chính
    ButtonRect btnTrimMain = {286, 2, 32, 30};
    ButtonRect btnWifiMain = {252, 2, 32, 30};
    ButtonRect btnBackWifi  = {260, 2, 55, 30};
    ButtonRect btnRec = {210, 2, 40, 30};
    ButtonRect btnRthMain = {110, 125, 98, 54};

    // Các nút trên màn hình MENU (OFFSET & RTH)
    ButtonRect btnRollMinus  = {16,  42, 52, 38};
    ButtonRect btnRollPlus   = {204, 42, 52, 38};
    ButtonRect btnReset      = {262, 42, 44, 38};
    ButtonRect btnPitchMinus = {16,  88, 52, 38};
    ButtonRect btnPitchPlus  = {204, 88, 52, 38};
    ButtonRect btnRthMinus   = {16, 134, 52, 38};
    ButtonRect btnRthPlus    = {204,134, 52, 38};
    ButtonRect btnRthReset   = {262,134, 44, 38};
    ButtonRect btnCancel     = {20, 192, 130, 40};
    ButtonRect btnSave       = {170,192, 130, 40};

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
    // GIAO DIỆN MENU (OFFSET & RTH ALTITUDE)
    // ========================================================
    void drawTrimValues(const ControllerState& state)
    {
        char buf[32];
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);

        tft.fillRect(72, 42, 128, 38, ST77XX_BLACK);
        snprintf(buf, sizeof(buf), "R:%+.2f", state.imuTuning.rollMountOffsetDeg);
        drawCenteredText(buf, 72, 54, 128, 2);

        tft.fillRect(72, 88, 128, 38, ST77XX_BLACK);
        snprintf(buf, sizeof(buf), "P:%+.2f", state.imuTuning.pitchMountOffsetDeg);
        drawCenteredText(buf, 72, 100, 128, 2);

        tft.fillRect(72, 134, 128, 38, ST77XX_BLACK);
        snprintf(buf, sizeof(buf), "RTH:%um", unsigned(state.imuTuning.rthAltitudeM));
        tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
        drawCenteredText(buf, 72, 146, 128, 2);
    }

    void drawTrimMenu(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("OFFSET & RTH MENU", 0, 10, SCREEN_W, 2);
        tft.drawFastHLine(0, 34, SCREEN_W, ST77XX_WHITE);

        drawButton(btnRollMinus, "-", 0x4208, ST77XX_WHITE);
        drawButton(btnRollPlus, "+", 0x4208, ST77XX_WHITE);
        drawButton(btnReset, "0.0", ST77XX_BLUE, ST77XX_WHITE, 1);

        drawButton(btnPitchMinus, "-", 0x4208, ST77XX_WHITE);
        drawButton(btnPitchPlus, "+", 0x4208, ST77XX_WHITE);

        drawButton(btnRthMinus, "-", 0x4208, ST77XX_WHITE);
        drawButton(btnRthPlus, "+", 0x4208, ST77XX_WHITE);
        drawButton(btnRthReset, "15m", ST77XX_BLUE, ST77XX_WHITE, 1);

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
            tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
            drawCenteredText("DISARM TO EDIT!", 0, 175, SCREEN_W, 2);

            if (btnCancel.contains(tx, ty)) 
            {
                currentUiState = UiState::MAIN_SCREEN;
                forceRedrawMain = true;
            }
            return;
        }

        bool imuChanged = false;
        bool rthChanged = false;

        if (btnRollMinus.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg -= 0.01f; 
            imuChanged = true;
        } else if (btnRollPlus.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg += 0.01f; 
            imuChanged = true;
        } else if (btnPitchMinus.contains(tx, ty)) {
            state.imuTuning.pitchMountOffsetDeg -= 0.01f; 
            imuChanged = true;
        } else if (btnPitchPlus.contains(tx, ty)) {
            state.imuTuning.pitchMountOffsetDeg += 0.01f; 
            imuChanged = true;
        } else if (btnReset.contains(tx, ty)) {
            state.imuTuning.rollMountOffsetDeg = 0.0f;
            state.imuTuning.pitchMountOffsetDeg = 0.0f;
            imuChanged = true;
        } else if (btnRthMinus.contains(tx, ty)) {
            if (state.imuTuning.rthAltitudeM > 3) state.imuTuning.rthAltitudeM--;
            rthChanged = true;
        } else if (btnRthPlus.contains(tx, ty)) {
            if (state.imuTuning.rthAltitudeM < 50) state.imuTuning.rthAltitudeM++;
            rthChanged = true;
        } else if (btnRthReset.contains(tx, ty)) {
            state.imuTuning.rthAltitudeM = 15;
            rthChanged = true;
        } 
        else if (btnCancel.contains(tx, ty)) 
        {
            state.imuTuning.rollMountOffsetDeg = originalRollOffset;
            state.imuTuning.pitchMountOffsetDeg = originalPitchOffset;
            state.imuTuning.rthAltitudeM = originalRthAltitudeM;
            state.imuTuning.revision++;
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        } 
        else if (btnSave.contains(tx, ty)) 
        {
            WebTuning::save();
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }

        if (imuChanged || rthChanged) {
            state.imuTuning.rollMountOffsetDeg = constrain(state.imuTuning.rollMountOffsetDeg, -15.0f, 15.0f);
            state.imuTuning.pitchMountOffsetDeg = constrain(state.imuTuning.pitchMountOffsetDeg, -15.0f, 15.0f);
            state.imuTuning.rthAltitudeM = constrain(state.imuTuning.rthAltitudeM, static_cast<uint16_t>(3), static_cast<uint16_t>(50));
            if (imuChanged) {
                state.imuTuning.revision++;
                state.imuTuning.pidRevision++;
            }
            drawTrimValues(state);
        }
    }

    // ========================================================
    // CÁC HÀM VẼ GIAO DIỆN CHÍNH CŨ GIỮ NGUYÊN
    // ========================================================
    // Display age only. Radio/control validity retain their own deadlines.
    constexpr uint32_t DISPLAY_WARN_MS=1000, DISPLAY_HOLD_MS=3000;
    constexpr uint32_t DL_WARN_MS=1000, DL_HOLD_MS=2500;
    struct PercentDisplay {
        uint8_t value=255;
        uint32_t changed=0;
        void update(uint8_t pct,bool known,bool stale,uint32_t now){
            if(!known){value=255;return;}
            if(value==255 || (!stale && (pct+3<=value || now-changed>=1000U))){
                value=pct;
                changed=now;
            }
        }
    };
    void drawLinkIndicator(uint8_t up,uint8_t down,bool upOld,bool downOld,
                           bool paused,bool fault,uint8_t powerLevel,bool redraw)
    {
        static uint32_t last=0;
        const uint8_t pwr=powerLevel<=3?powerLevel:3;
        const uint32_t key=up|(uint32_t(down)<<8)|(upOld<<16)|(downOld<<17)|
            (paused<<18)|(fault<<19)|(uint32_t(pwr)<<20);
        if(!redraw && key==last)return;
        last=key;
        tft.fillRect(88,1,120,10,ST77XX_BLACK);
        if(fault||paused){
            tft.setTextColor(ST77XX_RED,ST77XX_BLACK);
            drawCenteredText(fault?"TX ERROR":"TX PAUSED",88,2,120,1);
            return;
        }
        auto field=[](int x,const char* label,uint8_t pct,bool old){
            char text[12];
            if(pct==255)snprintf(text,sizeof(text),"%s --",label);
            else snprintf(text,sizeof(text),"%s %u%%",label,unsigned(pct));
            tft.setTextColor(pct==255?ST77XX_RED:old?ST77XX_YELLOW:
                pct>=95?ST77XX_GREEN:pct>=70?ST77XX_YELLOW:ST77XX_RED,ST77XX_BLACK);
            drawCenteredText(text,x,2,48,1);
        };
        static const char* const POWER_LABELS[4]={"MI","LO","HI","MA"};
        field(88,"RC",up,upOld);
        field(136,"DL",down,downOld);
        tft.setTextColor(ST77XX_WHITE,ST77XX_BLACK);
        drawCenteredText(POWER_LABELS[pwr],184,2,24,1);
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

    void drawArmStatus(bool armEnabled, bool seen, bool fresh, bool armed, bool imuValid)
    {
        constexpr int16_t ARM_X = 109;
        constexpr int16_t ARM_W = 88;
        tft.fillRect(ARM_X, STATUS_Y + 1, ARM_W, STATUS_H - 2, ST77XX_BLACK);
        tft.setTextColor(seen && !imuValid ? (fresh ? ST77XX_RED : ST77XX_YELLOW) : ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(seen && !imuValid ? (armEnabled ? "SW ON  IMU!" : "SW OFF  IMU!")
                                            : (armEnabled ? "SW ON" : "SW OFF"),
                         ARM_X, STATUS_Y + 3, ARM_W, 1);
        tft.setTextColor(!fresh ? ST77XX_YELLOW : armed || armEnabled ? ST77XX_RED : ST77XX_GREEN,
                         ST77XX_BLACK);
        drawCenteredText(!seen ? "FC --" : armed ? "FC ARM" : "DISARM", ARM_X, STATUS_Y + 13, ARM_W, 2);
    }

    void drawModeStatus(FlightMode mode, bool active = true, bool rthActive = false)
    {
        constexpr int16_t MODE_X = 199;
        constexpr int16_t MODE_W = 121;
        tft.fillRect(MODE_X, STATUS_Y + 1, MODE_W, STATUS_H - 2, ST77XX_BLACK);
        if (rthActive)
        {
            tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
            drawCenteredText("RTH HOME", MODE_X, STATUS_Y + 7, MODE_W, 2);
            return;
        }
        const bool positionHold = mode == FlightMode::PositionHold;
        tft.setTextColor(positionHold ? ST77XX_MAGENTA : ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText(positionHold ? (active?"POS HOLD":"POS WAIT") : "ALT HOLD", MODE_X, STATUS_Y + 7, MODE_W, 2);
    }

    // TFT only. Preserve the last measurement or fault for short return-path gaps.
    void drawDronePower(bool valid, bool fresh, float voltage, float current)
    {
        tft.fillRect(0, 1, 86, 31, ST77XX_BLACK);
        char text[20];
        tft.setTextSize(1);
        tft.setTextColor(fresh ? ST77XX_WHITE : ST77XX_YELLOW, ST77XX_BLACK);
        if (valid) snprintf(text, sizeof(text), "D %.2fV", voltage);
        else snprintf(text, sizeof(text), "D -- V");
        tft.setCursor(5, 4); tft.print(text);
        tft.setTextColor(fresh ? ST77XX_CYAN : ST77XX_YELLOW, ST77XX_BLACK);
        if (valid) snprintf(text, sizeof(text), "I %.1fA", current);
        else snprintf(text, sizeof(text), "I -- A");
        tft.setCursor(5, 18); tft.print(text);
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
        const uint32_t now = millis();
        if (!force && uint32_t(now - lastStatusMs) < 200) return;
        lastStatusMs = now;
        const auto status = TelemetryUdp::wifiState();
        const int8_t selected = TelemetryUdp::selectedNetwork();
        const bool locked = !TelemetryStatus::groundConfirmed(state, now);
        const String ip = TelemetryUdp::localAddress();
        if (!force && status == previousState && selected == previousSelection &&
            locked == previousLocked && ip == previousIp) return;
        previousState = status;
        previousSelection = selected;
        previousLocked = locked;
        previousIp = ip;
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
        }
        else
        {
            tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            drawCenteredText("WEB CHI BAT KHI CO WIFI", 0, 202, SCREEN_W, 1);
        }
        tft.setTextColor(locked ? ST77XX_RED : ST77XX_WHITE, ST77XX_BLACK);
        drawCenteredText(locked ? "CHO FC DISARM / ARM OFF" : "CHAM TEN MANG DE KET NOI",
                         0, 228, SCREEN_W, 1);
    }

    void drawWifiScreen(const ControllerState& state)
    {
        tft.fillScreen(ST77XX_BLACK);
        tft.setTextWrap(false);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        drawCenteredText("WEB TUNING", 0, 10, 250, 2);
        drawButton(btnBackWifi, "BACK", ST77XX_BLUE, ST77XX_WHITE, 1);
        tft.drawFastHLine(0, 36, SCREEN_W, ST77XX_WHITE);
        drawWifiStatus(state, true);
    }

    struct FlightCard { int16_t x, y, w; const char* label; const char* unit; uint16_t color; };
    const FlightCard flightCards[] = {
        {6, 68, 98, "ALTITUDE", "cm", ST77XX_WHITE},
        {6, 125, 98, "VZ LEN/XUONG", "cm/s", ST77XX_CYAN},
        {6, 182, 202, "VXY - BAY NGANG", "cm/s", ST77XX_GREEN},
        {214, 68, 100, "YAW RATE", "deg/s", ST77XX_WHITE},
        {214, 125, 100, "PITCH", "deg", ST77XX_WHITE},
        {214, 182, 100, "ROLL", "deg", ST77XX_WHITE},
        {110, 68, 98, "D START", "m", ST77XX_YELLOW}
    };
    char lastCardText[7][24] = {};
    uint16_t lastCardColor[7] = {};

    void drawRthButton(const ControllerState& state, bool homeReady, bool droneRthActive, bool force)
    {
        const bool active = droneRthActive || state.rthRequested;
        const bool canEngage = state.inputs.armEnabled && state.radio.droneArmed && homeReady;
        const uint16_t bgColor = active ? 0xFD20 : (canEngage ? 0x0320 : 0x4208);
        const uint16_t fgColor = active ? ST77XX_BLACK : ST77XX_WHITE;
        char sub[16];
        if (active)
        {
            snprintf(sub, sizeof(sub), "GAT CAN=HUY");
        }
        else if (homeReady)
        {
            snprintf(sub, sizeof(sub), "%um READY", unsigned(state.imuTuning.rthAltitudeM));
        }
        else
        {
            snprintf(sub, sizeof(sub), "%um WAIT", unsigned(state.imuTuning.rthAltitudeM));
        }

        static uint16_t prevBg = 0xFFFFU;
        static bool prevActive = false;
        static char prevSub[16] = {};
        if (!force && prevBg == bgColor && prevActive == active && strcmp(prevSub, sub) == 0)
        {
            return;
        }
        prevBg = bgColor;
        prevActive = active;
        snprintf(prevSub, sizeof(prevSub), "%s", sub);

        tft.fillRoundRect(btnRthMain.x, btnRthMain.y, btnRthMain.w, btnRthMain.h, 6, bgColor);
        tft.drawRoundRect(btnRthMain.x, btnRthMain.y, btnRthMain.w, btnRthMain.h, 6, ST77XX_WHITE);
        tft.setTextColor(fgColor, bgColor);
        drawCenteredText(active ? "RTH ON" : "RTH", btnRthMain.x, btnRthMain.y + 10, btnRthMain.w, 2);
        drawCenteredText(sub, btnRthMain.x, btnRthMain.y + 36, btnRthMain.w, 1);
    }

    void drawFlightValue(uint8_t index, const char* value, uint16_t color=0)
    {
        const uint16_t actualColor=color ? color : flightCards[index].color;
        if (strcmp(lastCardText[index], value) == 0 && lastCardColor[index]==actualColor) return;
        lastCardColor[index]=actualColor;
        snprintf(lastCardText[index], sizeof(lastCardText[index]), "%s", value);
        const FlightCard& c = flightCards[index];
        tft.fillRect(c.x + 2, c.y + 17, c.w - 4, 26, ST77XX_BLACK);
        tft.setTextColor(actualColor, ST77XX_BLACK);
        uint8_t size = index < 3 ? 3 : 2;
        while (size > 1 && strlen(value) * 6 * size > static_cast<unsigned>(c.w - 8)) --size;
        drawCenteredText(value, c.x, c.y + 18, c.w, size);
    }

    void drawEstimate(uint8_t index, bool seen, bool fresh, bool valid,
                      bool canShowOld, float value)
    {
        if(!seen || !valid || !canShowOld){
            drawFlightValue(index,"--",seen && !valid && fresh ? ST77XX_RED : ST77XX_YELLOW);
            return;
        }
        char text[24];
        const char* format=index==0 ? "%.0f" : index==1 ? "%+.1f" : "%.1f";
        snprintf(text,sizeof(text),format,value);
        drawFlightValue(index,text,fresh ? 0 : ST77XX_YELLOW);
    }

    void drawRecording(const ControllerState& state, uint32_t now, bool force)
    {
        const auto& r=state.radio;
        const auto& sd=r.sd;
        const bool fresh=r.sdFresh(now);
        const bool recording=fresh && sd.state==RcProtocol::SD_LOG_RECORDING;
        char detail[12];
        const uint32_t seconds=sd.recordElapsedMs/1000;
        uint16_t color=0x4208;
        if (!fresh) strcpy(detail,"SD --");
        else if (sd.state==RcProtocol::SD_LOG_NO_CARD) strcpy(detail,"NO SD");
        else if (sd.state==RcProtocol::SD_LOG_ERROR) {
            color=ST77XX_RED;
            snprintf(detail,sizeof(detail),"ERR%02X",unsigned(sd.errorCode));
        } else if (sd.droppedRecords && (!recording || seconds%2)) {
            color=ST77XX_RED;
            snprintf(detail,sizeof(detail),"D%lu",min(9999UL,(unsigned long)sd.droppedRecords));
        } else if (recording) {
            color=0xB000;
            snprintf(detail,sizeof(detail),"%02u:%02u",unsigned(seconds/60%100),unsigned(seconds%60));
        } else {
            color=0x0320;
            strcpy(detail,"SD OK");
        }
        const char* action=state.sdLogRequested ? "STOP" : "REC";
        static char previous[12]={};
        static uint16_t previousColor=0;
        static bool previousRequest=false;
        if(!force && previousColor==color && previousRequest==state.sdLogRequested &&
           !strcmp(previous,detail))return;
        strcpy(previous,detail);
        previousColor=color;
        previousRequest=state.sdLogRequested;
        tft.fillRoundRect(btnRec.x,btnRec.y,btnRec.w,btnRec.h,5,color);
        tft.setTextColor(ST77XX_WHITE,color);
        drawCenteredText(action,btnRec.x,6,btnRec.w,1);
        drawCenteredText(detail,btnRec.x,19,btnRec.w,1);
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
bool DisplayUI::wifiScreen() { return currentUiState == UiState::WIFI_SCREEN; }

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
    static uint32_t lastSlowUpdate=0;
    static bool previousPowerValid=false;
    static bool previousPaused=false, previousFault=false;
    static PercentDisplay up,down;
    static int32_t previousVoltage=0, previousCurrent=0;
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
    if (currentUiState == UiState::WIFI_SCREEN)
    {
        if (pressed && btnBackWifi.contains(tx, ty))
        {
            TelemetryUdp::turnOff();
            currentUiState = UiState::MAIN_SCREEN;
            forceRedrawMain = true;
            return;
        }
        if (pressed && TelemetryStatus::groundConfirmed(state,now))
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
        originalRollOffset = state.imuTuning.rollMountOffsetDeg;
        originalPitchOffset = state.imuTuning.pitchMountOffsetDeg;
        originalRthAltitudeM = state.imuTuning.rthAltitudeM;
        currentUiState = UiState::TRIM_SCREEN;
        drawTrimMenu(state);
        return;
    }
    if (pressed && btnRthMain.contains(tx, ty))
    {
        if (state.rthRequested)
        {
            state.rthRequested = false;
        }
        else
        {
            const auto& r = state.radio;
            const bool recentUi = r.uiReceived && uint32_t(now - r.lastTelemetryTimeMs) < DISPLAY_HOLD_MS;
            const uint8_t originState = uint8_t((r.uiSensorFlags & RcProtocol::UI_ORIGIN_STATE_MASK) >>
                                                RcProtocol::UI_ORIGIN_STATE_SHIFT);
            const bool originReady = recentUi &&
                (r.uiSensorFlags & RcProtocol::UI_ORIGIN_PRESENT) &&
                originState == RcProtocol::UI_ORIGIN_READY;
            if (state.inputs.armEnabled && r.droneArmed && originReady)
            {
                state.rthRequested = true;
            }
        }
    }
    if (pressed && btnRec.contains(tx, ty) && !state.inputs.armEnabled && !state.radio.droneArmed)
    {
        if (state.sdLogRequested) state.sdLogRequested=false;
        else if (TelemetryStatus::groundConfirmed(state,now) && state.radio.sdFresh(now) &&
                 state.radio.sd.state==RcProtocol::SD_LOG_READY) state.sdLogRequested=true;
    }
    if (pressed && btnWifiMain.contains(tx, ty))
    {
        currentUiState = UiState::WIFI_SCREEN;
        drawWifiScreen(state);
        return;
    }
    const bool redraw = forceRedrawMain;
    const bool paused=state.radio.txPaused(now);
    const bool linkChanged=paused!=previousPaused || state.radio.driverFault!=previousFault;
    if (!redraw && !linkChanged && now - lastUpdateTime < DISPLAY_UPDATE_INTERVAL_MS) return;
    lastUpdateTime = now;
    if (redraw) { drawStaticLayout(); forceRedrawMain = false; }
    const RadioState& r = state.radio;
    drawRecording(state,now,redraw);
    const bool slow=redraw || now-lastSlowUpdate>=500;
    if (slow) lastSlowUpdate=now;
    const bool uiFresh=r.uiReceived && now-r.lastTelemetryTimeMs<DISPLAY_WARN_MS;
    const bool recentUi=r.uiReceived && uint32_t(now-r.lastTelemetryTimeMs)<DISPLAY_HOLD_MS;
    static bool previousPowerFresh=false;
    if (redraw || recentUi!=previousPowerValid || uiFresh!=previousPowerFresh ||
        (slow && (r.droneBatteryMillivolts != previousVoltage ||
                  r.droneCurrentMilliamps != previousCurrent))) {
        drawDronePower(recentUi,uiFresh, r.droneBatteryMillivolts / 1000.0f, r.droneCurrentMilliamps / 1000.0f);
        previousPowerValid=recentUi;
        previousPowerFresh=uiFresh;
        previousVoltage=r.droneBatteryMillivolts;
        previousCurrent=r.droneCurrentMilliamps;
    }
    const uint32_t rcAge=now-r.rcReportMs, dlAge=now-r.lastPayloadMs;
    // The RC report validity bit expires in the transport at 1 s. A complete
    // measurement window remains available for the yellow display interval.
    const bool rcSeen=r.rcReport.magic && r.rcReport.spanMs && rcAge<DISPLAY_HOLD_MS;
    const bool dlSeen=r.linkStatsValid && r.downReceived && dlAge<DL_HOLD_MS;
    up.update(r.linkQualityPercent,rcSeen,rcAge>=DISPLAY_WARN_MS,now);
    down.update(r.downPercent,dlSeen,dlAge>=DL_WARN_MS,now);
    drawLinkIndicator(up.value,down.value,rcSeen && rcAge>=DISPLAY_WARN_MS,
                      dlSeen && dlAge>=DL_WARN_MS,paused,r.driverFault,r.radioPowerLevel,redraw);
    previousPaused=paused;
    previousFault=r.driverFault;
    // SAT/FIX belongs to the frequent UIT4 status snapshot.
    const bool displayGpsFresh=recentUi;
    const bool displayGpsStale=recentUi && !uiFresh;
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
    (slow && (displayGpsUsed != previousGpsUsed || displayGpsView != previousGpsView)))
    {
        previousGpsFlags=displayGpsFlags; previousGpsFresh=displayGpsFresh;
        previousGpsStale=displayGpsStale;
        previousGpsUsed=displayGpsUsed; previousGpsView=displayGpsView;
        char status[24], seen[5], used[5];
        uint16_t color = ST77XX_YELLOW;
        if (!displayGpsFresh) { snprintf(status, sizeof(status), "SAT --"); color = ST77XX_RED; }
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
    const bool displayOriginValid = recentUi &&
        (r.uiSensorFlags & RcProtocol::UI_ORIGIN_PRESENT) &&
        displayOriginState <= RcProtocol::UI_ORIGIN_READY && displayOriginProgress <= 100 &&
        (displayOriginState != RcProtocol::UI_ORIGIN_READY || displayOriginProgress == 100);
    const bool readyFresh=displayOriginValid && displayOriginState==RcProtocol::UI_ORIGIN_READY && uiFresh;
    static bool previousOriginValid = false, previousReadyFresh=false;
    static uint8_t previousOriginState = 0, previousOriginProgress = 0;
    if (redraw || readyFresh!=previousReadyFresh || displayOriginValid != previousOriginValid ||
        (displayOriginValid && (displayOriginState != previousOriginState ||
         displayOriginProgress != previousOriginProgress)))
    {
        previousReadyFresh=readyFresh;
        previousOriginValid = displayOriginValid;
        previousOriginState = displayOriginState;
        previousOriginProgress = displayOriginProgress;
        char homeStatus[20];
        uint16_t homeColor = ST77XX_YELLOW;
        if (!displayOriginValid) { snprintf(homeStatus, sizeof(homeStatus), "HOME --"); homeColor = ST77XX_RED; }
        else if (displayOriginState == RcProtocol::UI_ORIGIN_READY) {
            snprintf(homeStatus, sizeof(homeStatus), "HOME READY"); if(readyFresh)homeColor = ST77XX_GREEN;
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
    // The physical switch alone does not confirm the aircraft is armed.
    const uint32_t fcAge=now-r.lastTuneTelemetryTimeMs;
    const bool fcSeen=(r.tuneTelemetryValid || r.lastTuneTelemetryTimeMs) && fcAge<DISPLAY_HOLD_MS;
    const bool fcFresh=fcSeen && fcAge<DISPLAY_WARN_MS;
    const bool imuValid=(r.imuTelemetry.statusFlags&RcProtocol::STATE_IMU_VALID)!=0;
    static uint8_t previousFc=0;
    const uint8_t fc=(fcSeen?1U:0U) | (fcFresh?2U:0U) |
        (fcSeen && r.droneArmed?4U:0U) | (fcSeen && imuValid?8U:0U);
    if (redraw || fc!=previousFc || state.inputs.armEnabled!=lastInputs.armEnabled)
        drawArmStatus(state.inputs.armEnabled,fcSeen,fcFresh,r.droneArmed,imuValid);
    previousFc=fc;
    const bool posActive=TelemetryStatus::imuFresh(r,now)&&(r.imuTelemetry.statusFlags&RcProtocol::STATE_POS_HOLD);
    const bool droneRthActive = recentUi && (r.uiSensorFlags & RcProtocol::UI_RTH_ACTIVE) != 0;
    drawRthButton(state, displayOriginValid && displayOriginState == RcProtocol::UI_ORIGIN_READY, droneRthActive, redraw);
    static bool lastPosActive=false;
    static bool lastDroneRthActive=false;
    if (redraw || state.inputs.flightMode != lastInputs.flightMode || posActive!=lastPosActive || droneRthActive!=lastDroneRthActive)
        drawModeStatus(state.inputs.flightMode,posActive,droneRthActive);
    lastPosActive=posActive;
    lastDroneRthActive=droneRthActive;

    char text[24];
    drawEstimate(0,r.uiReceived!=0,uiFresh,isfinite(r.droneAltitudeEstimateCm),
                 recentUi,r.droneAltitudeEstimateCm);
    drawEstimate(1,r.uiReceived!=0,uiFresh,isfinite(r.droneVerticalVelocityCms),
                 recentUi,r.droneVerticalVelocityCms);
    const uint32_t motionAge=now-r.motionReceivedMs;
    const bool speedValid=(r.motion.flags&RcProtocol::MOTION_SPEED_VALID)!=0;
    const bool recentSpeed=motionAge<DISPLAY_HOLD_MS && motionAge+r.motion.speedAgeMs<DISPLAY_HOLD_MS;
    const bool speedFresh=motionAge<DISPLAY_WARN_MS && motionAge+r.motion.speedAgeMs<DISPLAY_WARN_MS;
    const uint16_t speedFlags=r.motion.flags;
    drawEstimate(2,r.motionValid,speedFresh,speedValid,recentSpeed,r.motion.speedCms10*.1f);
    // Label only; both sources remain cm/s. Redraw when source changes.
    static uint8_t lastSpeedSource=255;
    const bool predicted=(speedFlags&RcProtocol::MOTION_PREDICTED)!=0;
    const bool mixed=(speedFlags&(RcProtocol::MOTION_SOURCE_FLOW|RcProtocol::MOTION_SOURCE_GPS))==
        (RcProtocol::MOTION_SOURCE_FLOW|RcProtocol::MOTION_SOURCE_GPS);
    const bool useGpsSpeed=(speedFlags&RcProtocol::MOTION_SOURCE_GPS)!=0;
    const uint8_t source=r.motionValid && recentSpeed && speedValid ? (predicted?3:(mixed?4:(useGpsSpeed?2:1))) : 0;
    if (redraw || source!=lastSpeedSource) {
        const FlightCard& c=flightCards[2];
        tft.fillRect(c.x+2,c.y+2,c.w-4,14,ST77XX_BLACK);
        tft.setTextColor(c.color,ST77XX_BLACK);
        drawCenteredText(source==4 ? "VXY - KF MIX" : source==2 ? "VXY - KF GPS" : (source==3 ? "VXY - KF PRED" :
            (source==1 ? "VXY - KF FLOW" : "VXY - NO SOURCE")),
            c.x,c.y+5,c.w,1);
        lastSpeedSource=source;
    }
    const bool distanceKnown=r.motionValid && (r.motion.flags&RcProtocol::MOTION_DISTANCE_VALID) &&
        motionAge<DISPLAY_HOLD_MS && motionAge+r.motion.positionAgeMs<DISPLAY_HOLD_MS;
    if(distanceKnown)snprintf(text,sizeof(text),"%.1f",r.motion.distanceCm*.01f);
    else snprintf(text,sizeof(text),"--");
    drawFlightValue(6,text,distanceKnown && motionAge+r.motion.positionAgeMs<DISPLAY_WARN_MS ?
                    ST77XX_WHITE:ST77XX_YELLOW);
    static uint16_t lastDistanceLabel=0xFFFFU;
    const uint16_t motionFlags=distanceKnown?r.motion.flags:0;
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
    lastInputs = state.inputs;
}
