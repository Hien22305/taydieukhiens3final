#include <Arduino.h>

// ============================================================
// PIN ESP32-S3
// ============================================================

// GIMBAL 1
constexpr uint8_t GIMBAL1_X_PIN = 5;
constexpr uint8_t GIMBAL1_Y_PIN = 4;

// GIMBAL 2
constexpr uint8_t GIMBAL2_X_PIN = 1;
constexpr uint8_t GIMBAL2_Y_PIN = 2;


// ============================================================
// CẤU HÌNH ĐỌC ADC
// ============================================================

// Lấy trung bình 16 mẫu
constexpr uint8_t ADC_AVERAGE_SAMPLES = 16;

// Thời gian nghỉ sau mỗi vòng lấy 4 kênh
constexpr uint16_t ADC_SAMPLE_DELAY_US = 50;

// Debug Teleplot 25 Hz.
// Để 25 Hz vì đang gửi 12 đường dữ liệu Serial,
// tránh làm nghẽn baud 115200.
constexpr uint32_t TELEPLOT_INTERVAL_MS = 40;


// GIMBAL 1 - X
constexpr int G1_X_MIN_SAT = 500;
constexpr int G1_X_CENTER_LOW  = 1795;
constexpr int G1_X_CENTER_HIGH = 1885;
constexpr int G1_X_MAX_SAT = 3330;

// GIMBAL 1 - Y
constexpr int G1_Y_MIN_SAT = 450;
constexpr int G1_Y_CENTER_LOW  = 1816;
constexpr int G1_Y_CENTER_HIGH = 1916;
constexpr int G1_Y_MAX_SAT = 3300;

// GIMBAL 2 - X
constexpr int G2_X_MIN_SAT = 500;
constexpr int G2_X_CENTER_LOW  = 1788;
constexpr int G2_X_CENTER_HIGH = 1843;
constexpr int G2_X_MAX_SAT = 3310;

// GIMBAL 2 - Y
constexpr int G2_Y_MIN_SAT = 460;
constexpr int G2_Y_CENTER_LOW  = 1846;
constexpr int G2_Y_CENTER_HIGH = 1931;
constexpr int G2_Y_MAX_SAT = 3460;


// ============================================================
// POINT HOLD
//
// Nếu output mới chỉ lệch <= 6 so với output cũ,
// giữ nguyên.
//
// Ví dụ:
// last = 500
// new  = 504
//
// => vẫn giữ 500.
// ============================================================

constexpr int G1_X_POINT_HOLD = 6;
constexpr int G1_Y_POINT_HOLD = 6;

constexpr int G2_X_POINT_HOLD = 6;
constexpr int G2_Y_POINT_HOLD = 6;


// ============================================================
// ZERO SNAP
//
// Đây chính là lớp diệt mấy giá trị nhỏ kiểu:
// 7, 8, 11, 20, 22...
//
// Nếu abs(output) <= 30:
// => ép thẳng về 0.
// ============================================================

constexpr int G1_X_ZERO_SNAP = 30;
constexpr int G1_Y_ZERO_SNAP = 30;

constexpr int G2_X_ZERO_SNAP = 30;
constexpr int G2_Y_ZERO_SNAP = 30;


// ============================================================
// ĐẢO CHIỀU
//
// false:
// ADC tăng -> output tăng.
//
// true:
// ADC tăng -> output giảm.
// ============================================================

constexpr bool G1_INVERT_X = false;
constexpr bool G1_INVERT_Y = false;

constexpr bool G2_INVERT_X = false;
constexpr bool G2_INVERT_Y = false;


// ============================================================
// STRUCT CONFIG MỖI TRỤC
// ============================================================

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


// ============================================================
// CLASS FILTER
// ============================================================

class AxisFilter
{
public:

    explicit AxisFilter(const AxisConfig& config)
        : cfg(config)
    {
    }


    int update(int averagedRaw)
    {
        // ====================================================
        // LỚP 1:
        // SATURATION MIN
        // ====================================================

        if (averagedRaw <= cfg.minSat)
        {
            lastOutput = applyInvert(-1000);

            initialized = true;

            return lastOutput;
        }


        // ====================================================
        // LỚP 2:
        // SATURATION MAX
        // ====================================================

        if (averagedRaw >= cfg.maxSat)
        {
            lastOutput = applyInvert(1000);

            initialized = true;

            return lastOutput;
        }


        // ====================================================
        // LỚP 3:
        // DEADZONE TÂM
        // ====================================================

        if (
            averagedRaw >= cfg.centerLow &&
            averagedRaw <= cfg.centerHigh
        )
        {
            lastOutput = 0;

            initialized = true;

            return 0;
        }


        // ====================================================
        // LỚP 4:
        // MAP RIÊNG HAI PHÍA
        // ====================================================

        int targetOutput;


        // Phía âm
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

        // Phía dương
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


        // Đảo chiều nếu cần
        targetOutput = applyInvert(
            targetOutput
        );


        // ====================================================
        // LỚP 4.5:
        // ZERO SNAP
        //
        // Diệt:
        // 7, 8, 11, 20, 22...
        // ====================================================

        if (abs(targetOutput) <= cfg.zeroSnap)
        {
            lastOutput = 0;

            initialized = true;

            return 0;
        }


        // ====================================================
        // LẦN ĐẦU TIÊN
        // ====================================================

        if (!initialized)
        {
            lastOutput = targetOutput;

            initialized = true;

            return lastOutput;
        }


        // ====================================================
        // LỚP 5:
        // POINT HOLD TẠI MỌI VỊ TRÍ
        // ====================================================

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
        return cfg.invert
            ? -value
            : value;
    }
};


// ============================================================
// CONFIG GIMBAL 1 X
// ============================================================

const AxisConfig g1XConfig =
{
    G1_X_MIN_SAT,

    G1_X_CENTER_LOW,
    G1_X_CENTER_HIGH,

    G1_X_MAX_SAT,

    G1_X_POINT_HOLD,

    G1_X_ZERO_SNAP,

    G1_INVERT_X
};


// ============================================================
// CONFIG GIMBAL 1 Y
// ============================================================

const AxisConfig g1YConfig =
{
    G1_Y_MIN_SAT,

    G1_Y_CENTER_LOW,
    G1_Y_CENTER_HIGH,

    G1_Y_MAX_SAT,

    G1_Y_POINT_HOLD,

    G1_Y_ZERO_SNAP,

    G1_INVERT_Y
};


// ============================================================
// CONFIG GIMBAL 2 X
// ============================================================

const AxisConfig g2XConfig =
{
    G2_X_MIN_SAT,

    G2_X_CENTER_LOW,
    G2_X_CENTER_HIGH,

    G2_X_MAX_SAT,

    G2_X_POINT_HOLD,

    G2_X_ZERO_SNAP,

    G2_INVERT_X
};


// ============================================================
// CONFIG GIMBAL 2 Y
// ============================================================

const AxisConfig g2YConfig =
{
    G2_Y_MIN_SAT,

    G2_Y_CENTER_LOW,
    G2_Y_CENTER_HIGH,

    G2_Y_MAX_SAT,

    G2_Y_POINT_HOLD,

    G2_Y_ZERO_SNAP,

    G2_INVERT_Y
};


// ============================================================
// TẠO 4 BỘ FILTER
// ============================================================

AxisFilter g1FilterX(g1XConfig);
AxisFilter g1FilterY(g1YConfig);

AxisFilter g2FilterX(g2XConfig);
AxisFilter g2FilterY(g2YConfig);


// ============================================================
// BIẾN GIMBAL 1
// ============================================================

int g1RawX = 0;
int g1RawY = 0;

int g1AverageX = 0;
int g1AverageY = 0;

int g1OutputX = 0;
int g1OutputY = 0;


// ============================================================
// BIẾN GIMBAL 2
// ============================================================

int g2RawX = 0;
int g2RawY = 0;

int g2AverageX = 0;
int g2AverageY = 0;

int g2OutputX = 0;
int g2OutputY = 0;


// ============================================================
// ĐỌC CẢ 2 GIMBAL VÀ LẤY TRUNG BÌNH 16 MẪU
// ============================================================

void readAveragedGimbals()
{
    uint32_t sumG1X = 0;
    uint32_t sumG1Y = 0;

    uint32_t sumG2X = 0;
    uint32_t sumG2Y = 0;


    for (
        uint8_t i = 0;
        i < ADC_AVERAGE_SAMPLES;
        i++
    )
    {
        // Gimbal 1
        g1RawX = analogRead(
            GIMBAL1_X_PIN
        );

        g1RawY = analogRead(
            GIMBAL1_Y_PIN
        );


        // Gimbal 2
        g2RawX = analogRead(
            GIMBAL2_X_PIN
        );

        g2RawY = analogRead(
            GIMBAL2_Y_PIN
        );


        // Cộng dồn
        sumG1X += g1RawX;
        sumG1Y += g1RawY;

        sumG2X += g2RawX;
        sumG2Y += g2RawY;


        delayMicroseconds(
            ADC_SAMPLE_DELAY_US
        );
    }


    // Tính trung bình
    g1AverageX =
        sumG1X / ADC_AVERAGE_SAMPLES;

    g1AverageY =
        sumG1Y / ADC_AVERAGE_SAMPLES;


    g2AverageX =
        sumG2X / ADC_AVERAGE_SAMPLES;

    g2AverageY =
        sumG2Y / ADC_AVERAGE_SAMPLES;
}


// ============================================================
// TELEPLOT
// ============================================================

void sendTeleplot()
{
    // ========================================================
    // GIMBAL 1 X
    // ========================================================

    Serial.print(">G1_X_Raw:");
    Serial.println(g1RawX);

    Serial.print(">G1_X_Avg:");
    Serial.println(g1AverageX);

    Serial.print(">G1_X_Out:");
    Serial.println(g1OutputX);


    // ========================================================
    // GIMBAL 1 Y
    // ========================================================

    Serial.print(">G1_Y_Raw:");
    Serial.println(g1RawY);

    Serial.print(">G1_Y_Avg:");
    Serial.println(g1AverageY);

    Serial.print(">G1_Y_Out:");
    Serial.println(g1OutputY);


    // ========================================================
    // GIMBAL 2 X
    // ========================================================

    Serial.print(">G2_X_Raw:");
    Serial.println(g2RawX);

    Serial.print(">G2_X_Avg:");
    Serial.println(g2AverageX);

    Serial.print(">G2_X_Out:");
    Serial.println(g2OutputX);


    // ========================================================
    // GIMBAL 2 Y
    // ========================================================

    Serial.print(">G2_Y_Raw:");
    Serial.println(g2RawY);

    Serial.print(">G2_Y_Avg:");
    Serial.println(g2AverageY);

    Serial.print(">G2_Y_Out:");
    Serial.println(g2OutputY);
    // ============================================================
// CHO PROCESSING
//
// Thứ tự:
// Gimbal2_X,Gimbal2_Y,Gimbal1_X,Gimbal1_Y
//
// Gimbal 2 ở bên trái.
// Gimbal 1 ở bên phải.
// ============================================================

Serial.print(g2OutputX);
Serial.print(",");

Serial.print(g2OutputY);
Serial.print(",");

Serial.print(g1OutputX);
Serial.print(",");

Serial.println(g1OutputY);
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);

    analogReadResolution(12);


    // Gimbal 1
    pinMode(
        GIMBAL1_X_PIN,
        INPUT
    );

    pinMode(
        GIMBAL1_Y_PIN,
        INPUT
    );


    // Gimbal 2
    pinMode(
        GIMBAL2_X_PIN,
        INPUT
    );

    pinMode(
        GIMBAL2_Y_PIN,
        INPUT
    );


    delay(1000);


    Serial.println();

    Serial.println(
        "ESP32-S3 TWO GIMBAL FILTER START"
    );
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
    static uint32_t lastTeleplotTime = 0;


    // ========================================================
    // 1. ĐỌC VÀ AVERAGE CẢ 4 TRỤC
    // ========================================================

    readAveragedGimbals();


    // ========================================================
    // 2. FILTER GIMBAL 1
    // ========================================================

    g1OutputX = g1FilterX.update(
        g1AverageX
    );

    g1OutputY = g1FilterY.update(
        g1AverageY
    );


    // ========================================================
    // 3. FILTER GIMBAL 2
    // ========================================================

    g2OutputX = g2FilterX.update(
        g2AverageX
    );

    g2OutputY = g2FilterY.update(
        g2AverageY
    );


    // ========================================================
    // 4. TELEPLOT
    // ========================================================

    const uint32_t now = millis();


    if (
        now - lastTeleplotTime >=
        TELEPLOT_INTERVAL_MS
    )
    {
        lastTeleplotTime = now;

        sendTeleplot();
    }
}