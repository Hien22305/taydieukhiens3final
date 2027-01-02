#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "TxConfig.h"
#include "ControllerState.h"
#include "ControllerInputs.h"
#include "Gimbal.h"
#include "ControlMapper.h"
#include "RadioLink.h"
#include "DisplayUI.h"
#include "TelemetryUdp.h"
#include "WebTuning.h"

namespace {
static_assert(configTICK_RATE_HZ == 1000 && portNUM_PROCESSORS == 2,
              "Controller requires two cores and a 1 ms FreeRTOS tick");

struct Pilot {
    ControllerInputState inputs;
    ControlCommand command;
    uint32_t sampleMs=0, switchMs=0, samples=0, maxGapUs=0;
    uint32_t adcTotalUs=0, adcMaxUs=0, overruns=0;
};
struct Settings {
    ImuTuningState imu;
    PositionTuningState position;
    AltitudeTuningState altitude;
    bool sdLogRequested;
    bool rthRequested;
};

// Network and display share preferences, WiFi and UI state. Neither real-time
// task ever takes uiLock. Single-entry queues replace obsolete commands.
ControllerState ui;
RadioState radio, published;
QueueHandle_t pilotBox, settingsBox;
SemaphoreHandle_t uiLock, snapshotLock;
TaskHandle_t radioTaskHandle = nullptr;

void IRAM_ATTR onTurnTimer()
{
    BaseType_t woken = pdFALSE;
    if (radioTaskHandle) vTaskNotifyGiveFromISR(radioTaskHandle, &woken);
    if (woken) portYIELD_FROM_ISR();
}

bool pilotMovedSticksForRthCancel(const ControlCommand& cmd)
{
    return abs(cmd.pitchAngleCd) > 100 ||
           abs(cmd.rollAngleCd) > 100 ||
           abs(cmd.yawRateDps10) > 80 ||
           abs(cmd.throttleCommand) > 15;
}

void publishSettings()
{
    Settings s{ui.imuTuning, ui.positionTuning, ui.altitudeTuning, ui.sdLogRequested, ui.rthRequested};
    xQueueOverwrite(settingsBox, &s);
}

void inputTask(void*)
{
    Pilot p;
    GimbalState gimbal;
    p.inputs=ui.inputs; // Copied before the first pilot snapshot is published.
    TickType_t now=xTaskGetTickCount(), axis=now-4, switches=now-10;
    uint32_t previousUs=0;
    for (;;) {
        now=xTaskGetTickCount();
        bool changed=false;
        if (now-switches >= 10) {
            switches+=((now-switches)/10)*10;
            p.switchMs=millis();
            ControllerInputs::update(p.inputs);
            changed=true;
        }
        if (now-axis >= 4) {
            axis+=((now-axis)/4)*4;
            p.sampleMs=millis();
            const uint32_t startUs=micros();
            const uint32_t adcUs=Gimbal::update(gimbal);
            p.adcTotalUs+=adcUs;
            p.adcMaxUs=max(p.adcMaxUs,adcUs);
            ControlMapper::update(gimbal,p.command);
            const uint32_t us=micros();
            if (us-startUs>=4000U) ++p.overruns;
            if (p.samples++) p.maxGapUs=max(p.maxGapUs,uint32_t(us-previousUs));
            previousUs=us;
            changed=true;
        }
        if (changed) xQueueOverwrite(pilotBox,&p);
        vTaskDelay(1);
    }
}

void radioTask(void*)
{
    // Hardware timer attached on Core 1 so Wi-Fi/NVS work on Core 0 cannot
    // delay waking RadioTask for the RX return window. Never touches SPI.
    radioTaskHandle = xTaskGetCurrentTaskHandle();
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    hw_timer_t* turnTimer = timerBegin(1000000);
    if (turnTimer) timerAttachInterrupt(turnTimer, &onTurnTimer);
#else
    hw_timer_t* turnTimer = timerBegin(0, 80, true);
    if (turnTimer) timerAttachInterrupt(turnTimer, &onTurnTimer, true);
#endif
    const bool timerReady = turnTimer != nullptr;
    Pilot p;
    Settings tuning;
    // Start the slot clock only once the input task has produced a full sample.
    xQueuePeek(pilotBox,&p,portMAX_DELAY);
    constexpr TickType_t nominal=AppConfig::RADIO_SEND_INTERVAL_MS;
    static_assert(nominal==5,"250 kbps schedule requires 5 ms average RC slots");
    TickType_t interval=nominal;
    bool compensate=false;
    TickType_t last=xTaskGetTickCount()-interval, rateStart=last+interval;
    uint32_t rcBase=0, inputBase=p.samples;
    uint32_t adcBase=p.adcTotalUs;
    for (;;) {
        const TickType_t now=xTaskGetTickCount();
        const TickType_t elapsed=now-last;
        bool launch=false;
        const bool due=elapsed>=interval;
        if (due) {
            radio.missedSlots+=(elapsed-interval)/nominal;
            if (elapsed>interval) ++radio.lateSlots;
            // Do not shorten the next return slot after a late release.
            last=now;
            interval=nominal;
            xQueuePeek(pilotBox,&p,0);
            xQueuePeek(settingsBox,&tuning,0);
            radio.sdLogRequested=tuning.sdLogRequested;
            radio.rthRequested=tuning.rthRequested && p.inputs.armEnabled && !pilotMovedSticksForRthCancel(p.command);
            const uint32_t ms=millis();
            launch=p.samples && ms-p.sampleMs<40 && ms-p.switchMs<40;
            if (!launch) ++radio.staleInputSlots;
        }
        const uint32_t configBefore=radio.configStarts;
        RadioLink::update(p.command,tuning.imu,tuning.position,tuning.altitude,
                          p.inputs,radio,launch);
        // 250 kbps, 32 bytes plus framing: about 1.45 ms from CE to TX_DS.
        // Allow 7 ms for a two-way slot and 3 ms for the following one-way slot.
        // Never shorten a slot when the pilot sample was stale or TX failed.
        if(due){
            const bool granted=launch && RadioLink::awaitingReturnTurn();
            if(granted){
                interval=nominal+2;
                if(timerReady){
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
                    timerStop(turnTimer);
                    timerWrite(turnTimer, 0);
                    timerAlarm(turnTimer, 1500, false, 0);
                    timerStart(turnTimer);
#else
                    timerAlarmDisable(turnTimer);
                    timerWrite(turnTimer, 0);
                    timerAlarmWrite(turnTimer, 1500, false);
                    timerAlarmEnable(turnTimer);
#endif
                }
            }else if(compensate && launch && !radio.driverFault){
                interval=nominal-2;
            }
            compensate=granted;
        }
        // An extra disarmed settings packet needs its own full airtime.
        if(interval<nominal && radio.configStarts!=configBefore)interval=nominal;
        if (now-rateStart >= 1000) {
            radio.rcHz=(radio.rcStarts-rcBase)*1000U/(now-rateStart);
            radio.inputHz=(p.samples-inputBase)*1000U/(now-rateStart);
            radio.inputMaxGapUs=p.maxGapUs;
            const uint32_t count=p.samples-inputBase;
            radio.adcAvgUs=count ? (p.adcTotalUs-adcBase)/count : 0;
            radio.adcMaxUs=p.adcMaxUs;
            radio.inputOverruns=p.overruns;
            adcBase=p.adcTotalUs;
            rcBase=radio.rcStarts;
            inputBase=p.samples;
            rateStart=now;
        }
        // Skip a publication if core 0 is copying. Never wait on core 0.
        if (due && xSemaphoreTake(snapshotLock,0)==pdTRUE) {
            published=radio;
            xSemaphoreGive(snapshotLock);
        }
        ulTaskNotifyTake(pdTRUE,1);
    }
}

void serviceTask(void* arg)
{
    const bool network=arg!=nullptr;
    TickType_t wake=xTaskGetTickCount();
    for (;;) {
        xSemaphoreTake(uiLock,portMAX_DELAY);
        Pilot p;
        if (xQueuePeek(pilotBox,&p,0)==pdTRUE) {
            ui.inputs=p.inputs;
            ui.command=p.command;
        }
        xSemaphoreTake(snapshotLock,portMAX_DELAY);
        ui.radio=published;
        xSemaphoreGive(snapshotLock);
        if (ui.inputs.armEnabled || ui.radio.droneArmed ||
            (ui.radio.sdFresh(millis()) && (ui.radio.sd.state==RcProtocol::SD_LOG_NO_CARD ||
                                           ui.radio.sd.state==RcProtocol::SD_LOG_ERROR)))
            ui.sdLogRequested=false;
        if (!ui.inputs.armEnabled ||
            (TelemetryStatus::imuFresh(ui.radio, millis()) && !ui.radio.droneArmed) ||
            pilotMovedSticksForRthCancel(ui.command))
            ui.rthRequested=false;
        if (network) {
            TelemetryUdp::update(DisplayUI::wifiScreen() && TelemetryStatus::groundConfirmed(ui,millis()));
            WebTuning::update();
        } else {
            DisplayUI::update(ui);
        }
        publishSettings();
        xSemaphoreGive(uiLock);
        const TickType_t now=xTaskGetTickCount();
        if (now-wake>=20) wake=now;
        vTaskDelayUntil(&wake,20);
    }
}

// Low-priority USB consumer. No SPI, ADC, or locks held during serial writes.
void csvTask(void*)
{
    static RadioState r;
    static const char header[] =
        "s3_ms,fc_ui_ms,wifi,rc_hz,input_hz,down_pct,down_hz,pa,rc_total,config_total,"
        "tx_done_total,tx_fail_total,down_slots_total,down_missed_total,down_received_total,decode_reject_total,"
        "down_age_ms,ui_total,ui_seq,ui_age_ms,ui_max_gap_ms,ui_flags_hex,alt_valid,alt_cm,"
        "alt_invalid_total,ui_timeout_total,tx_max_gap_us,tx_max_completion_us,late_total,"
        "missed_total,stale_input_total,driver_error_total,"
        "adc_avg_us_1s,adc_max_us,input_max_gap_us,input_overrun_total,sd_requested,sd_state,"
        "rc_pct,rc_report_age_ms,fc_rc_received,fc_rc_missing,fc_rc_max_gap_ms,fc_rc_span_ms,"
        "fc_rc_total,fc_rc_gap_max_ms,fc_down_started_total,down_gap_max_ms,"
        "rx_skip_total,rx_open_max_us,rx_open_ge1900_total,rx_miss_ge1900_total,"
        "rx_short_miss_total,rx_open_last_hit_us,rx_open_last_miss_us,rx_close_last_miss_us,"
        "rx_7ms_total,rx_7ms_pending_total,rx_7ms_recovered_total,rx_poll_gap_max_us,rx_after_tx_total,"
        "gps_valid,gps_pos_valid,gps_lat_e7,gps_lon_e7,gps_alt_cm,gps_vn_cms,gps_ve_cms,gps_hacc_cm,"
        "gps_sats,gps_fix,gps_flags_hex,gps_age_ms,gps_pos_age_ms,gps_rx_total,"
        "heading_valid,heading_cd,bat_mv,armed";
    bool needHeader=true, uartHeader=true;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        const bool usb=bool(Serial);
        if (!usb || (Serial.available() && Serial.read()=='?')) needHeader=true;
        if (usb && needHeader) {
            Serial.println(header);
            needHeader=false;
        }
        if (uartHeader || (Serial0.available() && Serial0.read()=='?')) {
            Serial0.println(header);
            uartHeader=false;
        }
        if (xSemaphoreTake(snapshotLock,0)!=pdTRUE) continue;
        r=published;
        xSemaphoreGive(snapshotLock);
        const uint32_t now=millis();
        const bool valid=TelemetryStatus::uiFresh(r,now) && isfinite(r.droneAltitudeEstimateCm);
        char altitude[24]={};
        if(valid) snprintf(altitude,sizeof altitude,"%.1f",r.droneAltitudeEstimateCm);
        const bool gpsFresh=r.gpsFresh(now);
        const auto& g=r.gpsTelemetry;
        const bool gpsPosValid=gpsFresh && (g.flags & RcProtocol::GPS_POSITION)!=0;
        char gpsAlt[24]={};
        if (gpsFresh && (g.flags & RcProtocol::GPS_ALTITUDE) && g.altitudeCm!=INT32_MIN)
            snprintf(gpsAlt,sizeof gpsAlt,"%ld",long(g.altitudeCm));
        const bool headingValid=r.motionValid &&
            uint32_t(now-r.motionReceivedMs)<RcProtocol::MOTION_FRESH_MS &&
            (r.motion.flags & RcProtocol::MOTION_HEADING_VALID)!=0 &&
            r.motion.headingCd<36000U;
        char row[832];
        const int n=snprintf(row,sizeof row,
            "%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,"
            "%u,%u,%u,%u,%u,%u,%d,%u,%u,%d,%u,%04X,%u,%s,"
            "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,"
            "%u,%u,%ld,%ld,%s,%d,%d,%d,%u,%u,%04X,%d,%d,%u,%u,%d,%d,%d\r\n",
            now,r.uiFcMs,unsigned(WiFi.status()==WL_CONNECTED),r.rcHz,r.inputHz,
            r.linkStatsValid?int(r.downPercent):-1,r.downHz,r.radioPowerLevel,
            r.rcStarts,r.configStarts,r.txOkCount,r.txFailCount,r.downSlots,r.downMissed,
            r.downReceived,r.payloadRejected,r.downReceived?int(now-r.lastPayloadMs):-1,
            r.uiReceived,r.telemetrySequence,r.uiReceived?int(now-r.lastTelemetryTimeMs):-1,
            r.uiMaxGapMs,r.uiSensorFlags,unsigned(valid),altitude,r.uiInvalidAlt,r.uiExpired,
            r.txMaxGapUs,r.txMaxCompletionUs,r.lateSlots,r.missedSlots,r.staleInputSlots,r.driverErrors,
            r.adcAvgUs,r.adcMaxUs,r.inputMaxGapUs,r.inputOverruns,unsigned(r.sdLogRequested),
            r.sdFresh(now) ? int(r.sd.state) : -1,
            r.rcKnown(now)?int(r.linkQualityPercent):-1,
            r.rcReport.magic?int(now-r.rcReportMs):-1,
            unsigned(r.rcReport.received),unsigned(r.rcReport.missing),
            unsigned(r.rcReport.maxGapMs),unsigned(r.rcReport.spanMs),
            r.rcReport.receivedTotal,r.rcReport.maxGapTotalMs,r.rcReport.downStarts,r.downMaxGapMs,
            r.rxSkipped,r.rxOpenMaxUs,r.rxLate,r.rxLateMiss,r.rxShort,
            r.rxHitUs,r.rxMissUs,r.rxCloseUs,
            r.rxDeadline,r.rxPending,r.rxRecovered,r.rxPollGapUs,r.rxAfterTx,
            unsigned(gpsFresh),unsigned(gpsPosValid),
            gpsPosValid?long(g.latE7):0L,gpsPosValid?long(g.lonE7):0L,gpsAlt,
            gpsFresh?int(g.velNCms):0,gpsFresh?int(g.velECms):0,
            (gpsFresh && (g.flags & RcProtocol::GPS_ACCURACY) && g.hAccCm<65535U)?int(g.hAccCm):-1,
            gpsFresh?unsigned(g.satellitesUsed):0U,gpsFresh?unsigned(g.fixType):0U,
            gpsFresh?unsigned(g.flags):0U,
            r.gpsReceived?int(now-r.gpsTelemetryReceivedMs):-1,
            (gpsPosValid && g.positionAge10Ms<255U)?int(g.positionAge10Ms)*10:-1,
            r.gpsReceived,unsigned(headingValid),headingValid?int(r.motion.headingCd):-1,
            TelemetryStatus::uiFresh(r,now)?int(r.droneBatteryMillivolts):-1,
            TelemetryStatus::imuFresh(r,now)?int(r.droneArmed):-1);
        if(n>0 && size_t(n)<sizeof row) {
            Serial0.write((const uint8_t*)row,n);
            if(usb) Serial.write((const uint8_t*)row,n);
        }
    }
}

[[noreturn]] void startupFailure()
{
    Serial.println("Controller startup failed. RC disabled.");
    for (;;) delay(1000);
}
}

void setup()
{
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);
    Serial0.setTxBufferSize(1024);
    Serial0.begin(115200);
    delay(1000);
    ControllerInputs::begin(ui.inputs);
    Gimbal::begin();
    DisplayUI::begin();
    WebTuning::begin(ui);
    if (!RadioLink::begin(radio)) startupFailure();
    TelemetryUdp::begin();
    published=radio;
    pilotBox=xQueueCreate(1,sizeof(Pilot));
    settingsBox=xQueueCreate(1,sizeof(Settings));
    uiLock=xSemaphoreCreateMutex();
    snapshotLock=xSemaphoreCreateMutex();
    if (!pilotBox || !settingsBox || !uiLock || !snapshotLock) startupFailure();
    publishSettings();
    if (xTaskCreatePinnedToCore(inputTask,"InputTask",6144,nullptr,4,nullptr,1)!=pdPASS ||
        xTaskCreatePinnedToCore(serviceTask,"NetworkTask",12288,&ui,2,nullptr,0)!=pdPASS ||
        xTaskCreatePinnedToCore(serviceTask,"DisplayTask",8192,nullptr,1,nullptr,0)!=pdPASS ||
        xTaskCreatePinnedToCore(radioTask,"RadioTask",8192,nullptr,5,nullptr,1)!=pdPASS)
        startupFailure();
    // Diagnostics are optional and must never prevent RC startup.
    xTaskCreatePinnedToCore(csvTask,"RadioCSV",4096,nullptr,1,nullptr,0);
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}
