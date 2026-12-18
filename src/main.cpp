#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "AppConfig.h"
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
    bool tuneRequested;
};

// Network and display share preferences, WiFi and UI state. Neither real-time
// task ever takes uiLock. Single-entry queues replace obsolete commands.
ControllerState ui;
RadioState radio, published;
QueueHandle_t pilotBox, settingsBox;
SemaphoreHandle_t uiLock, snapshotLock;

void publishSettings()
{
    Settings s{ui.imuTuning, ui.positionTuning, ui.altitudeTuning,ui.tuneRequested};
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
    Pilot p;
    Settings tuning;
    // Start the slot clock only once the input task has produced a full sample.
    xQueuePeek(pilotBox,&p,portMAX_DELAY);
    constexpr TickType_t interval=AppConfig::RADIO_SEND_INTERVAL_MS;
    TickType_t last=xTaskGetTickCount()-interval, rateStart=last+interval;
    uint32_t rcBase=0, inputBase=p.samples;
    uint32_t adcBase=p.adcTotalUs;
    for (;;) {
        const TickType_t now=xTaskGetTickCount();
        const TickType_t elapsed=now-last;
        bool launch=false;
        if (elapsed >= interval) {
            radio.missedSlots+=elapsed/interval-1;
            if (elapsed>interval) ++radio.lateSlots;
            // Correct a single late tick without accumulating drift. Rebase
            // longer stalls so the next release is never less than 4 ms away.
            last=(elapsed==interval+1) ? last+interval : now;
            xQueuePeek(pilotBox,&p,0);
            xQueuePeek(settingsBox,&tuning,0);
            radio.tuneRequested=tuning.tuneRequested;
            const uint32_t ms=millis();
            launch=p.samples && ms-p.sampleMs<40 && ms-p.switchMs<40;
            if (!launch) ++radio.staleInputSlots;
        }
        RadioLink::update(p.command,tuning.imu,tuning.position,tuning.altitude,
                          p.inputs,radio,launch);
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
        if (elapsed >= interval && xSemaphoreTake(snapshotLock,0)==pdTRUE) {
            published=radio;
            xSemaphoreGive(snapshotLock);
        }
        vTaskDelay(1);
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
        if (network) {
            TelemetryUdp::update(ui.radio);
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
        "s3_ms,fc_ui_ms,wifi,rc_hz,input_hz,ack_pct,retries_1s,pa,rc_total,config_total,"
        "ack_ok_total,max_rt_total,retries_total,ack_empty_total,ack_data_total,decode_reject_total,"
        "ack_age_ms,ui_total,ui_seq,ui_age_ms,ui_max_gap_ms,ui_flags_hex,alt_valid,alt_cm,"
        "alt_invalid_total,ui_timeout_total,tx_max_gap_us,tx_max_completion_us,late_total,"
        "missed_total,stale_input_total,driver_error_total,"
        "adc_avg_us_1s,adc_max_us,input_max_gap_us,input_overrun_total,tune_requested,tune_fc,"
        "rc_pct,rc_report_age_ms,fc_rc_received,fc_rc_missing,fc_rc_max_gap_ms,fc_rc_span_ms";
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
        char row[512];
        const int n=snprintf(row,sizeof row,
            "%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,"
            "%u,%u,%u,%u,%u,%u,%d,%u,%u,%d,%u,%04X,%u,%s,"
            "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%u,%u,%u,%u\r\n",
            now,r.uiFcMs,unsigned(WiFi.status()==WL_CONNECTED),r.rcHz,r.inputHz,
            r.linkStatsValid?int(r.ackSuccessPercent):-1,r.retriesLastSecond,r.radioPowerLevel,
            r.rcStarts,r.configStarts,r.txOkCount,r.txFailCount,r.retryTotal,r.ackEmpty,
            r.ackWithData,r.payloadRejected,r.txOkCount?int(now-r.lastAckMs):-1,
            r.uiReceived,r.telemetrySequence,r.uiReceived?int(now-r.lastTelemetryTimeMs):-1,
            r.uiMaxGapMs,r.uiSensorFlags,unsigned(valid),altitude,r.uiInvalidAlt,r.uiExpired,
            r.txMaxGapUs,r.txMaxCompletionUs,r.lateSlots,r.missedSlots,r.staleInputSlots,r.driverErrors,
            r.adcAvgUs,r.adcMaxUs,r.inputMaxGapUs,r.inputOverruns,unsigned(r.tuneRequested),
            TelemetryStatus::uiFresh(r,now) && (r.uiSensorFlags&RcProtocol::UI_MODE_PRESENT)
                ? int(bool(r.uiSensorFlags&RcProtocol::UI_TUNE_STREAM)) : -1,
            r.rcKnown(now)?int(r.linkQualityPercent):-1,
            r.rcReport.magic?int(now-r.rcReportMs):-1,
            unsigned(r.rcReport.received),unsigned(r.rcReport.missing),
            unsigned(r.rcReport.maxGapMs),unsigned(r.rcReport.spanMs));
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
