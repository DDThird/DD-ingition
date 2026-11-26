#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WebServer.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <driver/gptimer.h>
#include <driver/gpio_filter.h>   // ← ДОБАВЛЕНО: аппаратный фильтр
#include <esp_attr.h>
#include <esp_timer.h>
#include <Preferences.h>
#include "soc/gpio_struct.h"
#include <ElegantOTA.h>

#define PIN_HALL      4
#define PIN_PHASE     9
#define PIN_COIL      18
#define PIN_COIL2     10
#define PIN_LED       2
#define PIN_BTN_NEXT  6
#define PIN_BTN_PREV  7
#define PIN_BTN_WIFI  5
#define PIN_BTN_BT    3
#define PIN_SDA       15
#define PIN_SCL       16
#define BT_NAME "DD/// ignition"
#define BT_PASS "12345678"
#define SCREEN_W 128
#define SCREEN_H 64
#define PULSE_WIDTH_US    10000
#define MIN_LOW_US        300
#define REV_TIMEOUT_US    1500000
#define STAB_RPM_HIGH   850.0f
#define STAB_RPM_MID    800.0f
#define STAB_RPM_LOW    750.0f
#define STAB_BOOST_MAX  2.0f
#define STAB_BOOST_MID  1.0f

// ===== АППАРАТНЫЙ ФИЛЬТР ШУМОВ =====
// Окно выборки и порог. Импульсы короче HALL_FILTER_THRES_NS отбрасываются.
// 1000 нс окно / 500 нс порог — безопасно для 10k об/мин (период 6000 мкс).
// Если помехи пробиваются — увеличьте до 2000/1000 или 5000/2000.
#define HALL_FILTER_WINDOW_NS  1000
#define HALL_FILTER_THRES_NS   500

const int NUM_POINTS = 19;
const int rpmPoints[19] = {1000,1500,2000,2500,3000,3500,4000,4500,5000,5500,6000,6500,7000,7500,8000,8500,9000,9500,10000};
volatile float adv_666MZ8[19]     = {2.0f,6.0f,10.0f,15.0f,20.0f,24.0f,28.0f,28.0f,28.0f,25.0f,22.0f,21.0f,20.0f,20.0f,20.0f,20.0f,20.0f,20.0f,20.0f};
volatile float adv_750WolfMZ8[19] = {1.0f,4.5f,8.0f,12.0f,16.0f,19.0f,22.0f,22.0f,22.0f,22.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f};
volatile float adv_650MZ10[19]    = {2.0f,7.0f,12.0f,17.5f,23.0f,27.5f,32.0f,32.0f,32.0f,30.0f,28.0f,26.5f,25.0f,25.0f,25.0f,25.0f,25.0f,25.0f,25.0f};
volatile float adv_2T_MZ_1mm[19]  = {2.0f,5.0f,8.0f,10.0f,12.0f,13.5f,15.0f,16.5f,18.0f,18.0f,18.0f,17.0f,16.0f,15.0f,14.0f,14.0f,14.0f,14.0f,14.0f};
const char* profileNames[4] = {"666MZ8","750WolfMZ8","650MZ10","2T_MZ_1mm"};
volatile uint8_t activeProfile = 0;
volatile uint16_t revLimit = 10000;
volatile uint16_t revLimitOff = 9800;
volatile bool revLimitEnabled = true;
volatile bool revLimitHit = false;
volatile uint8_t revOverCount = 0;          // ← ДОБАВЛЕНО: гистерезис отсечки
volatile bool stabRpmEnabled = true;
volatile bool stabBoostActive = false;
volatile float shutterDeg = 72.0f;
volatile uint32_t currentRpm = 0;
volatile uint32_t smoothedPeriod = 0;
volatile uint32_t smoothedDelayUs = 0;
volatile float currentAdvance = 0.0f;
volatile uint32_t isrDelayUs = 0;
volatile uint32_t currentFreq = 0;
volatile bool isrCheckHigh = false;
volatile uint32_t isrCheckTime = 0;
volatile uint32_t noiseCount = 0;
volatile uint32_t validEdges = 0;
volatile bool isrNewEdgeReady = false;
volatile uint32_t isrEdgeTime = 0;
volatile bool isrRiseEdge = false;
volatile uint32_t isrPeriod = 0;
volatile bool isrPhaseLow = false;
volatile uint32_t lastIsrTime = 0;
volatile uint32_t lastEdgeTimeAny = 0;
volatile uint32_t lastRiseTime = 0;
volatile uint32_t lastFallDiagTime = 0;
volatile uint8_t shutterIdx = 0;
volatile uint32_t shutterPulseUs[2] = {0,0};
volatile uint32_t shutterPeriodUs[2] = {0,0};
volatile uint32_t shutterSmoothedUs[2] = {0,0};
volatile float shutterDutyDeg[2] = {0.0f,0.0f};
volatile bool shutterDataReady = false;
volatile bool phaseSensorEnabled = false;
volatile bool phaseSensorFound = false;
volatile uint32_t lastPhaseTime = 0;
const uint32_t PHASE_TIMEOUT_US = 1000000;
volatile bool bootMode = true;
volatile uint32_t bootRevCounter = 0;
volatile uint8_t bootStableCount = 0;       // ← ДОБАВЛЕНО: для выхода из bootMode по RPM
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
const char* AP_SSID = "DD///_Ignition";
const char* AP_PASS = "12345678";
WebServer server(80);
volatile bool wifiEnabled = true;
BLECharacteristic *pTxCharacteristic = nullptr;
bool btEnabled = true;
bool btClientConnected = false;
gptimer_handle_t timerCoil = NULL;
gptimer_handle_t timerCoil2 = NULL;
gptimer_handle_t timerPulseGuard = NULL;
gptimer_handle_t timerCheck = NULL;
gpio_glitch_filter_handle_t hallFilter = NULL;   // ← ДОБАВЛЕНО: хэндл фильтра
TaskHandle_t ignitionTaskHandle = NULL;
portMUX_TYPE advMux = portMUX_INITIALIZER_UNLOCKED;

void ignitionTask(void * parameter);
static void IRAM_ATTR hallISR();
static void IRAM_ATTR phaseISR();
static bool IRAM_ATTR onCoilAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx);
static bool IRAM_ATTR onPulseGuardAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx);
static bool IRAM_ATTR onCheckAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx);
void drawGraph();
String buildPage();

volatile uint32_t dispRpm = 0;
volatile float dispAdv = 0.0f;
volatile bool dispInside = false;
uint32_t lastBtnWifi = 0;
bool btnWifiPrev = true;
uint32_t lastBtnBt = 0;
bool btnBtPrev = true;
int screen = 0;
bool isNextHeld = false;
uint32_t nextHoldStart = 0;
bool profileJustChanged = false;
bool isPrevHeld = false;
uint32_t prevHoldStart = 0;
bool prevLongFired = false;

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) { btClientConnected = true; };
    void onDisconnect(BLEServer* pServer) { btClientConnected = false; if (btEnabled) pServer->startAdvertising(); }
};
// ===== ISR ДАТЧИКА ХОЛЛА =====
// Программный фильтр УБРАН. Аппаратный фильтр уже отбросил короткие помехи
// до входа в это прерывание. Здесь только запускаем проверку через 50 мкс.
static void IRAM_ATTR hallISR() {
    uint32_t now = (uint32_t)esp_timer_get_time();
    bool isHigh = (GPIO.in & (1ULL << PIN_HALL)) != 0;
    gptimer_stop(timerCheck);
    gptimer_alarm_config_t cfgCheck = { .alarm_count = 50, .reload_count = 0, .flags = { .auto_reload_on_alarm = false } };
    gptimer_set_raw_count(timerCheck, 0);
    gptimer_set_alarm_action(timerCheck, &cfgCheck);
    gptimer_start(timerCheck);
    isrCheckHigh = isHigh;
    isrCheckTime = now;
}

static void IRAM_ATTR phaseISR() {
    uint32_t now = (uint32_t)esp_timer_get_time();
    if (now - lastPhaseTime < 200) return;
    lastPhaseTime = now;
    phaseSensorFound = true;
}

static bool IRAM_ATTR onCoilAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx) {
    (void)timer; (void)edata; (void)user_ctx;
    GPIO.out_w1ts = (1ULL << PIN_COIL);
    GPIO.out_w1ts = (1ULL << PIN_COIL2);
    return false;
}

static bool IRAM_ATTR onPulseGuardAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx) {
    (void)timer; (void)edata; (void)user_ctx;
    GPIO.out_w1tc = (1ULL << PIN_COIL);
    GPIO.out_w1tc = (1ULL << PIN_COIL2);
    return false;
}

// ===== ОСНОВНАЯ ОБРАБОТКА ФРОНТОВ =====
// Аппаратный фильтр убрал короткие иголки. Здесь вторая линия защиты:
// на спаде проверяем, что HIGH был не короче 50 мкс (иначе это не шторка).
static bool IRAM_ATTR onCheckAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx) {
    (void)timer; (void)edata; (void)user_ctx;
    bool currentState = (GPIO.in & (1ULL << PIN_HALL)) != 0;
    if (currentState != isrCheckHigh) { noiseCount++; return false; }
    validEdges++;
    uint32_t now = isrCheckTime;

    if (isrCheckHigh) {
        // ===== ПОДЪЁМ (A) =====
        lastRiseTime = now;
        GPIO.out_w1tc = (1ULL << PIN_COIL);
        GPIO.out_w1tc = (1ULL << PIN_COIL2);
        isrRiseEdge = true;

        if (isrDelayUs > 0 && !bootMode) {
            gptimer_stop(timerCoil); gptimer_stop(timerCoil2);
            gptimer_alarm_config_t cfg = { .alarm_count = (uint64_t)isrDelayUs, .reload_count = 0, .flags = { .auto_reload_on_alarm = false } };
            bool usePhase = phaseSensorEnabled && phaseSensorFound;
            bool c1 = true, c2 = true;
            if (usePhase) { c1 = isrPhaseLow; c2 = !isrPhaseLow; }
            if (c1) { gptimer_set_raw_count(timerCoil, 0); gptimer_set_alarm_action(timerCoil, &cfg); gptimer_start(timerCoil); }
            if (c2) { gptimer_set_raw_count(timerCoil2, 0); gptimer_set_alarm_action(timerCoil2, &cfg); gptimer_start(timerCoil2); }
        }
    } else {
        // ===== СПАД (B) =====
        uint32_t period = (lastRiseTime != 0) ? (now - lastRiseTime) : 0;
        isrPeriod = period;
        uint32_t highTime = now - lastRiseTime;

        // ← ВТОРАЯ ЛИНИЯ ЗАЩИТЫ: слишком короткий HIGH = не настоящий спад
        if (highTime < 50) {
            noiseCount++;
            return false;
        }

        isrPhaseLow = (GPIO.in & (1ULL << PIN_PHASE)) == 0;
        if (highTime > 100 && highTime < 100000) {
            shutterPulseUs[shutterIdx] = highTime;
            if (lastFallDiagTime > 0) shutterPeriodUs[shutterIdx] = now - lastFallDiagTime;
            lastFallDiagTime = now;
            shutterIdx = !shutterIdx;
            shutterDataReady = true;
        }
        if ((now - lastPhaseTime) < PHASE_TIMEOUT_US) phaseSensorFound = true;
        else phaseSensorFound = false;
        isrRiseEdge = false;

        gptimer_stop(timerCoil); gptimer_stop(timerCoil2);
        GPIO.out_w1tc = (1ULL << PIN_COIL);
        GPIO.out_w1tc = (1ULL << PIN_COIL2);

        // Порог поднят с 1000 до 1500: одиночная помеха с ложным RPM не блокирует искру
        if (isrDelayUs > 0 && (bootMode || currentRpm <= 1500)) {
            gptimer_alarm_config_t cfg = { .alarm_count = (uint64_t)isrDelayUs, .reload_count = 0, .flags = { .auto_reload_on_alarm = false } };
            bool usePhase = phaseSensorEnabled && phaseSensorFound;
            bool c1 = true, c2 = true;
            if (usePhase) { c1 = isrPhaseLow; c2 = !isrPhaseLow; }
            if (c1) { gptimer_set_raw_count(timerCoil, 0); gptimer_set_alarm_action(timerCoil, &cfg); gptimer_start(timerCoil); }
            if (c2) { gptimer_set_raw_count(timerCoil2, 0); gptimer_set_alarm_action(timerCoil2, &cfg); gptimer_start(timerCoil2); }
        }
    }
    isrEdgeTime = now;
    isrNewEdgeReady = true;
    if (ignitionTaskHandle != NULL) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(ignitionTaskHandle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    return false;
}

void ignitionTask(void * parameter) {
    (void)parameter;
    static uint32_t lastFallTimeTask = 0;
    for(;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!isrNewEdgeReady) {
            uint32_t now = (uint32_t)esp_timer_get_time();
            if (lastEdgeTimeAny != 0 && (now - lastEdgeTimeAny) > REV_TIMEOUT_US) {
                currentRpm = 0; currentAdvance = 0.0f; currentFreq = 0;
                smoothedPeriod = 0; isrDelayUs = 0;
                bootMode = true; bootRevCounter = 0; bootStableCount = 0;
                revLimitHit = false; revOverCount = 0;
                lastEdgeTimeAny = 0;
                lastFallTimeTask = 0;
            }
            continue;
        }
        uint32_t edgeTime = isrEdgeTime;
        bool rise = isrRiseEdge;
        isrNewEdgeReady = false;
        if (rise) continue;
        if (lastFallTimeTask != 0) {
            uint32_t period = edgeTime - lastFallTimeTask;
            if (period > 5000 && period < 1500000) {
                currentRpm = 60000000UL / period;
                if (smoothedPeriod == 0 || abs((int)(period - smoothedPeriod)) > 2000) smoothedPeriod = period;
                else smoothedPeriod = (smoothedPeriod * 9 + period) / 10;
            }
        }
        lastFallTimeTask = edgeTime;

        if (bootMode) {
            isrDelayUs = 1;
            bootRevCounter++;
            // ← ВЫХОД ИЗ bootMode: либо 300 оборотов, либо устойчивый RPM > 800 (3 подряд)
            if (currentRpm > 800) { if (bootStableCount < 5) bootStableCount++; }
            else bootStableCount = 0;
            if (bootStableCount >= 3 || bootRevCounter >= 300) {
                bootMode = false; smoothedDelayUs = 0; bootStableCount = 0;
            }
            continue;
        }
        if (smoothedPeriod == 0) continue;

        float usPerDeg = (float)smoothedPeriod / 360.0f;
        volatile float* activeTable = adv_666MZ8;
        if (activeProfile == 1) activeTable = adv_750WolfMZ8;
        else if (activeProfile == 2) activeTable = adv_650MZ10;
        else if (activeProfile == 3) activeTable = adv_2T_MZ_1mm;
        float adv = 0.0f;
        if (currentRpm < 1000) adv = 0.0f;
        else if (currentRpm >= 10000) adv = activeTable[18];
        else {
            for (int i = 0; i < 18; i++) {
                if (currentRpm >= (uint32_t)rpmPoints[i] && currentRpm < (uint32_t)rpmPoints[i+1]) {
                    float t = (float)(currentRpm - rpmPoints[i]) / (float)(rpmPoints[i+1] - rpmPoints[i]);
                    adv = activeTable[i] + t * (activeTable[i+1] - activeTable[i]);
                    break;
                }
            }
        }
        if (stabRpmEnabled) {
            float boost = 0.0f;
            if (currentRpm > STAB_RPM_HIGH) { boost = 0.0f; stabBoostActive = false; }
            else if (currentRpm > STAB_RPM_MID) {
                float t = (STAB_RPM_HIGH - currentRpm) / (STAB_RPM_HIGH - STAB_RPM_MID);
                boost = t * STAB_BOOST_MID; stabBoostActive = true;
            } else if (currentRpm > STAB_RPM_LOW) {
                float t = (STAB_RPM_MID - currentRpm) / (STAB_RPM_MID - STAB_RPM_LOW);
                boost = STAB_BOOST_MID + t * (STAB_BOOST_MAX - STAB_BOOST_MID); stabBoostActive = true;
            } else { boost = STAB_BOOST_MAX; stabBoostActive = true; }
            adv += boost;
            if (adv > 40.0f) adv = 40.0f;
        } else { stabBoostActive = false; }
        currentAdvance = adv;

        // ← ГИСТЕРЕЗИС ОТСЕЧКИ: срабатывает только после 3 подряд превышений
        if (revLimitEnabled) {
            if (currentRpm >= revLimit) {
                if (revOverCount < 5) revOverCount++;
                if (revOverCount >= 3) revLimitHit = true;
            } else if (currentRpm < revLimitOff) {
                revOverCount = 0;
                revLimitHit = false;
            }
        } else { revLimitHit = false; revOverCount = 0; }
        if (revLimitHit) { isrDelayUs = 0; continue; }

        float localShutterDeg = shutterDeg;
        if (localShutterDeg < 10.0f || localShutterDeg > 180.0f) localShutterDeg = 72.0f;
        uint32_t delayUs;
        if (bootMode || currentRpm <= 1000) {
            delayUs = (uint32_t)((360.0f - adv) * usPerDeg);
        } else {
            float degFromRiseToSpark = localShutterDeg - adv;
            if (degFromRiseToSpark < 0) degFromRiseToSpark = 0;
            delayUs = (uint32_t)(degFromRiseToSpark * usPerDeg);
        }
        uint32_t maxDelay = (smoothedPeriod > MIN_LOW_US) ? (smoothedPeriod - MIN_LOW_US) : 1;
        if (delayUs > maxDelay) delayUs = maxDelay;
        if (delayUs == 0) delayUs = 1;
        isrDelayUs = delayUs;
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_COIL, OUTPUT); GPIO.out_w1tc = (1ULL << PIN_COIL);
    pinMode(PIN_COIL2, OUTPUT); GPIO.out_w1tc = (1ULL << PIN_COIL2);
    pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
    pinMode(PIN_BTN_NEXT, INPUT_PULLUP);
    pinMode(PIN_BTN_PREV, INPUT_PULLUP);
    pinMode(PIN_BTN_WIFI, INPUT_PULLUP);
    pinMode(PIN_BTN_BT, INPUT_PULLUP);
    pinMode(PIN_HALL, INPUT_PULLUP);
    pinMode(PIN_PHASE, INPUT_PULLUP);

    // ===== АППАРАТНЫЙ ФИЛЬТР ШУМОВ НА PIN_HALL =====
    // ESP32-S3 + Arduino core 3.3.12 (IDF 5.5) — поддерживается.
    // Импульсы короче HALL_FILTER_THRES_NS не вызовут прерывание вообще.
    {
        gpio_flex_glitch_filter_config_t filter_cfg = {
            .clk_src = GLITCH_FILTER_CLK_SRC_DEFAULT,
            .gpio_num = (gpio_num_t)PIN_HALL,
            .window_width_ns = HALL_FILTER_WINDOW_NS,
            .window_thres_ns = HALL_FILTER_THRES_NS,
        };
        esp_err_t err = gpio_new_flex_glitch_filter(&filter_cfg, &hallFilter);
        if (err == ESP_OK) {
            gpio_glitch_filter_enable(hallFilter);
            Serial.println("Hall HW glitch filter enabled");
        } else {
            Serial.printf("Hall HW glitch filter FAILED: %d\n", err);
        }
    }

    if (digitalRead(PIN_BTN_NEXT) == LOW) {
        Preferences resetPrefs;
        if (resetPrefs.begin("ignition", false)) { resetPrefs.clear(); resetPrefs.end(); }
        delay(1000);
    }
    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        display.clearDisplay(); display.setTextColor(SSD1306_WHITE); display.setTextSize(4);
        int16_t x1, y1; uint16_t w, h;
        display.getTextBounds("DD///", 0, 0, &x1, &y1, &w, &h);
        display.setCursor((SCREEN_W - w) / 2, (SCREEN_H - h) / 2);
        display.print("DD///"); display.display(); delay(2000);
    }

    Preferences prefs;
    if (prefs.begin("ignition", false)) {
        for (int i = 0; i < NUM_POINTS; i++) {
            adv_666MZ8[i]     = prefs.getFloat(("adv0_" + String(i)).c_str(), adv_666MZ8[i]);
            adv_750WolfMZ8[i] = prefs.getFloat(("adv1_" + String(i)).c_str(), adv_750WolfMZ8[i]);
            adv_650MZ10[i]    = prefs.getFloat(("adv2_" + String(i)).c_str(), adv_650MZ10[i]);
            adv_2T_MZ_1mm[i]  = prefs.getFloat(("adv3_" + String(i)).c_str(), adv_2T_MZ_1mm[i]);
        }
        activeProfile = prefs.getUChar("activeProf", 0);
        if (activeProfile > 3) activeProfile = 0;
        stabRpmEnabled = prefs.getBool("stabRpm", true);
        phaseSensorEnabled = prefs.getBool("camEn", false);
        wifiEnabled = prefs.getBool("wifiEn", true);
        btEnabled = prefs.getBool("btEn", true);
        revLimit = prefs.getUShort("revLim", 10000);
        revLimitEnabled = prefs.getBool("revEn", true);
        shutterDeg = prefs.getFloat("shutDeg", 72.0f);
        if (shutterDeg < 10.0f || shutterDeg > 180.0f) shutterDeg = 72.0f;
        prefs.end();
    }
    revLimitOff = (revLimit > 200) ? (revLimit - 200) : 900;

    gptimer_config_t cfg = { .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000, .intr_priority = 1, .flags = {} };
    gptimer_new_timer(&cfg, &timerCoil);
    gptimer_event_callbacks_t cbs = { .on_alarm = onCoilAlarm };
    gptimer_register_event_callbacks(timerCoil, &cbs, NULL); gptimer_enable(timerCoil);
    gptimer_new_timer(&cfg, &timerCoil2);
    gptimer_register_event_callbacks(timerCoil2, &cbs, NULL); gptimer_enable(timerCoil2);
    gptimer_new_timer(&cfg, &timerPulseGuard);
    gptimer_event_callbacks_t cbsGuard = { .on_alarm = onPulseGuardAlarm };
    gptimer_register_event_callbacks(timerPulseGuard, &cbsGuard, NULL); gptimer_enable(timerPulseGuard);
    gptimer_new_timer(&cfg, &timerCheck);
    gptimer_event_callbacks_t cbsCheck = { .on_alarm = onCheckAlarm };
    gptimer_register_event_callbacks(timerCheck, &cbsCheck, NULL); gptimer_enable(timerCheck);

    attachInterrupt(digitalPinToInterrupt(PIN_HALL), hallISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_PHASE), phaseISR, CHANGE);

    BaseType_t ret = xTaskCreatePinnedToCore(ignitionTask, "IgnitionTask", 4096, NULL, 5, &ignitionTaskHandle, 0);
    if (ret != pdPASS) Serial.println("Task create FAIL");

    if (wifiEnabled) {
        WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS);
        ElegantOTA.begin(&server, "DD///", "12345678"); server.begin();
    } else { WiFi.mode(WIFI_OFF); }
    if (btEnabled) {
        BLEDevice::init(BT_NAME);
        BLEServer *pServer = BLEDevice::createServer();
        pServer->setCallbacks(new MyServerCallbacks());
        BLEService *pService = pServer->createService("180F");
        pTxCharacteristic = pService->createCharacteristic("2A19", BLECharacteristic::PROPERTY_NOTIFY);
        pTxCharacteristic->addDescriptor(new BLE2902()); pService->start();
        BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
        pAdvertising->addServiceUUID(pService->getUUID());
        pAdvertising->setScanResponse(true); pAdvertising->setMinPreferred(0x06); pAdvertising->setMinPreferred(0x12);
        BLEDevice::startAdvertising();
    }

    server.on("/", HTTP_GET, []() { server.send(200, "text/html", buildPage()); });
        server.on("/api/config", HTTP_GET, []() {
        String j = "{\"active\":" + String(activeProfile) + ",\"tables\":[";
        j += "{\"name\":\"666MZ8\",\"adv\":["; for (int i=0; i<NUM_POINTS; i++) { if(i) j += ","; j += String(adv_666MZ8[i],1); } j += "]},";
        j += "{\"name\":\"750WolfMZ8\",\"adv\":["; for (int i=0; i<NUM_POINTS; i++) { if(i) j += ","; j += String(adv_750WolfMZ8[i],1); } j += "]},";
        j += "{\"name\":\"650MZ10\",\"adv\":["; for (int i=0; i<NUM_POINTS; i++) { if(i) j += ","; j += String(adv_650MZ10[i],1); } j += "]},";
        j += "{\"name\":\"2T_MZ_1mm\",\"adv\":["; for (int i=0; i<NUM_POINTS; i++) { if(i) j += ","; j += String(adv_2T_MZ_1mm[i],1); } j += "]}";
        j += "],\"stabRpm\":" + String(stabRpmEnabled ? "true" : "false") + ",\"revEn\":" + String(revLimitEnabled ? "true" : "false") + ",\"revVal\":" + String(revLimit) + ",\"camEn\":" + String(phaseSensorEnabled ? "true" : "false") + ",\"shutDeg\":" + String(shutterDeg, 1) + "}";
        server.send(200, "application/json", j);
    });
    server.on("/api/config", HTTP_POST, []() {
        String body = server.arg("plain"); int profIdx = -1; int pPos = body.indexOf("prof=");
        if (pPos >= 0) { int pEnd = body.indexOf('&', pPos); String pStr = (pEnd < 0) ? body.substring(pPos+5) : body.substring(pPos+5, pEnd); profIdx = pStr.toInt(); }
        if (profIdx >= 0 && profIdx <= 3) {
            int pos = body.indexOf("adv=");
            if (pos >= 0) {
                int end = body.indexOf('&', pos); String advStr = (end < 0) ? body.substring(pos + 4) : body.substring(pos + 4, end);
                int idx = 0, start = 0; portENTER_CRITICAL(&advMux);
                for (int i = 0; i <= (int)advStr.length(); i++) {
                    if (i == (int)advStr.length() || advStr[i] == ',') {
                        if (idx < NUM_POINTS) {
                            float val = advStr.substring(start, i).toFloat(); if (val > 40.0f) val = 40.0f;
                            if (profIdx == 0) adv_666MZ8[idx] = val; else if (profIdx == 1) adv_750WolfMZ8[idx] = val; else if (profIdx == 2) adv_650MZ10[idx] = val; else adv_2T_MZ_1mm[idx] = val;
                            idx++;
                        }
                        start = i + 1;
                    }
                }
                portEXIT_CRITICAL(&advMux);
                Preferences savePrefs;
                if (savePrefs.begin("ignition", false)) {
                    for (int i = 0; i < NUM_POINTS; i++) {
                        String key = "adv" + String(profIdx) + "_" + String(i);
                                                float val = (profIdx == 0) ? adv_666MZ8[i] : (profIdx == 1 ? adv_750WolfMZ8[i] : (profIdx == 2 ? adv_650MZ10[i] : adv_2T_MZ_1mm[i]));
                        savePrefs.putFloat(key.c_str(), val);
                    }
                    savePrefs.end();
                }
            }
        }
        server.send(200, "application/json", "{\"ok\":true}");
    });
    server.on("/api/profile", HTTP_POST, []() { String body = server.arg("plain"); int pos = body.indexOf("prof="); if (pos >= 0) { int pEnd = body.indexOf('&', pos); String pStr = (pEnd < 0) ? body.substring(pos+5) : body.substring(pos+5, pEnd); int newProf = pStr.toInt(); if (newProf >= 0 && newProf <= 3) { activeProfile = newProf; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putUChar("activeProf", activeProfile); savePrefs.end(); } } } server.send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/stab", HTTP_POST, []() { String body = server.arg("plain"); stabRpmEnabled = body.indexOf("true") >= 0; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("stabRpm", stabRpmEnabled); savePrefs.end(); } server.send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/cam", HTTP_POST, []() { String body = server.arg("plain"); phaseSensorEnabled = body.indexOf("true") >= 0; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("camEn", phaseSensorEnabled); savePrefs.end(); } server.send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/shutter", HTTP_POST, []() { if (currentRpm > 0) { server.send(409, "application/json", "{\"err\":\"stop engine first\"}"); return; } String body = server.arg("plain"); float v = body.toFloat();
    if (v < 10.0f) v = 10.0f; if (v > 180.0f) v = 180.0f; portENTER_CRITICAL(&advMux); shutterDeg = v; portEXIT_CRITICAL(&advMux); Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putFloat("shutDeg", v); savePrefs.end(); } server.send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/limit", HTTP_POST, []() { String body = server.arg("plain"); int vPos = body.indexOf("val="); int ePos = body.indexOf("en="); if (vPos >= 0) { int vEnd = body.indexOf('&', vPos); String vStr = (vEnd < 0) ? body.substring(vPos+4) : body.substring(vPos+4, vEnd); revLimit = vStr.toInt(); if (revLimit < 1000) revLimit = 1000; if (revLimit > 12000) revLimit = 12000; revLimitOff = (revLimit > 200) ? (revLimit - 200) : 900; } if (ePos >= 0) { int eEnd = body.indexOf('&', ePos); String eStr = (eEnd < 0) ? body.substring(ePos+3) : body.substring(ePos+3, eEnd); revLimitEnabled = (eStr == "true"); } Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putUShort("revLim", revLimit); savePrefs.putBool("revEn", revLimitEnabled); savePrefs.end(); } server.send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/reset", HTTP_POST, []() {
        String body = server.arg("plain"); int profIdx = -1; int pPos = body.indexOf("prof=");
        if (pPos >= 0) { int pEnd = body.indexOf('&', pPos); String pStr = (pEnd < 0) ? body.substring(pPos+5) : body.substring(pPos+5, pEnd); profIdx = pStr.toInt(); }
        float def666[19] = {2.0f,6.0f,10.0f,15.0f,20.0f,24.0f,28.0f,28.0f,28.0f,25.0f,22.0f,21.0f,20.0f,20.0f,20.0f,20.0f,20.0f,20.0f,20.0f};
        float def750[19] = {1.0f,4.5f,8.0f,12.0f,16.0f,19.0f,22.0f,22.0f,22.0f,22.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f,18.0f};
        float def650[19] = {2.0f,7.0f,12.0f,17.5f,23.0f,27.5f,32.0f,32.0f,32.0f,30.0f,28.0f,26.5f,25.0f,25.0f,25.0f,25.0f,25.0f,25.0f,25.0f};
        float def2T[19]  = {2.0f,5.0f,8.0f,10.0f,12.0f,13.5f,15.0f,16.5f,18.0f,18.0f,18.0f,17.0f,16.0f,15.0f,14.0f,14.0f,14.0f,14.0f,14.0f};
        Preferences savePrefs;
        if (savePrefs.begin("ignition", false)) {
            if (profIdx == 0 || profIdx == -1) { for (int i=0; i<NUM_POINTS; i++) { adv_666MZ8[i] = def666[i]; savePrefs.putFloat(("adv0_"+String(i)).c_str(), def666[i]); } }
            if (profIdx == 1 || profIdx == -1) { for (int i=0; i<NUM_POINTS; i++) { adv_750WolfMZ8[i] = def750[i]; savePrefs.putFloat(("adv1_"+String(i)).c_str(), def750[i]); } }
            if (profIdx == 2 || profIdx == -1) { for (int i=0; i<NUM_POINTS; i++) { adv_650MZ10[i] = def650[i]; savePrefs.putFloat(("adv2_"+String(i)).c_str(), def650[i]); } }
            if (profIdx == 3 || profIdx == -1) { for (int i=0; i<NUM_POINTS; i++) { adv_2T_MZ_1mm[i] = def2T[i]; savePrefs.putFloat(("adv3_"+String(i)).c_str(), def2T[i]); } }
            savePrefs.end();
        }
        server.send(200, "application/json", "{\"ok\":true}");
    });
    server.on("/api/live", HTTP_GET, []() {
        String j = "{\"rpm\":" + String(currentRpm) + ",\"adv\":" + String(currentAdvance, 1) + ",\"inside\":" + (dispInside ? "true" : "false") + ",\"stabActive\":" + String(stabBoostActive ? "true" : "false") + ",\"limitHit\":" + String(revLimitHit ? "true" : "false") + ",\"prof\":" + String(activeProfile) + ",\"phase\":" + String(phaseSensorFound ? "true" : "false") + ",\"boot\":" + String(bootMode ? "true" : "false") + ",\"bootCnt\":" + String(bootRevCounter) + ",\"noise\":" + String(noiseCount) + ",\"edges\":" + String(validEdges);
        j += ",\"p1\":" + String(shutterPulseUs[0]) + ",\"p2\":" + String(shutterPulseUs[1]);
        j += ",\"t1\":" + String(shutterPeriodUs[0]) + ",\"t2\":" + String(shutterPeriodUs[1]);
        j += ",\"d1\":" + String(shutterDutyDeg[0], 1) + ",\"d2\":" + String(shutterDutyDeg[1], 1) + "}";
        server.send(200, "application/json", j);
    });
}

void loop() {
    ElegantOTA.loop();
    if (wifiEnabled) server.handleClient();
    uint32_t now = millis();
    if (shutterDataReady) {
        uint32_t p1, p2, t1, t2;
        portENTER_CRITICAL(&advMux);
        shutterDataReady = false;
        p1 = shutterPulseUs[0]; p2 = shutterPulseUs[1]; t1 = shutterPeriodUs[0]; t2 = shutterPeriodUs[1];
        portEXIT_CRITICAL(&advMux);
        uint32_t pulses[2] = { p1, p2 }; uint32_t periods[2] = { t1, t2 };
        for (int i = 0; i < 2; i++) {
            if (periods[i] > 0) {
                float periodUs = (float)periods[i]; float highUs = (float)pulses[i];
                float bladeDeg = (highUs / periodUs) * 360.0f;
                if (bladeDeg < 0.0f) bladeDeg = 0.0f; if (bladeDeg > 360.0f) bladeDeg = 360.0f;
                shutterDutyDeg[i] = bladeDeg;
                if (shutterSmoothedUs[i] == 0) shutterSmoothedUs[i] = (uint32_t)highUs;
                else shutterSmoothedUs[i] = (shutterSmoothedUs[i] * 9 + (uint32_t)highUs) / 10;
            }
        }
    }
    bool bn = digitalRead(PIN_BTN_NEXT);
    if (bn == LOW) { if (!isNextHeld) { isNextHeld = true; nextHoldStart = now; } else if (!profileJustChanged && (now - nextHoldStart > 3000)) { activeProfile = (activeProfile + 1) % 4; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putUChar("activeProf", activeProfile); savePrefs.end(); } profileJustChanged = true; } }
    else { if (isNextHeld) { if (!profileJustChanged && (now - nextHoldStart < 1000)) screen = (screen + 1) % 2; isNextHeld = false; profileJustChanged = false; } }
    bool bp = digitalRead(PIN_BTN_PREV);
    if (bp == LOW) { if (!isPrevHeld) { isPrevHeld = true; prevHoldStart = now; prevLongFired = false; } else if (!prevLongFired && (now - prevHoldStart > 1000)) { revLimitEnabled = !revLimitEnabled; prevLongFired = true; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("revEn", revLimitEnabled); savePrefs.end(); } } }
    else { if (isPrevHeld) { if (!prevLongFired && (now - prevHoldStart < 1000)) { stabRpmEnabled = !stabRpmEnabled; Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("stabRpm", stabRpmEnabled); savePrefs.end(); } } isPrevHeld = false; } }
    bool bw = digitalRead(PIN_BTN_WIFI);
    if (bw == LOW && btnWifiPrev == HIGH && (now - lastBtnWifi) > 500) { lastBtnWifi = now; wifiEnabled = !wifiEnabled; if (wifiEnabled) { WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); server.begin(); } else { WiFi.mode(WIFI_OFF); WiFi.disconnect(true); } Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("wifiEn", wifiEnabled); savePrefs.end(); } }
    btnWifiPrev = bw;
    bool bb = digitalRead(PIN_BTN_BT);
    if (bb == LOW && btnBtPrev == HIGH && (now - lastBtnBt) > 500) { lastBtnBt = now; btEnabled = !btEnabled; if (btEnabled) { BLEDevice::startAdvertising(); } else { BLEDevice::stopAdvertising(); } Preferences savePrefs; if (savePrefs.begin("ignition", false)) { savePrefs.putBool("btEn", btEnabled); savePrefs.end(); } }
    btnBtPrev = bb;
    digitalWrite(PIN_LED, (currentRpm > 300) ? HIGH : LOW);
    static uint32_t lastBleSend = 0;
    if (now - lastBleSend > 200) { lastBleSend = now; if (btClientConnected && btEnabled && pTxCharacteristic != nullptr) { String data = "{\"rpm\":" + String(currentRpm) + ",\"adv\":" + String(currentAdvance, 1) + ",\"stab\":" + String(stabBoostActive ? "1" : "0") + ",\"prof\":" + String(activeProfile) + ",\"boot\":" + String(bootMode ? "1" : "0") + ",\"phase\":" + String(phaseSensorFound ? "1" : "0") + "}"; pTxCharacteristic->setValue(data.c_str()); pTxCharacteristic->notify(); } }
    static uint32_t lastDraw = 0;
    if (now - lastDraw > 200) {
        lastDraw = now;
        if (lastEdgeTimeAny != 0 && (esp_timer_get_time() - lastEdgeTimeAny) > REV_TIMEOUT_US) { dispRpm = 0; dispAdv = 0.0f; dispInside = false; }
        else { dispRpm = currentRpm; dispAdv = currentAdvance; bool isHallHigh = (GPIO.in & (1ULL << PIN_HALL)) != 0; dispInside = isHallHigh; }
        display.clearDisplay();
        if (revLimitEnabled) { int cx = 120; int cy = 4; display.drawCircle(cx, cy, 3, SSD1306_WHITE); display.drawLine(cx, cy, cx, cy - 2, SSD1306_WHITE); display.drawLine(cx, cy, cx + 2, cy, SSD1306_WHITE); }
        if (wifiEnabled) { display.drawCircle(120, 16, 3, SSD1306_WHITE); display.drawLine(117, 16, 123, 16, SSD1306_WHITE); } else { display.drawLine(117, 13, 123, 19, SSD1306_WHITE); display.drawLine(123, 13, 117, 19, SSD1306_WHITE); }
        if (btEnabled) { display.setCursor(117, 25); display.setTextSize(1); display.print("B"); } else { display.drawLine(117, 25, 123, 31, SSD1306_WHITE); display.drawLine(123, 25, 117, 31, SSD1306_WHITE); }
        if (phaseSensorEnabled) { if (phaseSensorFound) { display.drawCircle(120, 36, 3, SSD1306_WHITE); display.drawLine(120, 33, 120, 39, SSD1306_WHITE); display.drawLine(117, 36, 123, 36, SSD1306_WHITE); } else { display.drawLine(117, 33, 123, 39, SSD1306_WHITE); display.drawLine(123, 33, 117, 39, SSD1306_WHITE); } } else { display.drawRect(117, 33, 6, 6, SSD1306_WHITE); }
        if (screen == 0) { display.setTextSize(2); display.setCursor(0, 12); display.print(dispRpm); if (revLimitHit) { display.setTextSize(1); display.setCursor(70, 10); display.print("L"); } display.setTextSize(1); display.setCursor(72, 16); display.print(" RPM"); display.setTextSize(2); display.setCursor(0, 32); display.print(dispAdv, 1); display.setTextSize(1); display.println(" deg"); display.setCursor(0, 54); display.print(dispInside ? "IN " : "OUT"); display.setTextSize(1); display.setCursor(30, 54); display.print(profileNames[activeProfile]); if (stabBoostActive) { display.setCursor(100, 45); display.print("+S"); } if (bootMode) { display.setCursor(100, 54); display.print("BOOT"); } } else { drawGraph(); }
        display.display();
    }
}

void drawGraph() {
    int x0 = 20; int y0 = 12; int w = 105; int h = 46;
    display.drawLine(x0, y0, x0, y0 + h, SSD1306_WHITE); display.drawLine(x0, y0 + h, x0 + w, y0 + h, SSD1306_WHITE);
    display.setTextSize(1); display.setCursor(0, y0 - 2); display.print("35"); display.setCursor(0, y0 + h - 8); display.print("0");
    display.setCursor(x0, y0 + h + 2); display.print("1k"); display.setCursor(x0 + w - 22, y0 + h + 2); display.print("10k");
    volatile float* activeTable = adv_666MZ8;
    if (activeProfile == 1) activeTable = adv_750WolfMZ8; else if (activeProfile == 2) activeTable = adv_650MZ10; else if (activeProfile == 3) activeTable = adv_2T_MZ_1mm;
    int prevX = -1, prevY = -1;
    for (int i = 0; i < NUM_POINTS; i++) { float normX = (float)(rpmPoints[i] - 1000) / 9000.0f; int px = x0 + (int)(normX * w); float normY = activeTable[i] / 35.0f; int py = (y0 + h) - (int)(normY * h); if (prevX != -1) display.drawLine(prevX, prevY, px, py, SSD1306_WHITE); display.fillCircle(px, py, 1, SSD1306_WHITE); prevX = px; prevY = py; }
    if (dispRpm >= 1000 && dispRpm <= 10000) { float normX = (float)(dispRpm - 1000) / 9000.0f; int px = x0 + (int)(normX * w); float normY = dispAdv / 35.0f; int py = (y0 + h) - (int)(normY * h); display.drawCircle(px, py, 2, SSD1306_WHITE); }
    display.setCursor(x0 + w - 35, y0 + h + 2); display.print(profileNames[activeProfile]);
}

String buildPage() {
    String html = R"RAW(<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>DD/// Tune</title>
<style>
body{font-family:Arial;background:#111;color:#eee;margin:0;padding:10px}
h2{color:#4fc3f7;margin:6px 0}
.card{background:#1e1e1e;border-radius:8px;padding:12px;margin:8px 0}
canvas{background:#181818;border-radius:6px;display:block;margin:0 auto;width:100%;max-width:400px;height:200px}
input[type=number]{width:70px;padding:4px;background:#333;color:#fff;border:1px solid #555;border-radius:4px}
button{background:#4fc3f7;color:#000;border:none;padding:8px 16px;border-radius:4px;font-weight:bold;cursor:pointer;margin-top:8px;margin-right:8px}
button:hover{background:#29b6f6}
button.reset{background:#ff5722;color:#fff}
button.reset:hover{background:#f4511e}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:4px 0}
label{font-size:12px;color:#aaa}
select{background:#333;color:#fff;border:1px solid #555;border-radius:4px;padding:4px 8px;font-size:14px}
#status{color:#4caf50;font-size:12px;margin-left:8px}
#live{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;text-align:center;margin-top:6px}
#live .v{font-size:22px;color:#4fc3f7;font-weight:bold}
#live .k{font-size:11px;color:#888}
#stabBtn{padding:10px 20px;font-size:14px;border-radius:6px;border:none;font-weight:bold;cursor:pointer;transition:0.2s}
#stabBtn.on{background:#4caf50;color:#fff;box-shadow:0 0 10px #4caf50}
#stabBtn.off{background:#555;color:#ccc}
#camBtn{padding:10px 20px;font-size:14px;border-radius:6px;border:none;font-weight:bold;cursor:pointer;transition:0.2s}
#camBtn.on{background:#4caf50;color:#fff;box-shadow:0 0 10px #4caf50}
#camBtn.off{background:#555;color:#ccc}
.lim-btn{padding:4px 8px;border-radius:4px;font-size:16px;width:36px;height:36px;display:flex;justify-content:center;align-items:center;border:none;cursor:pointer}
.lim-btn.on{background:#4caf50;color:white;}
.lim-btn.off{background:#ff5722;color:white;}
.shutter-box { display: flex; justify-content: space-around; margin-top: 10px; }
.shutter { display: flex; flex-direction: column; align-items: center; }
.trapezoid { width: 100px; height: 40px; background: #4fc3f7; position: relative; display: flex; justify-content: center; align-items: center; font-weight: bold; color: #000; font-size: 14px; transition: 0.2s; }
.trapezoid::before { content: ''; position: absolute; top: 0; left: -10px; border-bottom: 40px solid #4fc3f7; border-left: 10px solid transparent; transition: 0.2s; }
.trapezoid::after { content: ''; position: absolute; top: 0; right: -10px; border-top: 40px solid #4fc3f7; border-right: 10px solid transparent; transition: 0.2s; }
.phase-badge { padding: 4px 12px; border-radius: 12px; font-weight: bold; font-size: 14px; display: inline-block; margin-top: 5px; box-shadow: 0 0 5px rgba(0,0,0,0.5); transition: 0.3s; }
.phase-on { background: #4caf50; color: #fff; box-shadow: 0 0 10px #4caf50; }
.phase-off { background: #555; color: #aaa; }
</style></head><body>
<h2>&#9889; DD/// Tune</h2>
<div class="card">
  <div id="live">
    <div><div class="v" id="vRpm">0</div><div class="k">RPM</div></div>
    <div><div class="v" id="vAdv">0.0</div><div class="k">Advance &deg;</div></div>
    <div><div class="v" id="vHall">--</div><div class="k">Hall</div></div>
    <div><div class="v" id="vPhase" style="font-size:14px; padding-top:6px;"><span id="phaseBadge" class="phase-badge phase-off">NO</span></div><div class="k">Cam</div></div>
  </div>
</div>
<div class="card">
  <h3>Диагностика шторок (факт / эталон)</h3>
  <div class="shutter-box">
    <div class="shutter">
      <div class="trapezoid" id="trap1" style="width: 100px; background:#4fc3f7; border-color:#4fc3f7;">--</div>
      <div style="font-size:12px; margin-top:4px;">Шторка 1: <span id="d1">0</span>&deg;</div>
    </div>
    <div class="shutter">
      <div class="trapezoid" id="trap2" style="width: 100px; background:#ff5722; border-color:#ff5722;">--</div>
      <div style="font-size:12px; margin-top:4px;">Шторка 2: <span id="d2">0</span>&deg;</div>
    </div>
  </div>
</div>
<div class="card">
  <div class="row" style="justify-content:space-between;margin-bottom:8px;">
    <h3 style="margin:0;">Ignition Map</h3>
    <select id="profSelect" onchange="changeProfile()">
      <option value="0">666MZ8</option>
      <option value="1">750WolfMZ8</option>
      <option value="2">650MZ10</option>
      <option value="3">2T_MZ_1mm</option>
    </select>
  </div>
  <canvas id="myChart" width="400" height="200"></canvas>
</div>
<div class="card">
  <h3>Advance angles (deg BTDC, MAX 40)</h3>
  <div id="inputs" class="row"></div>
  <div class="row" style="margin-top:8px; border-top:1px solid #333; padding-top:8px;">
    <label style="font-size:14px; color:#fff;">Rev Limit (RPM):</label>
    <input type="number" id="revInput" step="100" min="1000" max="12000" value="10000" style="width:90px;">
    <button id="revBtn" class="lim-btn on" onclick="toggleLimit()">&#10003;</button>
    <span id="status" style="margin-left:auto;"></span>
  </div>
  <div class="row" style="margin-top:8px; border-top:1px solid #333; padding-top:8px;">
    <label style="font-size:14px; color:#fff;">Shutter width (deg):</label>
    <input type="number" id="shutInput" step="0.5" min="10" max="180" value="72" style="width:90px;">
    <button onclick="saveShutter()">Set</button>
    <span id="shutStatus" style="font-size:12px; color:#ff9800; margin-left:8px;"></span>
  </div>
  <div class="row" style="margin-top:16px;">
    <button onclick="save()">Save to ECU</button>
    <button class="reset" onclick="resetDefaults()">Reset Current</button>
  </div>
</div>
<div class="card">
  <h3>Дополнительные функции</h3>
  <div class="row">
    <button id="stabBtn" class="off" onclick="toggleStab()">Stab RPM: OFF</button>
    <button id="camBtn" class="off" onclick="toggleCam()">CAM Sensor: OFF</button>
  </div>
</div>
<div class="card">
  <h3>Firmware</h3>
  <a href="/update" style="display:block; width:100%; text-align:center; text-decoration:none; background:#e91e63; color:#fff; padding:12px 0; border-radius:6px; font-size:16px; font-weight:bold; margin-top:10px; box-shadow: 0 4px 6px rgba(0,0,0,0.3);">
    &#128260; Update Firmware (OTA)
  </a>
</div>
<script>
const rpmPts = [1000,1500,2000,2500,3000,3500,4000,4500,5000,5500,6000,6500,7000,7500,8000,8500,9000,9500,10000];
let tables = [
  [2.0,6.0,10.0,15.0,20.0,24.0,28.0,28.0,28.0,25.0,22.0,21.0,20.0,20.0,20.0,20.0,20.0,20.0,20.0],
  [1.0,4.5,8.0,12.0,16.0,19.0,22.0,22.0,22.0,22.0,18.0,18.0,18.0,18.0,18.0,18.0,18.0,18.0,18.0],
  [2.0,7.0,12.0,17.5,23.0,27.5,32.0,32.0,32.0,30.0,28.0,26.5,25.0,25.0,25.0,25.0,25.0,25.0,25.0],
  [2.0,5.0,8.0,10.0,12.0,13.5,15.0,16.5,18.0,18.0,18.0,17.0,16.0,15.0,14.0,14.0,14.0,14.0,14.0]
];
let currentTable=0,currentRpm=0,currentAdv=0,lastRpm=0;
let stabEnabled=false,limEnabled=true,camEnabled=false,shutterDeg=72;
function buildInputs(){
  const c=document.getElementById('inputs');c.innerHTML='';
  const arr=tables[currentTable];
  rpmPts.forEach((r,i)=>{
    const d=document.createElement('div');d.className='row';d.style.width='45%';
    d.innerHTML='<label style="width:40px;">'+r+'</label><input type="number" id="a'+i+'" step="0.5" max="40" value="'+arr[i]+'">';
    c.appendChild(d);
  });
  rpmPts.forEach((_,i)=>{
    document.getElementById('a'+i).addEventListener('input',e=>{
      let v=parseFloat(e.target.value)||0;if(v>40){v=40;e.target.value=40;}
      tables[currentTable][i]=v;drawChart();
    });
  });
}
function load(){
  fetch('/api/config').then(r=>r.json()).then(j=>{
    currentTable=j.active;document.getElementById('profSelect').value=currentTable;
    for(let i=0;i<4;i++)tables[i]=j.tables[i].adv;
    stabEnabled=j.stabRpm;limEnabled=j.revEn;camEnabled=j.camEn;shutterDeg=j.shutDeg??72;
    document.getElementById('revInput').value=j.revVal;
    document.getElementById('shutInput').value=shutterDeg;
    updateStabBtn();updateLimBtn();updateCamBtn();buildInputs();drawChart();
  }).catch(e=>console.log("Err",e));
}
function changeProfile(){
  currentTable=parseInt(document.getElementById('profSelect').value);
  buildInputs();drawChart();
  fetch('/api/profile',{method:'POST',body:'prof='+currentTable});
}
function save(){
  let vals=[];
  rpmPts.forEach((_,i)=>{let v=parseFloat(document.getElementById('a'+i).value)||0;if(v>40)v=40;tables[currentTable][i]=v;vals.push(v);});
  let rv=parseInt(document.getElementById('revInput').value)||10000;
  if(rv<1000)rv=1000;if(rv>12000)rv=12000;document.getElementById('revInput').value=rv;
  fetch('/api/config',{method:'POST',body:'prof='+currentTable+'&adv='+vals.join(',')})
    .then(r=>r.json()).then(()=>fetch('/api/limit',{method:'POST',body:'val='+rv+'&en='+limEnabled}))
    .then(()=>{document.getElementById('status').textContent='\u2713 Сохранено';setTimeout(()=>document.getElementById('status').textContent='',1500);});
}
function saveShutter(){
  if(currentRpm>0){document.getElementById('shutStatus').textContent='\u26A0 Остановите двигатель!';setTimeout(()=>document.getElementById('shutStatus').textContent='',2500);return;}
  let v=parseFloat(document.getElementById('shutInput').value)||72;
  if(v<10)v=10;if(v>180)v=180;document.getElementById('shutInput').value=v;
  fetch('/api/shutter',{method:'POST',body:String(v)}).then(r=>{if(r.status===409)throw new Error('двигатель работает');return r.json();})
    .then(()=>{shutterDeg=v;document.getElementById('shutStatus').textContent='\u2713 Shutter '+v+'\u00B0';setTimeout(()=>document.getElementById('shutStatus').textContent='',1500);})
    .catch(e=>{document.getElementById('shutStatus').textContent='\u26A0 '+e.message;setTimeout(()=>document.getElementById('shutStatus').textContent    .catch(e=>{document.getElementById('shutStatus').textContent='\u26A0 '+e.message;setTimeout(()=>document.getElementById('shutStatus').textContent='',2500);});
}
function toggleLimit(){limEnabled=!limEnabled;updateLimBtn();let rv=parseInt(document.getElementById('revInput').value)||10000;fetch('/api/limit',{method:'POST',body:'val='+rv+'&en='+limEnabled});}
function updateLimBtn(){const b=document.getElementById('revBtn');if(limEnabled){b.className='lim-btn on';b.innerHTML='&#10003;';}else{b.className='lim-btn off';b.innerHTML='&#10007;';}}
function resetDefaults(){
  if(!confirm("Сбросить текущий профиль?"))return;
  fetch('/api/reset',{method:'POST',body:'prof='+currentTable}).then(r=>r.json()).then(()=>{
    fetch('/api/config').then(res=>res.json()).then(j=>{tables[currentTable]=j.tables[currentTable].adv;buildInputs();drawChart();
      document.getElementById('status').textContent='\u21BB Сброшено';setTimeout(()=>document.getElementById('status').textContent='',1500);});
  });
}
function toggleStab(){stabEnabled=!stabEnabled;updateStabBtn();fetch('/api/stab',{method:'POST',body:stabEnabled?'true':'false'});}
function updateStabBtn(){const b=document.getElementById('stabBtn');if(stabEnabled){b.className='on';b.textContent='Stab RPM: ON';}else{b.className='off';b.textContent='Stab RPM: OFF';}}
function toggleCam(){camEnabled=!camEnabled;updateCamBtn();fetch('/api/cam',{method:'POST',body:camEnabled?'true':'false'});}
function updateCamBtn(){const b=document.getElementById('camBtn');if(camEnabled){b.className='on';b.textContent='CAM Sensor: ON';}else{b.className='off';b.textContent='CAM Sensor: OFF';}}
function drawChart(){
  const canvas=document.getElementById('myChart');const ctx=canvas.getContext('2d');
  const w=canvas.width,h=canvas.height,padding=30;const arr=tables[currentTable];
  ctx.clearRect(0,0,w,h);ctx.beginPath();ctx.strokeStyle='#444';ctx.moveTo(padding,padding);ctx.lineTo(padding,h-padding);ctx.lineTo(w-padding,h-padding);ctx.stroke();
  ctx.fillStyle='#aaa';ctx.font='10px Arial';
  ctx.fillText('40',5,padding+5);ctx.fillText('0',15,h-padding+5);
  ctx.fillText('1000',padding,h-10);ctx.fillText('10000',w-padding-25,h-10);
  ctx.strokeStyle='#4fc3f7';ctx.lineWidth=2;ctx.beginPath();
  for(let i=0;i<rpmPts.length;i++){let px=padding+(rpmPts[i]-1000)/9000*(w-padding*2);let py=(h-padding)-(arr[i]/40)*(h-padding*2);if(i===0)ctx.moveTo(px,py);else ctx.lineTo(px,py);}
  ctx.stroke();ctx.fillStyle='#4fc3f7';
  for(let i=0;i<rpmPts.length;i++){let px=padding+(rpmPts[i]-1000)/9000*(w-padding*2);let py=(h-padding)-(arr[i]/40)*(h-padding*2);ctx.beginPath();ctx.arc(px,py,2,0,2*Math.PI);ctx.fill();}
  if(currentRpm>=1000&&currentRpm<=10000){let px=padding+(currentRpm-1000)/9000*(w-padding*2);let py=(h-padding)-(currentAdv/40)*(h-padding*2);ctx.fillStyle='#ff5722';ctx.beginPath();ctx.arc(px,py,5,0,2*Math.PI);ctx.fill();}
}
function pollLive(){
  fetch('/api/live').then(r=>r.json()).then(j=>{
    currentRpm=j.rpm;currentAdv=j.adv;
    document.getElementById('vRpm').textContent=j.rpm;
    document.getElementById('vAdv').textContent=(j.adv??0).toFixed(1);
    document.getElementById('vHall').textContent=j.inside?'IN':'OUT';
    const pb=document.getElementById('phaseBadge');
    if(j.phase){pb.textContent='YES';pb.className='phase-badge phase-on';}
    else{pb.textContent='NO';pb.className='phase-badge phase-off';}
    if(j.d1!==undefined&&j.d2!==undefined){
      document.getElementById('d1').textContent=j.d1.toFixed(1);
      document.getElementById('d2').textContent=j.d2.toFixed(1);
      let denom=shutterDeg||72;let w1=Math.min(100,(j.d1/denom)*100);let w2=Math.min(100,(j.d2/denom)*100);
      const t1=document.getElementById('trap1');const t2=document.getElementById('trap2');
      t1.style.width=w1+'px';t2.style.width=w2+'px';
      t1.style.background=Math.abs(j.d1-shutterDeg)>2?'#ff5722':'#4fc3f7';
      t2.style.background=Math.abs(j.d2-shutterDeg)>2?'#ff5722':'#4fc3f7';
      t1.style.borderColor=t1.style.background;t2.style.borderColor=t2.style.background;
    }
    if(j.prof!==currentTable){currentTable=j.prof;document.getElementById('profSelect').value=currentTable;buildInputs();drawChart();}
    if(Math.abs(currentRpm-lastRpm)>10){lastRpm=currentRpm;drawChart();}
  }).catch(()=>{});
}
buildInputs();setInterval(pollLive,250);load();
</script></body></html>)RAW";
    return html;
}
