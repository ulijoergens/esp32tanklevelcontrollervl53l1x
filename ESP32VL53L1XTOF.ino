/*
*******************************************************************************

  Purpose: Example of using the Arduino MqttClient with Esp8266WiFiClient.
  Project URL: https://github.com/monstrenyatko/ArduinoMqtt

*******************************************************************************
  Copyright Oleg Kovalenko 2017.

  Distributed under the MIT License.
  (See accompanying file LICENSE or copy at http://opensource.org/licenses/MIT)
*******************************************************************************
*/

#include <skeleton.h>
#include <WebUI.h>
#include <WebUI_i2c.hpp>
#include "VL53L1X.h"
#include <algorithm>
//#include "Adafruit_VL53L1X.h"

#define LOG_SIZE_MAX 128
#define BUF_MAX 512
#define BUF_SIZE_PUB 256
#define BUF_SIZE_RCV 256
#define MICRODELAY 10
#define OFF HIGH
#define ON LOW
#define GPIO_MAX 4
#define IRQ_PIN 18

//Adafruit_VL53L1X lox = Adafruit_VL53L1X();
VL53L1X lox; // = Adafruit_VL53L1X();


const int trigPin = 27; // Triger pin of the HC-SR04
const int echoPin = 26; // Echo pin of the HC-SR04
long duration;
float distance;
float lastdist;
int readerror = 0;
int i2cstatus = 0;
int initstatus = 0;
int sensorstatus = 0;
int rangingstatus = 0;
uint32_t lastDataPoint; 
float suspendThreshold = 500;
float resumeThreshold = 700;
int automaticMode = 0;
int switchStatus = LOW;
int dataerror = 0;
float vol = 0;
float low_wm = 130;
float high_wm = 10;
float volume = 3200;

static WebUI_i2c i2c;
static bool mqttTriggerActive = false;
static bool tofTriggerActive = false;
static String triggerDevName = "tanklevel2";
static String subscribedTriggerTopic = "";   // trigger topic currently subscribed
static volatile bool triggerSubscribePending = false;  // set by the web handler, done in loop()

// MQTT trigger mode: without valid level data for this long, automatic mode
// stops trusting the last volume and switches the pump off (dry-run guard).
#define TRIGGER_DATA_TIMEOUT_MS (5UL * 60UL * 1000UL)
static bool triggerDataStale = false;

static WebUI webui;
static uint16_t channel2gpio[GPIO_MAX] = {33, 25, 26, 27};

// ============== Distance sampling (TOF mode) ==================================
// The sensor ranges continuously with the timing the firmware used for years
// (500 ms measurement, one per second); loop() polls it at most 4 times a
// second, so the I2C bus (long cables to the tank) carries little traffic.
// Only RangeValid measurements are used. The level is the interquartile mean
// of the last TOF_WINDOW valid samples, which ignores spikes (reflections,
// waves) and follows real level changes within about 10 s.
#define TOF_TIMING_BUDGET_US 500000UL // measurement time
#define TOF_PERIOD_MS        1000     // one measurement per second
#define TOF_POLL_MS          250      // how often loop() asks the sensor for a result
#define TOF_IO_TIMEOUT_MS    2000
#define TOF_WINDOW           15       // samples in the average (15 s)
#define TOF_MIN_SAMPLES      3        // samples before the average is used
#define TOF_MAX_CM           400.0f   // long distance mode range
#define TOF_STALL_MS         5000UL   // no measurement at all: restart the sensor
#define TOF_RETRY_MS         30000UL  // further restarts while it stays silent
#define TOF_STALE_MS         30000UL  // no valid sample: level unknown
#define TOF_RESTART_MS       120000UL // no valid sample: restart (only if it worked before)

static float tofWindow[TOF_WINDOW];
static uint8_t tofCount = 0;
static uint8_t tofHead = 0;
static uint32_t lastValidSampleAt = 0;   // 0: no valid sample since boot
static uint32_t lastMeasurementAt = 0;   // last measurement read, valid or not
static uint32_t lastPollAt = 0;
static uint32_t lastReinitAt = 0;
static uint16_t sensorRestarts = 0;      // consecutive restarts without a measurement
static volatile bool tofAverageValid = false;
static volatile bool tofDataLost = false;     // no valid level for TOF_STALE_MS: pump off in automatic mode
static int xshutPin = -1;                // GPIO wired to the sensor's XSHUT, -1: not connected (setting)

// GPIOs that may drive XSHUT: outputs not used for relays, I2C, UART or flash.
static bool isValidXshutPin(int pin) {
  if (pin < 0 || pin > 33) return false;                 // 34-39 are input only
  if (pin == SDA || pin == SCL || pin == 1 || pin == 3) return false;
  if (pin >= 6 && pin <= 11) return false;               // SPI flash
  for (int i = 0; i < GPIO_MAX; i++) if (channel2gpio[i] == pin) return false;
  return true;
}

// Hardware reset of the sensor through XSHUT: low powers it down, releasing
// the pin lets the board's pull-up start it again (XSHUT is not driven high:
// on many boards it is pulled up to the sensor's 2.8 V supply).
static bool xshutPowerCycle() {
  if (!isValidXshutPin(xshutPin)) return false;
  pinMode(xshutPin, OUTPUT);
  digitalWrite(xshutPin, LOW);
  delay(20);
  pinMode(xshutPin, INPUT);
  delay(10);                                             // boot takes 1.2 ms
  return true;
}

#ifdef TOF_STALL_TEST
static int tofInitFailures = 0;   // test builds: let the next n inits fail
#endif

bool startSensor() {
#ifdef TOF_STALL_TEST
  if (tofInitFailures > 0) { tofInitFailures--; return false; }
#endif
  lox.setTimeout(TOF_IO_TIMEOUT_MS);
  if (!lox.init()) return false;
  lox.setDistanceMode(VL53L1X::Long);
  lox.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  lox.startContinuous(TOF_PERIOD_MS);
  return true;
}

// A sensor reset in the middle of a transfer can keep SDA low and block the
// bus for good. Clock it out (up to 9 SCL pulses), send a STOP, restart Wire.
// Returns true if SDA was stuck low.
static bool i2cBusRecovery() {
  Wire.end();
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(10);
  bool stuck = digitalRead(SDA) == LOW;
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
  }
  pinMode(SDA, OUTPUT_OPEN_DRAIN);   // STOP: SDA rises while SCL is high
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(SDA, HIGH);
  delayMicroseconds(10);
  i2cstatus = Wire.begin();
  return stuck;
}

static void restartSensor(uint32_t now, const char *reason) {
  bool stuck = i2cBusRecovery();
  bool cycled = xshutPowerCycle();
  initstatus = startSensor();
  lastReinitAt = now;
  sensorRestarts++;
  char msg[120];
  snprintf(msg, sizeof(msg), "%s: sensor restart %u%s %s%s.", reason, sensorRestarts,
           cycled ? " (XSHUT)" : "", initstatus ? "ok" : "failed", stuck ? ", SDA was stuck low" : "");
  log_e("%s", msg);
  webui.addLog(msg);
  WebUI::setLastErrorMsg(msg);
}

// Volume from distance, with the current form settings; 0..volume.
float tankVolume(float dist) {
  float span = low_wm - high_wm;
  if (span <= 0) return 0;
  return constrain((low_wm - dist) * volume / span, 0.0f, volume);
}

void resetDistanceWindow() {
  tofCount = 0;
  tofHead = 0;
  tofAverageValid = false;
}

// Interquartile mean: sort, drop the lowest and highest quarter, average the rest.
static float windowAverage() {
  float sorted[TOF_WINDOW];
  memcpy(sorted, tofWindow, tofCount * sizeof(float));
  std::sort(sorted, sorted + tofCount);
  uint8_t cut = tofCount / 4;
  float sum = 0;
  for (uint8_t i = cut; i < tofCount - cut; i++) sum += sorted[i];
  return sum / (tofCount - 2 * cut);
}

static void addDistanceSample(float cm) {
  tofWindow[tofHead] = cm;
  tofHead = (tofHead + 1) % TOF_WINDOW;
  if (tofCount < TOF_WINDOW) tofCount++;
  if (tofCount >= TOF_MIN_SAMPLES) {
    distance = roundf(windowAverage() * 10) / 10;
    vol = tankVolume(distance);
    tofAverageValid = true;
    if (tofDataLost) {
      tofDataLost = false;
      webui.addLog("Valid distance again.");
    }
    lastDataPoint = millis();
  }
}

static void checkSensorTimeouts(uint32_t now) {
  // No measurement at all (stalled or not initialised): restart the sensor
  // after 5 s, then every 30 s while it stays silent.
  uint32_t silentSince = lastMeasurementAt > lastReinitAt ? lastMeasurementAt : lastReinitAt;
  if (now - silentSince > (sensorRestarts == 0 ? TOF_STALL_MS : TOF_RETRY_MS)) {
    restartSensor(now, initstatus ? "No measurement for 5 s" : "Sensor not initialised");
  }
  // No valid measurement since TOF mode started or since the last valid one.
  uint32_t validSince = lastValidSampleAt ? lastValidSampleAt : lastReinitAt;
  if (!tofDataLost && now - validSince > TOF_STALE_MS) {
    tofDataLost = true;
    resetDistanceWindow();   // do not mix old samples with new ones later
    log_e("No valid distance for %lu s, level no longer trusted.", TOF_STALE_MS / 1000);
    webui.addLog("No valid distance for 30 s, level unknown.");
  }
  if (lastValidSampleAt && now - lastValidSampleAt > TOF_RESTART_MS) {
    WebUI::setLastErrorMsg("No valid distance for 2 min, reset esp32.");
    log_e("Restarting: no valid distance for %lu s.", TOF_RESTART_MS / 1000);
    ESP.restart();
  }
}

// Called from loop(): collects every measurement while TOF mode is active.
void sampleDistance() {
  static bool wasActive = false;
  uint32_t now = millis();
  if (!tofTriggerActive) {
    wasActive = false;
    return;
  }
  if (!wasActive) {   // TOF mode just started: do not average in old or MQTT values
    wasActive = true;
    resetDistanceWindow();
    lastValidSampleAt = 0;
    lastMeasurementAt = 0;
    sensorRestarts = 0;
    tofDataLost = false;
    lastReinitAt = now;
  }
  if (now - lastPollAt < TOF_POLL_MS) return;
  lastPollAt = now;

  if (initstatus && lox.dataReady()) {
    lox.read(false);
    sensorstatus = lox.last_status;   // I2C status, 0 = OK
    rangingstatus = lox.ranging_data.range_status;
    float cm = lox.ranging_data.range_mm / 10.0f;
    if (sensorstatus == 0) {
      lastMeasurementAt = now;
      sensorRestarts = 0;
    }
    if (sensorstatus == 0 && rangingstatus == VL53L1X::RangeValid && cm > 0 && cm <= TOF_MAX_CM) {
      lastdist = cm;
      readerror = 0;
      lastValidSampleAt = now;
      addDistanceSample(cm);
    } else {
      readerror++;
      log_d("Measurement rejected: range status %s, %.1f cm, i2c %d", lox.rangeStatusToString(lox.ranging_data.range_status), cm, sensorstatus);
    }
  }
  checkSensorTimeouts(now);
}

#ifdef TOF_STALL_TEST
// Test builds only: GET /tofstall stops ranging, as a stalled sensor would.
void handleTofStall(AsyncWebServerRequest *request) {
  lox.stopContinuous();
  request->send(200, "text/plain", "ranging stopped");
}
// GET /tofxshuttest: is the sensor gone while XSHUT is low and back after release?
void handleTofXshutTest(AsyncWebServerRequest *request) {
  if (!isValidXshutPin(xshutPin)) { request->send(200, "text/plain", "no XSHUT pin set"); return; }
  pinMode(xshutPin, OUTPUT);
  digitalWrite(xshutPin, LOW);
  delay(20);
  Wire.beginTransmission(0x29);
  int low = Wire.endTransmission();
  pinMode(xshutPin, INPUT);
  delay(10);
  Wire.beginTransmission(0x29);
  int released = Wire.endTransmission();
  lastReinitAt = millis();
  initstatus = startSensor();   // it lost its configuration
  request->send(200, "text/plain", "0x29 with XSHUT low: " + String(low) + ", released: " + String(released) + " (0 = ACK), init " + String(initstatus));
}
// GET /tofinitfail?n=3: stop ranging and let the next n inits fail.
void handleTofInitFail(AsyncWebServerRequest *request) {
  tofInitFailures = request->hasArg("n") ? request->arg("n").toInt() : 3;
  lox.stopContinuous();
  request->send(200, "text/plain", "init failures armed");
}
#endif


#define HW_UART_SPEED                 115200L
#define BUFFER_SIZE 46000

static char MQTT_TOPIC_SWITCH[64]; // = "actors/" MQTT_ID "/switch";
static char MQTT_TOPIC_STATUS[64]; // = "actors/" MQTT_ID "/status";
static char MQTT_LEVEL_STATUS[64]; // = "actors/" MQTT_ID "/status";
//static char MQTT_TOPIC_CONFIG_REQ[] = "actors/config/request";
//static char MQTT_TOPIC_CONFIG_RESP[] = "actors/config/response";
static char MQTT_TOPIC_TRIGGER[64];
static char MQTT_TOPIC_AUTOMATICMODE[64];
// DynamicJsonBuffer jsonBuffer(BUFFER_SIZE);
// static char buf[BUF_MAX] = "ESP2866 channel ";

volatile unsigned long timeSpent = 1;
unsigned long prevMillis = 0;

static uint16_t channel_timer[GPIO_MAX];
static uint16_t channel_status[GPIO_MAX];
//static long channel2gpio[GPIO_MAX] = {4, 16, 17, 5, 18, 19, 21, 22, 15, 23, 14, 27, 26, 25, 33, 32};
//static uint16_t channel2gpio[GPIO_MAX] = {25, 32, 19, 27}; // old: {5, 18, 19, 21};
const char* tbuf = "tick...";
static MqttClient::Message message;
static MqttClient::Message pubMessage;
static JsonDocument jsonBufferTriggerMessage;
static char triggerMessagePayload[BUF_SIZE_RCV];

const byte interruptPin = 0;
volatile int interruptCounter = 0;
int numberOfInterrupts = 0;

//static void onTimerCB() {
//}


// ============== Setup all objects ============================================
void setup() {
  // Setup hardware serial for logging
  Serial.begin(HW_UART_SPEED);
  // Relays to their off level first, before anything else runs. Off is what
  // switchPump(LOW) sets: channels 0/1 LOW, channels 2/3 HIGH (inverted). The
  // level is latched before the pin becomes an output, so no relay pulses on.
  // (The old start-up test drove every pin HIGH and then LOW, which left
  // channels 2/3 at their on level until the end of setup.)
  for (int i = 0; i < GPIO_MAX; i++) {
    int off = (i < 2) ? LOW : HIGH;
    gpio_set_level((gpio_num_t) channel2gpio[i], off);
    pinMode(channel2gpio[i], OUTPUT);
    digitalWrite(channel2gpio[i], off);
    channel_status[i] = off;
  }

  while (!Serial);
  webui.setSaveConfigJsonCB(saveConfigJsonCB);
  webui.setLoadConfigJsonCB(loadConfigJsonCB);
  webui.setGPIOmapping(channel2gpio, GPIO_MAX);
  webui.setup();
  if( true || tofTriggerActive ) {
    log_i("Initialise i2c.");
    i2cstatus = i2c.init();
    log_i("I2C status %d.",i2cstatus);
    if( !i2cstatus ){
      log_e("Error starting i2c. %d",Wire.available());
      webui.addLog("Error starting i2c.");
    };

    i2c.scan();
    /*
    if( !Wire.setClock(400000) ) { // use 400 kHz I2C
      log_e("Error setting i2c clock to 400000");
    }
  */
    log_i("i2c initialised, boot VL53L1X");
    // the ESP32 may have restarted while the sensor kept running: reset it too
    if (xshutPowerCycle()) log_i("VL53L1X reset through XSHUT (GPIO %d).", xshutPin);
    initstatus = startSensor();
    if (!initstatus) {
      log_e("Failed to boot VL53L1X");
      webui.addLog("Failed to boot VL53L1X");
    } else {
      log_i("VL53L1X boot successful.");
    }
  } else   {
    log_i("i2c sensor not activated.");
  }
  // Setup WiFi network
//  webui.setup();
  webui.setTitle("Tank level pump control");
  sprintf(MQTT_TOPIC_SWITCH, "actors/%s-0/switch", webui.getMqttid());
  sprintf(MQTT_TOPIC_STATUS, "actors/%s-0/status", webui.getMqttid());
  sprintf(MQTT_TOPIC_AUTOMATICMODE, "actors/%s-0/automatic", webui.getMqttid());
  sprintf(MQTT_LEVEL_STATUS, "actors/%s-2/status", webui.getMqttid());
  sprintf(MQTT_TOPIC_TRIGGER, "actors/%s-0/status", triggerDevName.c_str());

  /* */
  vTaskDelay(1000);
//  webui.setTimerCB(&onTimerCB);

  webui.setSubscribeCB(mySubscribeCallback);
  webui.setPublishCB(publishData);
  webui.on("/", handleRoot );
  webui.on("/getPumpData", handleGetData);
  webui.on("/thresholdConfig", handleThresholdForm);
  webui.on("/setThreshold", handleSetThreshold);
  webui.on("/setAutoMode", setAutoMode);
  webui.on("/switchPump", handlerSwitchPump);
#ifdef TOF_STALL_TEST
  webui.on("/tofstall", handleTofStall);
  webui.on("/tofinitfail", handleTofInitFail);
  webui.on("/tofxshuttest", handleTofXshutTest);
#endif
  webui.addMenuItem("Pump", "/");
  webui.addMenuItem("Thresholds", "/thresholdConfig");
  switchPump(switchStatus);
  log_i("Setup completed, starting loop.");
}

// ============== Main loop ====================================================
void loop() {
  webui.loop();
  sampleDistance();
  // The MQTT subscribe blocks until the broker answers, which must not happen
  // in the async web server task (task watchdog reset), so it is done here.
  if (triggerSubscribePending) {
    triggerSubscribePending = false;
    subscribeMQTTtrigger();
  }
}

void publishData( void * pvParameters ) {
  char pubbuf[256] = "";
  log_d("publishData...");
//Serial.println("publishDataCB");
  // TOF samples are collected in loop() (sampleDistance())
  if (mqttTriggerActive && !tofTriggerActive) {
    // lastDataPoint is only updated by valid trigger messages, so this also
    // covers a sensor device that keeps reporting errors
    bool stale = (millis() - lastDataPoint) > TRIGGER_DATA_TIMEOUT_MS;
    if (stale && !triggerDataStale) {
      log_e("No valid level data from %s for %lu s.", triggerDevName.c_str(), TRIGGER_DATA_TIMEOUT_MS / 1000);
      webui.addLog("No valid level data from " + triggerDevName + " for 5 min.");
      if (automaticMode && switchStatus == HIGH) {
        webui.addLog("Automatic mode: pump switched off, level unknown.");
        switchPump(LOW);
      }
    } else if (!stale && triggerDataStale) {
      webui.addLog("Level data from " + triggerDevName + " received again.");
    }
    triggerDataStale = stale;
  }
  // TOF mode: act only on a valid, current average. While it builds up
  // (2 s after boot or mode change) the pump is left as it is; after 30 s
  // without valid data it is switched off rather than run on an unknown level.
  if (tofTriggerActive && tofDataLost && automaticMode && switchStatus == HIGH) {
    log_e("Automatic mode: no valid distance, pump switched off.");
    webui.addLog("Automatic mode: no valid distance, pump switched off.");
    switchPump(LOW);
  }

  if ( automaticMode && !dataerror && !triggerDataStale && (!tofTriggerActive || tofAverageValid)) {
    if ( vol < suspendThreshold ) {
      if(switchStatus==HIGH) {
        log_d("Low level, switch pump off.");
        switchPump(LOW);
      } else {
        log_d("Low level, switch status already LOW.");
      }
    }
    if ( vol > resumeThreshold ) {
      if(switchStatus==LOW) {
        log_d("Water level sufficient (%.2f > %.1f), switch pump on.",vol,resumeThreshold);
        switchPump(HIGH);
      } else {
        log_d("Water level sufficient, switch status already HIGH.");
      }
    }
  }
  // an invalid TOF average is reported as a read error, so MQTT consumers skip it
  int pubreaderror = (tofTriggerActive && !tofAverageValid && readerror == 0) ? 1 : readerror;
  sprintf( pubbuf, "{'pump':'%s','rawlevel':%.1f,'level':%.1f,'vol':%.1f,'automatic':'%s','readerror': %d, 'rangingstatus': %d, 'rangingstatustxt': '%s', 'sensorstatus': %d, 'initstatus': %d}", 
  (switchStatus?"ON":"OFF"), lastdist, distance, vol, (automaticMode ? "ON" : "OFF"),pubreaderror, rangingstatus, lox.rangeStatusToString(lox.ranging_data.range_status), sensorstatus, initstatus );
  // sprintf( pubbuf, "{'pump':%s,'rawlevel':%.2f,'level':%.1f,'vol':%.1f}", (gpio_status[0] && gpio_status[2]) ? "ON" : "OFF", lastdist, distance, vol );
  // LOG_PRINTFLN("Publish %s to %s", pubbuf, MQTT_TOPIC_STATUS);
 // MqttClient::Message message;
  pubMessage.qos = MqttClient::QOS0;
  pubMessage.retained = false;
  pubMessage.dup = false;
  pubMessage.payload = (void*) pubbuf;
  pubMessage.payloadLen = strlen(pubbuf) + 1;
  webui.publish(MQTT_TOPIC_STATUS, pubMessage);
 // Serial.printf("Published %s to %s\n", pubbuf, MQTT_TOPIC_STATUS);
  
}

void switchPump( int val ) {
  for( int i = 0; i < 4; i++) {
    pinMode(channel2gpio[i], OUTPUT);
  }
  log_i("switch %d to %d.", channel2gpio[0], (val > 0 ? HIGH : LOW));
  digitalWrite(channel2gpio[0], (val > 0 ? HIGH : LOW));
  log_i("switch %d to %d.", channel2gpio[1], (val > 0 ? HIGH : LOW));
  digitalWrite(channel2gpio[1], (val > 0 ? HIGH : LOW));
  log_i("switch %d to %d.", channel2gpio[2], (val > 0 ? LOW : HIGH));
  digitalWrite(channel2gpio[2], (val > 0 ? LOW : HIGH));
  log_i("switch %d to %d.", channel2gpio[3], (val > 0 ? LOW : HIGH));
  digitalWrite(channel2gpio[3], (val > 0 ? LOW : HIGH));
  channel_status[0] = (val > 0 ? HIGH : LOW);
  channel_status[1] = (val > 0 ? HIGH : LOW);
  channel_status[2] = (val > 0 ? LOW : HIGH);
  channel_status[3] = (val > 0 ? LOW : HIGH);
  channel_timer[0] = 0;
  channel_timer[1] = 0;
  channel_timer[2] = 0;
  channel_timer[3] = 0;
  switchStatus = val;
  webui.addLog("Switching pump " + (String) (val?"ON":"OFF"));
}

// ============== Subscription callbacks ========================================
void mySubscribeCallback() {
  log_d("My SubscribeCallback called.");

  log_i("Subscribe to %s", MQTT_TOPIC_AUTOMATICMODE);
  MqttClient::Error::type err = webui.subscribe( MQTT_TOPIC_AUTOMATICMODE, MqttClient::QOS0, processAutomaticModeMessage );
  if (err != MqttClient::Error::SUCCESS) {
    log_e("Subscribe error: %d", err);
    webui.addLog("Subscribing to AUTOMATIC_MODE topic failed.");
  } else {
    log_i("Subscribtion to %s successful.", MQTT_TOPIC_AUTOMATICMODE);
    webui.addLog("Subscribing to AUTOMATIC_MODE topic successful.");
  }

  log_i("Subscribe to %s", MQTT_TOPIC_SWITCH);
   err = webui.subscribe( MQTT_TOPIC_SWITCH, MqttClient::QOS0, processOpenhabMessage);
  if (err != MqttClient::Error::SUCCESS) {
    log_e("Subscribe error: %d", err);
    webui.addLog("Subscribing to SWITCH topic failed.");
  } else {
    log_i("Subscribtion to %s successful.", MQTT_TOPIC_SWITCH);
    webui.addLog("Subscribing to SWITCH topic successful.");
  }
  subscribeMQTTtrigger();
}

// Brings the trigger subscription in line with the settings: drops the old
// topic when the trigger device changed or MQTT mode was left, and (re)subscribes
// the current one, also after a reconnect (clean session). Blocks: call it from
// loop() or the subscribe callback, never from an async web handler.
void subscribeMQTTtrigger() {
  if (subscribedTriggerTopic.length() && (!mqttTriggerActive || subscribedTriggerTopic != MQTT_TOPIC_TRIGGER)) {
    MqttClient::Error::type err = webui.unsubscribe(subscribedTriggerTopic.c_str());
    if (err != MqttClient::Error::SUCCESS) {
      log_e("Unsubscribe from %s failed: %d", subscribedTriggerTopic.c_str(), err);
    } else {
      log_i("Unsubscribed from %s.", subscribedTriggerTopic.c_str());
    }
    webui.addLog("Unsubscribed from old TRIGGER topic.");
    subscribedTriggerTopic = "";   // the handler is removed either way
  }
  if (!mqttTriggerActive)
    return;
  log_i("Subscribe to %s", MQTT_TOPIC_TRIGGER);
  MqttClient::Error::type err = webui.subscribe( MQTT_TOPIC_TRIGGER, MqttClient::QOS0, processMqttTriggerMessage);
  if (err != MqttClient::Error::SUCCESS) {
    log_e("Subscribe error: %d", err);
    webui.addLog("Subscribing to TRIGGER topic failed.");
  } else {
    log_i("Subscribtion to %s successful.", MQTT_TOPIC_TRIGGER);
    webui.addLog("Subscribing to TRIGGER topic successful.");
    subscribedTriggerTopic = MQTT_TOPIC_TRIGGER;
  }

}

void processMqttTriggerMessage(MqttClient::MessageData & md) {
  const MqttClient::Message& msg = md.message;
  log_d("processMessage callback triggered.");
  if(msg.payloadLen>=BUF_SIZE_RCV) {
	  log_e("Error processing mqtt trigger message: payload length %d exceeds BUF_SIZE_RCV %d.",msg.payloadLen,BUF_SIZE_RCV);
    webui.addLog("Error processing mqtt trigger message: payload length exceeds BUF_SIZE_RCV");
	  return;
  }
  memcpy(triggerMessagePayload, msg.payload, msg.payloadLen);
  triggerMessagePayload[msg.payloadLen] = '\0';
  log_d(
    "MQTT trigger message arrived: qos %d, retained %d, dup %d, packetid %d, payload:[%s]",
    msg.qos, msg.retained, msg.dup, msg.id, triggerMessagePayload
  );
  deserializeJson(jsonBufferTriggerMessage, triggerMessagePayload);
  if(!mqttTriggerActive) {
    log_w("mqtt trigger not activated, ignoring message.");
    return;
  }
  JsonObject root = jsonBufferTriggerMessage.as<JsonObject>();
  readerror = root["readerror"];
  sensorstatus = root["sensorstatus"];
  if(!readerror && sensorstatus == 0) {
    distance = root["level"];
    lastdist = root["rawlevel"];
    vol = root["vol"];
    log_d("level: %.1f, last distance: %.1f, vol: %.1f, err: %d",distance, lastdist,vol,readerror);
    lastDataPoint = millis();
    dataerror = 0;  // was never cleared: one bad message stopped automatic mode until reboot
  } else {
    dataerror = 1;
    if(automaticMode) {
//      switchPump(LOW);
      log_e("Read error or senser status false. Data not updated. Automatic mode on, pump status unchanged.");
      webui.addLog("Read error or senser status false. Data not updated. Automatic mode on, status unchanged.");
    } else {
      if(sensorstatus) {
        webui.addLog("Sensor read error. Data not updated. Automatic mode off, pump mode not changed.");
        log_e("Sensior read error. Data not updated. Automatic mode off, pump mode not changed.");
      } else {
//        webui.addLog("Read error or senser status false. Data not updated. Automatic mode off, pump mode not changed.");
        log_w("Senser status false. Data not updated. Automatic mode off, pump mode not changed.");
      }
    }
  }
  // LOG_PRINTFLN( "Message parsed: %d, %d, %d", channel, value, timer );
}

void processMessage(MqttClient::MessageData & md) {
  log_i("processMessage callback triggered.");
  const MqttClient::Message& msg = md.message;
  JsonDocument jsonBuffer;
  static char payload[BUF_SIZE_RCV];
  if(msg.payloadLen>=BUF_SIZE_RCV) {
	  log_e("Error processing mqtt trigger message: payload length %d exceeds BUF_SIZE_RCV %d.",msg.payloadLen,BUF_SIZE_RCV);
    webui.addLog("Error processing mqtt trigger message: payload length exceeds BUF_SIZE_RCV");
	  return;
  }
  memcpy(payload, msg.payload, msg.payloadLen);
  payload[msg.payloadLen] = '\0';
  log_i(
    "Message arrived: qos %d, retained %d, dup %d, packetid %d, payload:[%s]",
    msg.qos, msg.retained, msg.dup, msg.id, payload
  );
  deserializeJson(jsonBuffer, payload);
  JsonObject root = jsonBuffer.as<JsonObject>();
  int channel = root["n"];
  int value = root["v"];
  int timer = root["t"];

  if ( value == 100) {
    channel_timer[channel] = timer;
    log_i("Set timer %d: %d", channel, channel_timer[channel]);
  }
  digitalWrite(channel2gpio[channel], (value == 100 ? ON : OFF));
  channel_status[channel] = value;
}

void processOpenhabMessage(MqttClient::MessageData & md) {
  log_d("processMessage callback triggered.");
  const MqttClient::Message& msg = md.message;
  JsonDocument jsonBuffer;
  static char payload[BUF_SIZE_RCV];
  if(msg.payloadLen>=BUF_SIZE_RCV) {
	  log_e("Error processing mqtt trigger message: payload length %d exceeds BUF_SIZE_RCV %d.",msg.payloadLen,BUF_SIZE_RCV);
    webui.addLog("Error processing mqtt trigger message: payload length exceeds BUF_SIZE_RCV");
	  return;
  }
  memcpy(payload, msg.payload, msg.payloadLen);
  payload[msg.payloadLen] = '\0';
  log_i(
    "Message arrived: qos %d, retained %d, dup %d, packetid %d, payload:[%s]",
    msg.qos, msg.retained, msg.dup, msg.id, payload
  );
  int value = 0;

  if (!strcmp(payload, "on") || !strcmp(payload, "ON") || !strcmp(payload, "On") || !strcmp(payload, "true") || !strcmp(payload, "TRUE") || !strcmp(payload, "True") || !strcmp(payload, "1"))
    value = 1;
  else
    value = atoi(payload);

  switchPump(value);
  webui.saveConfig();
}

void processAutomaticModeMessage(MqttClient::MessageData & md) {
  log_d("processAutomaticModeMessage callback triggered.");
  const MqttClient::Message& msg = md.message;
  JsonDocument jsonBuffer;
  static char payload[BUF_SIZE_RCV];
  if(msg.payloadLen>=BUF_SIZE_RCV) {
	  log_e("Error processing mqtt trigger message: payload length %d exceeds BUF_SIZE_RCV %d.",msg.payloadLen,BUF_SIZE_RCV);
    webui.addLog("Error processing mqtt trigger message: payload length exceeds BUF_SIZE_RCV");
	  return;
  }
  memcpy(payload, msg.payload, msg.payloadLen);
  payload[msg.payloadLen] = '\0';
  log_i(
    "Message arrived: qos %d, retained %d, dup %d, packetid %d, payload:[%s]",
    msg.qos, msg.retained, msg.dup, msg.id, payload
  );
  int value = atoi( payload );
  if (!strcmp(payload, "on") || !strcmp(payload, "ON") || !strcmp(payload, "On") || !strcmp(payload, "true") || !strcmp(payload, "TRUE") || !strcmp(payload, "True") || !strcmp(payload, "1"))
    value = 1;
  else
    value = atoi(payload);
  automaticMode = (value == 1);
  webui.saveConfig();
}



/** Handle root or redirect to captive portal */
// Main page script: refreshes the cards from /getPumpData every second and
// sends the switches to /switchPump and /setAutoMode.
static const char pumpPageScript[] PROGMEM = R"====(<script>
(function () {
  var busy = false;
  function $(id) { return document.getElementById(id); }
  function set(id, t) { var e = $(id); if (e) e.textContent = t; }
  function show(d) {
    var pct = d.capacity > 0 ? Math.max(0, Math.min(100, d.volume * 100 / d.capacity)) : 0;
    set('vol', Math.round(d.volume) + ' L');
    set('pct', Math.round(pct) + ' % of ' + Math.round(d.capacity) + ' L');
    $('fill').style.width = pct + '%';
    set('dist', d.distance.toFixed(1) + ' cm');
    $('pumpsw').checked = !!d.pump; set('pumpst', d.pump ? 'On' : 'Off');
    $('autosw').checked = !!d.automatic;
    set('autost', d.automatic ? 'On: follows the tank level' : 'Off: switch the pump by hand');
    if ($('rs')) {
      set('rs', d.rangingstatus);
      $('rs').className = 'badge' + (d.rangingstatus == 'range valid' ? '' : ' warn');
      set('rerr', d.readerror); set('rst', d.restarts); set('init', d.initstatus ? 'yes' : 'no');
    }
  }
  function poll() {
    if (busy) return;
    fetch('/getPumpData', { cache: 'no-store' }).then(function (r) { return r.json(); })
      .then(function (d) { if (!busy) show(d); }).catch(function () {});
  }
  function send(url, on) {
    busy = true;
    fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/x-www-form-urlencoded' }, body: 'mode=' + (on ? 1 : 0) })
      .catch(function () {}).then(function () { busy = false; poll(); });
  }
  $('pumpsw').addEventListener('change', function () { send('/switchPump', this.checked); });
  $('autosw').addEventListener('change', function () { send('/setAutoMode', this.checked); });
  setInterval(poll, 1000);
})();
</script>)====";

static String fmt(float v, int decimals) { return String(v, decimals); }

void handleRoot(AsyncWebServerRequest *request) {
  bool pumpOn = channel_status[0] && channel_status[1];
  float pct = volume > 0 ? constrain(vol * 100.0f / volume, 0.0f, 100.0f) : 0;
  String out = webui.pageStart("Pump", "/");

  out += "<section class='card'><h2>Tank</h2>";
  out += "<div class='big'><b id='vol'>" + fmt(vol, 0) + " L</b><span id='pct'>" + fmt(pct, 0) + " % of " + fmt(volume, 0) + " L</span></div>";
  out += "<div class='meter' role='img' aria-label='Tank level; the pump switches off below " + fmt(suspendThreshold, 0)
         + " L and on above " + fmt(resumeThreshold, 0) + " L'><div class='fill' id='fill' style='width:" + fmt(pct, 1) + "%'></div>";
  if (volume > 0) {
    out += "<div class='mark' style='left:" + fmt(constrain(suspendThreshold * 100.0f / volume, 0.0f, 100.0f), 1) + "%'></div>";
    out += "<div class='mark' style='left:" + fmt(constrain(resumeThreshold * 100.0f / volume, 0.0f, 100.0f), 1) + "%'></div>";
  }
  out += "</div><div class='legend'><span>empty</span><span>off " + fmt(suspendThreshold, 0) + " L · on "
         + fmt(resumeThreshold, 0) + " L</span><span>full</span></div>";
  out += "<dl class='rows'><dt>Distance to water</dt><dd id='dist'>" + fmt(distance, 1) + " cm</dd>";
  out += "<dt>Empty at / full at</dt><dd>" + fmt(low_wm, 0) + " cm / " + fmt(high_wm, 0) + " cm</dd></dl></section>";

  out += "<section class='card'><h2>Pump</h2>";
  out += "<label class='sw'><span class='lbl'>Pump<small id='pumpst'>" + String(pumpOn ? "On" : "Off")
         + "</small></span><input type='checkbox' class='toggle' id='pumpsw'" + (pumpOn ? " checked" : "") + "></label>";
  out += "<label class='sw'><span class='lbl'>Automatic control<small id='autost'>"
         + String(automaticMode ? "On: follows the tank level" : "Off: switch the pump by hand")
         + "</small></span><input type='checkbox' class='toggle' id='autosw'" + (automaticMode ? " checked" : "") + "></label>";
  out += "<dl class='rows'><dt>Switches off below</dt><dd>" + fmt(suspendThreshold, 0) + " L</dd>";
  out += "<dt>Switches on above</dt><dd>" + fmt(resumeThreshold, 0) + " L</dd>";
  out += "<dt>Level source</dt><dd>" + (tofTriggerActive ? String("own sensor")
         : mqttTriggerActive ? webui.htmlEscape(triggerDevName) + " via MQTT" : String("none")) + "</dd></dl></section>";

  if (tofTriggerActive) {
    String rs = lox.rangeStatusToString(lox.ranging_data.range_status);
    out += "<section class='card'><h2>Sensor</h2><div><span class='badge" + String(rs == "range valid" ? "" : " warn")
           + "' id='rs'>" + rs + "</span></div><dl class='rows'>";
    out += "<dt>Read errors</dt><dd id='rerr'>" + String(readerror) + "</dd>";
    out += "<dt>Sensor restarts</dt><dd id='rst'>" + String(sensorRestarts) + "</dd>";
    out += "<dt>Initialised</dt><dd id='init'>" + String(initstatus ? "yes" : "no") + "</dd>";
    out += "<dt>XSHUT</dt><dd>" + (xshutPin >= 0 ? "GPIO " + String(xshutPin) : String("not connected")) + "</dd></dl></section>";
  }
  out += pumpPageScript;
  out += webui.pageEnd();
  AsyncWebServerResponse *response = request->beginResponse(200, "text/html", out);
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  request->send(response);
}

void setAutoMode(AsyncWebServerRequest *request) {
  for (uint8_t i = 0; i < request->args(); i++) {
    log_i( "%d: %s: %s", i, request->argName(i), request->arg(i).c_str() );
    if ( request->argName(i) == "mode" ) {
      log_i("setAutoMode to %s.", request->arg(i).c_str());
      automaticMode = atoi( request->arg(i).c_str() );
      webui.saveConfig();
    }
  }
  AsyncWebServerResponse *response = request->beginResponse(200, "text/json", "{\"status\":\"OK\"}"); 
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  response->addHeader("Pragma", "no-cache");
  response->addHeader("Connection", "close");
  request->send(response);
}

void handlerSwitchPump(AsyncWebServerRequest *request) {
  for (uint8_t i = 0; i < request->args(); i++) {
    if ( request->argName(i) == "mode" ) {
      log_i("switch pump to %s (%d)", request->arg(i).c_str(), atoi( request->arg(i).c_str() ));
      switchPump( atoi( request->arg(i).c_str() )>0?HIGH:LOW );
      switchStatus = (atoi( request->arg(i).c_str())>0)?HIGH:LOW;
      webui.saveConfig();
    }
  }
  handleGetData(request);
}


void handleGetData(AsyncWebServerRequest *request) {
  AsyncWebServerResponse *response = request->beginResponse(200, "application/json",
              "{\"distance\":" + (String) distance +
              ",\"lastdist\":" + (String) lastdist +
              ",\"readerror\":" + (String) readerror + //readerror, rangingstatus, sensorstatus, initstatus
              ",\"rangingstatus\": \"" + (String) lox.rangeStatusToString(lox.ranging_data.range_status) + "\"" +
              ",\"sensorstatus\":" + (String) sensorstatus +
              ",\"initstatus\":" + (String) initstatus +
              ",\"volume\":" + (String) vol +
              ",\"capacity\":" + (String) volume +
              ",\"restarts\":" + (String) sensorRestarts +
              ",\"automatic\":" + (String) automaticMode +
              ",\"pump\":" + (String) (channel_status[0] && channel_status[1]) + "}");
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  request->send(response);
}


static String numField(const char *name, const char *label, float value, int decimals) {
  return "<div class='field'><label for='" + String(name) + "'>" + label + "</label><input type='number' step='any' id='"
         + name + "' name='" + name + "' value='" + String(value, decimals) + "'></div>";
}

static String radio(const char *value, const char *label, bool checked) {
  return "<label class='sw' style='justify-content:flex-start'><input type='radio' name='triggerbtn' value='" + String(value) + "'"
         + (checked ? " checked" : "") + "> <span>" + label + "</span></label>";
}

void handleThresholdForm(AsyncWebServerRequest *request) {
  String out = webui.pageStart("Thresholds", "/thresholdConfig");
  out += "<form action='/setThreshold' method='POST' class='card wide'><div class='cols'>";
  out += "<div class='stack'><h2>Tank</h2>";
  out += "<p class='hint'>Now: " + fmt(vol, 0) + " L at " + fmt(distance, 1) + " cm distance.</p>";
  out += numField("lowwm", "Empty at (cm from the sensor)", low_wm, 1);
  out += numField("highwm", "Full at (cm from the sensor)", high_wm, 1);
  out += numField("volume", "Capacity (l)", volume, 0);
  out += "</div><div class='stack'><h2>Pump</h2>";
  out += numField("suspend", "Switch off below (l)", suspendThreshold, 0);
  out += numField("resume", "Switch on above (l)", resumeThreshold, 0);
  out += "<label class='sw'><span class='lbl'>Automatic control</span><input type='checkbox' class='toggle' name='automatic'"
         + String(automaticMode ? " checked" : "") + "></label>";
  out += "</div><div class='stack'><h2>Level source</h2>";
  out += radio("tof", "Own sensor", tofTriggerActive);
  out += radio("mqtt", "Another device via MQTT", mqttTriggerActive);
  out += radio("none", "None", !tofTriggerActive && !mqttTriggerActive);
  out += "<div class='field'><label for='triggerdev'>MQTT device</label><input type='text' id='triggerdev' name='triggerdev' value='"
         + webui.htmlEscape(triggerDevName) + "'></div>";
  out += "<div class='field'><label for='xshut'>Sensor XSHUT GPIO (-1: not connected)</label><input type='number' id='xshut' name='xshut' value='"
         + String(xshutPin) + "'></div>";
  out += "</div></div><div class='btns'><input type='submit' name='SUBMIT' value='Save'></div></form>";
  out += webui.pageEnd();
  AsyncWebServerResponse *response = request->beginResponse(200, "text/html", out);
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  request->send(response);
}

void handleSetThreshold(AsyncWebServerRequest *request) {
  automaticMode = 0;
  for (uint8_t i = 0; i < request->args(); i++) {
    log_i("%d: %s: %s", i, request->argName(i),request->arg(i).c_str());
    if ( request->argName(i) == "lowwm" ) {
      low_wm = atof(request->arg(i).c_str());
      // strcpy( ssid, request->arg(i).c_str() );
    }
    if ( request->argName(i) == "highwm" ) {
      high_wm = atof(request->arg(i).c_str());
      // strcpy( ssid, request->arg(i).c_str() );
    }
    if ( request->argName(i) == "volume" ) {
      float v = atof(request->arg(i).c_str());
      if (v > 0) volume = v;
      else webui.addLog("Volume rejected: must be greater than 0.");
    }

    if ( request->argName(i) == "suspend" ) {
      suspendThreshold = atof(request->arg(i).c_str());
      // strcpy( ssid, request->arg(i).c_str() );
    }
    if (request->argName(i) == "resume" ) {
      resumeThreshold = atof( request->arg(i).c_str() );
    }
    if (request->argName(i) == "triggerbtn" ) {
      mqttTriggerActive = false;
      tofTriggerActive = false;
      if (String(request->arg(i).c_str()) == "mqtt" ) {
        log_i("trigger set to mqtt.");
        mqttTriggerActive = true;
        tofTriggerActive = false;
      }
      if (String(request->arg(i).c_str()) == "tof" ) {
        log_i("trigger set to tof.");
        mqttTriggerActive = false;
        tofTriggerActive = true;
      }
      if (String(request->arg(i).c_str()) == "none" )
        log_i("trigger set to none.");
    }
    if (request->argName(i) == "xshut" ) {
      int pin = request->arg(i).toInt();
      if (pin == -1 || isValidXshutPin(pin)) {
        if (pin != xshutPin) {
          if (isValidXshutPin(xshutPin)) pinMode(xshutPin, INPUT);   // release the old pin
          xshutPin = pin;
          log_i("XSHUT GPIO set to %d.", xshutPin);
        }
      } else {
        log_w("XSHUT GPIO %d rejected (not a free output pin).", pin);
        webui.addLog("XSHUT GPIO rejected: not a free output pin.");
      }
    }
    if (request->argName(i) == "triggerdev" ) {
      log_i("MQTT trigger device name: %s", request->arg(i).c_str());
      triggerDevName = request->arg(i);
      sprintf(MQTT_TOPIC_TRIGGER, "actors/%s-0/status", triggerDevName.c_str());
      log_i("%s",MQTT_TOPIC_TRIGGER);
    }
    if (request->argName(i) == "automatic" ) {
      log_i("Pump mode: %s", request->arg(i).c_str());
      if (String(request->arg(i).c_str()) == "on" )
        automaticMode = 1;
      log_i("%d",automaticMode);
    }
  }
  // once per save (it used to run for every form field), and only if the
  // trigger is active and its topic is not subscribed yet; loop() does the
  // subscribe, since it blocks and this handler runs in the async_tcp task
  if ((mqttTriggerActive && subscribedTriggerTopic != MQTT_TOPIC_TRIGGER)
      || (!mqttTriggerActive && subscribedTriggerTopic.length()))
    triggerSubscribePending = true;
  webui.saveConfig();
  String out = webui.pageStart("Thresholds", "/thresholdConfig");
  out += "<section class='card'><h2>Saved</h2><dl class='rows'>";
  out += "<dt>Empty at / full at</dt><dd>" + fmt(low_wm, 1) + " cm / " + fmt(high_wm, 1) + " cm</dd>";
  out += "<dt>Capacity</dt><dd>" + fmt(volume, 0) + " L</dd>";
  out += "<dt>Switch off below</dt><dd>" + fmt(suspendThreshold, 0) + " L</dd>";
  out += "<dt>Switch on above</dt><dd>" + fmt(resumeThreshold, 0) + " L</dd>";
  out += "<dt>Automatic control</dt><dd>" + String(automaticMode ? "on" : "off") + "</dd>";
  out += "<dt>Level source</dt><dd>" + (tofTriggerActive ? String("own sensor")
         : mqttTriggerActive ? webui.htmlEscape(triggerDevName) + " via MQTT" : String("none")) + "</dd>";
  out += "</dl><div class='btns'><a class='btn' href='/'>Pump</a><a class='btn' href='/thresholdConfig'>Thresholds</a></div></section>";
  out += webui.pageEnd();
  AsyncWebServerResponse *response = request->beginResponse(200, "text/html", out);
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  request->send(response);
}

void loadConfigJsonCB(JsonDocument &doc, int firmwareMinor, int firmwareMajor) {
  log_i("load extended JSON config.");
  high_wm = doc["highwm"];
  low_wm = doc["lowwm"];
  suspendThreshold = doc["susp"];
  resumeThreshold = doc["resume"];
  automaticMode = doc["auto"];
  switchStatus = (doc["sw"]>0)?HIGH:LOW;
  triggerDevName = (String) doc["trdev"];
  tofTriggerActive = doc["tof"];
  mqttTriggerActive = doc["mqtt"];
  xshutPin = doc["xshut"] | -1;
  volume = doc["vol"] | 3200.0f;   // tank volume in l; older configs lack it
}
/** Store WLAN credentials to EEPROM */
void saveConfigJsonCB(JsonDocument &doc) {
  log_i("save extended JSON config.");
  doc["highwm"] = high_wm;
  doc["lowwm"] = low_wm;
  doc["susp"] = suspendThreshold;
  doc["resume"] = resumeThreshold;
  doc["auto"] = automaticMode;
  doc["sw"] = switchStatus;
  doc["trdev"] = triggerDevName;
  doc["tof"] = tofTriggerActive;
  doc["mqtt"] = mqttTriggerActive;
  doc["xshut"] = xshutPin;
  doc["vol"] = volume;
}