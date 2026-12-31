#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <MQTT.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "config.h"

constexpr int PIN_TRIG  = 5;
constexpr int PIN_ECHO  = 18;
constexpr int PIN_SERVO = 19;

constexpr int           UMBRAL_VACIO_PCT = 15;
constexpr int           DURACION_MAX_S   = 8;
constexpr unsigned long TTL_MAX_S        = 15;
constexpr unsigned long TX_TELEMETRY_MS  = 60000UL;
constexpr size_t        ALERT_QUEUE_CAP  = 16;

// Activa a true solo si en pruebas rápidas de Wokwi no quieres validar el CA aún
constexpr bool ALLOW_INSECURE_TLS_FOR_SIM = false;

enum FeederState {
  STATE_BOOT_SAFE,
  STATE_IDLE,
  STATE_DISPENSING,
  STATE_VERIFYING,
  STATE_LOW_HOPPER,
  STATE_JAM
};

struct FeedCommand {
  char          cmd_id[24];
  int           duracion_s;
  unsigned long ttl_s;
  unsigned long received_ms;
};

struct AlertItem {
  char          tipo[24];
  char          severidad[12];
  int           tolva_pct;
  char          detalle[64];
  unsigned long ts;
  bool          used;
};

struct SharedStatus {
  int         tolva_pct;
  FeederState state;
  char        ultima_disp[32];
  char        last_cmd_id[24];
  bool        telemetry_dirty;
  bool        alert_dirty;
  AlertItem   pending_alert;
};

Servo             servoDosificador;
WiFiClientSecure  tlsEmqx;
MQTTClient        mqttEmqx(512);

QueueHandle_t     cmdQueue     = nullptr;
SemaphoreHandle_t stateMutex   = nullptr;
TaskHandle_t      taskFsmHandle  = nullptr;
TaskHandle_t      taskMqttHandle = nullptr;

SharedStatus      gStatus = {100, STATE_BOOT_SAFE, "NONE", "", false, false, {}};
AlertItem         ringAlerts[ALERT_QUEUE_CAP];
size_t            ringHead = 0, ringTail = 0, ringCount = 0;

static const char* stateToStr(FeederState s) {
  switch (s) {
    case STATE_IDLE:       return "ESPERA";
    case STATE_DISPENSING: return "DISPENSANDO";
    case STATE_VERIFYING:  return "VERIFICANDO";
    case STATE_LOW_HOPPER: return "SIN_PIENSO";
    case STATE_JAM:        return "ATASCO";
    default:               return "SEGURO";
  }
}

static bool hasPlaceholderPrefix(const char* value) {
  return (value == nullptr) || (strncmp(value, "PLACEHOLDER_", 12) == 0);
}

static void enqueueAlertRam(const AlertItem& item) {
  if (ringCount == ALERT_QUEUE_CAP) {
    ringTail = (ringTail + 1) % ALERT_QUEUE_CAP;
    ringCount--;
  }
  ringAlerts[ringHead] = item;
  ringAlerts[ringHead].used = true;
  ringHead = (ringHead + 1) % ALERT_QUEUE_CAP;
  ringCount++;
}

static float readFilteredHopperPct() {
  float samples[3];
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    long duration = pulseIn(PIN_ECHO, HIGH, 30000UL);
    float cm = (duration > 0) ? (duration * 0.0343f / 2.0f) : 999.0f;
    float pct = 100.0f - ((cm - 5.0f) / 35.0f) * 100.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    samples[i] = pct;
    vTaskDelay(pdMS_TO_TICKS(25));
  }
  return (samples[0] + samples[1] + samples[2]) / 3.0f;
}

static void onMqttMessage(String& topic, String& payload) {
  if (topic != TOPIC_CMD) return;

  JsonDocument doc;
  if (deserializeJson(doc, payload) != DeserializationError::Ok) return;

  const char* accion = doc["accion"] | "";
  if (strcmp(accion, "FEED") != 0) return;

  FeedCommand cmd{};
  strlcpy(cmd.cmd_id, doc["cmd_id"] | "", sizeof(cmd.cmd_id));
  cmd.duracion_s  = doc["duracion_s"] | 4;
  cmd.ttl_s       = doc["ttl_s"] | TTL_MAX_S;
  cmd.received_ms = millis();

  if (cmd.cmd_id[0] != '\0' && cmdQueue != nullptr) {
    xQueueSend(cmdQueue, &cmd, 0);
  }
}

static void ensureMqttConnected() {
  if (hasPlaceholderPrefix(EMQX_HOST) || hasPlaceholderPrefix(EMQX_USER) || hasPlaceholderPrefix(EMQX_PASS)) {
    static bool warned = false;
    if (!warned) {
      Serial.println("[MQTT] Configura valores reales en config.h (actualmente hay PLACEHOLDER_*).");
      warned = true;
    }
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000UL) {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
  }
  if (WiFi.status() != WL_CONNECTED || mqttEmqx.connected()) return;

  if (ALLOW_INSECURE_TLS_FOR_SIM || strstr(EMQX_ROOT_CA, "PLACEHOLDER_") != nullptr) {
    tlsEmqx.setInsecure();
  } else {
    tlsEmqx.setCACert(EMQX_ROOT_CA);
  }

  mqttEmqx.setWill(TOPIC_STATUS, "{\"online\":false,\"motivo\":\"LWT_TIMEOUT\"}", true, 1);

  if (mqttEmqx.connect(EMQX_CLIENT_ID, EMQX_USER, EMQX_PASS)) {
    Serial.println("[MQTT] Conectado a EMQX Cloud Serverless.");
    mqttEmqx.publish(TOPIC_STATUS, "{\"online\":true}", true, 1);
    mqttEmqx.subscribe(TOPIC_CMD, 1);
  }
}

static void publishTelemetrySnapshot(const SharedStatus& snap) {
  JsonDocument doc;
  doc["tolva_pct"]   = snap.tolva_pct;
  doc["estado"]      = stateToStr(snap.state);
  doc["ultima_disp"] = snap.ultima_disp;
  doc["cmd_id"]      = snap.last_cmd_id;
  doc["ts"]          = millis() / 1000UL;

  char buf[256];
  serializeJson(doc, buf, sizeof(buf));
  mqttEmqx.publish(TOPIC_TELEMETRY, buf, true, 0);
}

static void flushAlertsQueue() {
  while (ringCount > 0 && mqttEmqx.connected()) {
    AlertItem& item = ringAlerts[ringTail];
    JsonDocument doc;
    doc["tipo"]      = item.tipo;
    doc["severidad"] = item.severidad;
    doc["tolva_pct"] = item.tolva_pct;
    doc["detalle"]   = item.detalle;
    doc["ts"]        = item.ts;

    char buf[256];
    serializeJson(doc, buf, sizeof(buf));
    if (mqttEmqx.publish(TOPIC_ALERTS, buf, false, 1)) {
      ringTail = (ringTail + 1) % ALERT_QUEUE_CAP;
      ringCount--;
    } else {
      break;
    }
  }
}

void taskControlFSM(void* pvParameters) {
  (void)pvParameters;
  unsigned long lastTelemetryMs = 0;

  servoDosificador.write(0);
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  gStatus.state = STATE_IDLE;
  strlcpy(gStatus.ultima_disp, "NONE", sizeof(gStatus.ultima_disp));
  gStatus.telemetry_dirty = true;
  xSemaphoreGive(stateMutex);

  for (;;) {
    int pct = static_cast<int>(lroundf(readFilteredHopperPct()));
    FeedCommand cmd{};
    bool hasCmd = (xQueueReceive(cmdQueue, &cmd, 0) == pdTRUE);

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    gStatus.tolva_pct = pct;

    if (hasCmd) {
      unsigned long age_s = (millis() - cmd.received_ms) / 1000UL;
      bool isDuplicate = (strcmp(cmd.cmd_id, gStatus.last_cmd_id) == 0);
      bool isExpired   = (age_s > cmd.ttl_s) || (cmd.ttl_s > TTL_MAX_S);

      if (isDuplicate) {
        strlcpy(gStatus.ultima_disp, "DUPLICADA_IGNORADA", sizeof(gStatus.ultima_disp));
        gStatus.telemetry_dirty = true;
      } else if (isExpired) {
        strlcpy(gStatus.ultima_disp, "RECHAZADA_CADUCADA", sizeof(gStatus.ultima_disp));
        gStatus.telemetry_dirty = true;
      } else if (pct < UMBRAL_VACIO_PCT) {
        gStatus.state = STATE_LOW_HOPPER;
        strlcpy(gStatus.ultima_disp, "RECHAZADA_SIN_PIENSO", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.pending_alert = {"SIN_PIENSO", "ALTA", pct, "Tolva por debajo del 15%", millis() / 1000UL, true};
        gStatus.alert_dirty = true;
        gStatus.telemetry_dirty = true;
      } else if (gStatus.state == STATE_JAM) {
        strlcpy(gStatus.ultima_disp, "RECHAZADA_ATASCO", sizeof(gStatus.ultima_disp));
        gStatus.telemetry_dirty = true;
      } else {
        int dur = cmd.duracion_s;
        if (dur < 1) dur = 1;
        if (dur > DURACION_MAX_S) dur = DURACION_MAX_S;

        int initialPct = pct;
        gStatus.state = STATE_DISPENSING;
        strlcpy(gStatus.ultima_disp, "EN_CURSO", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.telemetry_dirty = true;
        xSemaphoreGive(stateMutex);

        servoDosificador.write(90);
        vTaskDelay(pdMS_TO_TICKS(static_cast<unsigned long>(dur) * 1000UL));
        servoDosificador.write(0);

        int afterPct = static_cast<int>(lroundf(readFilteredHopperPct()));

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        gStatus.tolva_pct = afterPct;
        if (afterPct < initialPct) {
          gStatus.state = STATE_IDLE;
          strlcpy(gStatus.ultima_disp, "OK", sizeof(gStatus.ultima_disp));
        } else {
          gStatus.state = STATE_JAM;
          strlcpy(gStatus.ultima_disp, "RECHAZADA_ATASCO", sizeof(gStatus.ultima_disp));
          gStatus.pending_alert = {"ATASCO", "CRITICA", afterPct, "Sin descenso tras dispensar", millis() / 1000UL, true};
          gStatus.alert_dirty = true;
        }
        gStatus.telemetry_dirty = true;
      }
    }

    if (millis() - lastTelemetryMs >= TX_TELEMETRY_MS) {
      gStatus.telemetry_dirty = true;
      lastTelemetryMs = millis();
    }
    xSemaphoreGive(stateMutex);

    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

void taskMqttComms(void* pvParameters) {
  (void)pvParameters;
  mqttEmqx.begin(EMQX_HOST, EMQX_PORT, tlsEmqx);
  mqttEmqx.onMessage(onMqttMessage);

  for (;;) {
    ensureMqttConnected();
    if (mqttEmqx.connected()) {
      mqttEmqx.loop();

      SharedStatus snap{};
      bool sendTel = false;

      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (gStatus.alert_dirty && gStatus.pending_alert.used) {
        enqueueAlertRam(gStatus.pending_alert);
        gStatus.pending_alert.used = false;
        gStatus.alert_dirty = false;
      }
      if (gStatus.telemetry_dirty) {
        snap = gStatus;
        sendTel = true;
        gStatus.telemetry_dirty = false;
      }
      xSemaphoreGive(stateMutex);

      flushAlertsQueue();
      if (sendTel) {
        publishTelemetrySnapshot(snap);
      }
    } else {
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (gStatus.alert_dirty && gStatus.pending_alert.used) {
        enqueueAlertRam(gStatus.pending_alert);
        gStatus.pending_alert.used = false;
        gStatus.alert_dirty = false;
      }
      xSemaphoreGive(stateMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  servoDosificador.attach(PIN_SERVO);
  servoDosificador.write(0);

  stateMutex = xSemaphoreCreateMutex();
  cmdQueue   = xQueueCreate(8, sizeof(FeedCommand));

  xTaskCreatePinnedToCore(taskControlFSM, "fsm_ctrl", 4096, nullptr, 3, &taskFsmHandle, 1);
  xTaskCreatePinnedToCore(taskMqttComms,  "mqtt_io",  8192, nullptr, 2, &taskMqttHandle, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}