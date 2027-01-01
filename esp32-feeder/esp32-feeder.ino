#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp32-hal-cpu.h>

// M4: configuración de ahorro energético.
constexpr bool M4_WIFI_SLEEP = true;
constexpr uint32_t M4_CPU_MHZ = 80;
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
constexpr unsigned long MQTT_RETRY_MS    = 5000UL;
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

QueueHandle_t     cmdQueue       = nullptr;
SemaphoreHandle_t stateMutex     = nullptr;
TaskHandle_t      taskFsmHandle  = nullptr;
TaskHandle_t      taskMqttHandle = nullptr;

SharedStatus      gStatus = {100, STATE_BOOT_SAFE, "NONE", "", false, false, {}};
AlertItem         ringAlerts[ALERT_QUEUE_CAP];
size_t            ringHead = 0, ringTail = 0, ringCount = 0;

unsigned long     gLastMqttAttemptMs = 0UL;
bool              gWasMqttConnected  = false;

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
  if (deserializeJson(doc, payload) != DeserializationError::Ok) {
    Serial.println("[CMD] JSON invalido recibido.");
    return;
  }

  const char* accion = doc["accion"] | "";
  if (strcmp(accion, "FEED") != 0) return;

  FeedCommand cmd{};
  strlcpy(cmd.cmd_id, doc["cmd_id"] | "", sizeof(cmd.cmd_id));
  cmd.duracion_s  = doc["duracion_s"] | 4;
  cmd.ttl_s       = doc["ttl_s"] | TTL_MAX_S;
  cmd.received_ms = millis();

  if (cmd.cmd_id[0] != '\0' && cmdQueue != nullptr) {
    Serial.printf("[CMD] Encolado FEED cmd_id=%s dur=%ds ttl=%lus\n",
                  cmd.cmd_id, cmd.duracion_s, cmd.ttl_s);
    xQueueSend(cmdQueue, &cmd, 0);
  }
}

static void ensureMqttConnected() {
  if (hasPlaceholderPrefix(EMQX_HOST) ||
      hasPlaceholderPrefix(EMQX_USER) ||
      hasPlaceholderPrefix(EMQX_PASS) ||
      hasPlaceholderPrefix(EMQX_CLIENT_ID)) {
    static bool warned = false;
    if (!warned) {
      Serial.println("[MQTT] Configura valores reales en config.h (actualmente hay PLACEHOLDER_*).");
      warned = true;
    }
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    if (strcmp(WIFI_SSID, "Wokwi-GUEST") == 0 &&
        (WIFI_PASS[0] == '\0' || hasPlaceholderPrefix(WIFI_PASS))) {
      WiFi.begin(WIFI_SSID, "", 6);
    } else {
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000UL) {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WIFI] Conectado. IP=%s\n", WiFi.localIP().toString().c_str());
    }
  }
  if (WiFi.status() != WL_CONNECTED || mqttEmqx.connected()) return;

  unsigned long now = millis();
  if (gLastMqttAttemptMs != 0 && (now - gLastMqttAttemptMs < MQTT_RETRY_MS)) {
    return;
  }
  gLastMqttAttemptMs = now;

  // M4: diagnóstico del ahorro Wi-Fi tras la asociación al AP.
  const wifi_ps_type_t requestedPs =
      M4_WIFI_SLEEP ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE;

  wifi_ps_type_t beforePs = WIFI_PS_NONE;
  wifi_ps_type_t afterPs = WIFI_PS_NONE;

  const esp_err_t beforeErr = esp_wifi_get_ps(&beforePs);
  const esp_err_t setErr = esp_wifi_set_ps(requestedPs);
  const esp_err_t afterErr = esp_wifi_get_ps(&afterPs);

  Serial.printf(
      "[ENERGY] Arduino=%d solicitado=%d antes=%d errAntes=%d "
      "errSet=%d despues=%d errDespues=%d\n",
      (int)WiFi.getSleep(), (int)requestedPs,
      (int)beforePs, (int)beforeErr,
      (int)setErr, (int)afterPs, (int)afterErr);

  if (ALLOW_INSECURE_TLS_FOR_SIM || strstr(EMQX_ROOT_CA, "PLACEHOLDER_") != nullptr) {
    tlsEmqx.setInsecure();
  } else {
    tlsEmqx.setCACert(EMQX_ROOT_CA);
  }

  mqttEmqx.setWill(TOPIC_STATUS, "{\"online\":false,\"motivo\":\"LWT_TIMEOUT\"}", true, 1);

  if (mqttEmqx.connect(EMQX_CLIENT_ID, EMQX_USER, EMQX_PASS)) {
    wifi_ps_type_t ps = WIFI_PS_NONE;
    const esp_err_t psErr = esp_wifi_get_ps(&ps);

    Serial.printf("[ENERGY] CPU configurada=%lu MHz\n",
                  (unsigned long)getCpuFrequencyMhz());

    if (psErr == ESP_OK) {
      Serial.printf("[ENERGY] WiFi power-save=%d\n", (int)ps);
    } else {
      Serial.printf("[ENERGY] Error al consultar WiFi PS: %d\n",
                    (int)psErr);
    }
    Serial.printf("[MQTT] Conectado a EMQX Cloud Serverless como %s.\n", EMQX_CLIENT_ID);
    bool okStatus = mqttEmqx.publish(TOPIC_STATUS, "{\"online\":true}", true, 1);
    bool okSub    = mqttEmqx.subscribe(TOPIC_CMD, 1);
    Serial.printf("[MQTT] online_pub=%d cmd_sub=%d lastError=%d\n",
                  okStatus, okSub, mqttEmqx.lastError());
    gWasMqttConnected = true;
  } else {
    Serial.printf("[MQTT] Fallo connect (lastError=%d, returnCode=%d)\n",
                  mqttEmqx.lastError(), mqttEmqx.returnCode());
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

    // Recuperación automática de SIN_PIENSO al reponer la tolva (>= 15%)
    if (gStatus.state == STATE_LOW_HOPPER && pct >= UMBRAL_VACIO_PCT) {
      gStatus.state = STATE_IDLE;
      strlcpy(gStatus.ultima_disp, "NONE", sizeof(gStatus.ultima_disp));
      gStatus.telemetry_dirty = true;
      Serial.printf("[FSM] Tolva repuesta (%d%% >= %d%%), volviendo a ESPERA.\n",
                    pct, UMBRAL_VACIO_PCT);
    }

    if (hasCmd) {
      unsigned long age_s = (millis() - cmd.received_ms) / 1000UL;
      bool isDuplicate = (strcmp(cmd.cmd_id, gStatus.last_cmd_id) == 0);
      bool isExpired   = (age_s > cmd.ttl_s) || (cmd.ttl_s > TTL_MAX_S);

      if (isDuplicate) {
        strlcpy(gStatus.ultima_disp, "DUPLICADA_IGNORADA", sizeof(gStatus.ultima_disp));
        gStatus.telemetry_dirty = true;
        Serial.printf("[FSM] Orden duplicada ignorada (%s).\n", cmd.cmd_id);
      } else if (isExpired) {
        strlcpy(gStatus.ultima_disp, "RECHAZADA_CADUCADA", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.telemetry_dirty = true;
        Serial.printf("[FSM] Orden caducada rechazada (%s).\n", cmd.cmd_id);
      } else if (pct < UMBRAL_VACIO_PCT) {
        gStatus.state = STATE_LOW_HOPPER;
        strlcpy(gStatus.ultima_disp, "RECHAZADA_SIN_PIENSO", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.pending_alert = {"SIN_PIENSO", "ALTA", pct, "Tolva por debajo del 15%", millis() / 1000UL, true};
        gStatus.alert_dirty = true;
        gStatus.telemetry_dirty = true;
        Serial.printf("[FSM] Rechazada SIN_PIENSO (tolva=%d%%).\n", pct);
      } else if (gStatus.state == STATE_JAM) {
        strlcpy(gStatus.ultima_disp, "RECHAZADA_ATASCO", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.telemetry_dirty = true;
        Serial.printf("[FSM] Rechazada por enclavamiento ATASCO (%s).\n", cmd.cmd_id);
      } else {
        int dur = cmd.duracion_s;
        if (dur < 1) dur = 1;
        if (dur > DURACION_MAX_S) dur = DURACION_MAX_S;

        int initialPct = pct;
        gStatus.state = STATE_DISPENSING;
        strlcpy(gStatus.ultima_disp, "EN_CURSO", sizeof(gStatus.ultima_disp));
        strlcpy(gStatus.last_cmd_id, cmd.cmd_id, sizeof(gStatus.last_cmd_id));
        gStatus.telemetry_dirty = true;
        Serial.printf("[FSM] Dispensando %ds (tolva inicial=%d%%, cmd_id=%s).\n",
                      dur, initialPct, cmd.cmd_id);
        xSemaphoreGive(stateMutex);

        servoDosificador.write(90);
        vTaskDelay(pdMS_TO_TICKS(static_cast<unsigned long>(dur) * 1000UL));
        servoDosificador.write(0);

        // Fase explícita de verificación (bucle cerrado con HC-SR04)
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        gStatus.state = STATE_VERIFYING;
        gStatus.telemetry_dirty = true;
        xSemaphoreGive(stateMutex);

        vTaskDelay(pdMS_TO_TICKS(300));
        int afterPct = static_cast<int>(lroundf(readFilteredHopperPct()));

        xSemaphoreTake(stateMutex, portMAX_DELAY);
        gStatus.tolva_pct = afterPct;
        if (afterPct < initialPct) {
          gStatus.state = STATE_IDLE;
          strlcpy(gStatus.ultima_disp, "OK", sizeof(gStatus.ultima_disp));
          Serial.printf("[FSM] Dispensacion OK (%d%% -> %d%%).\n", initialPct, afterPct);
        } else {
          gStatus.state = STATE_JAM;
          strlcpy(gStatus.ultima_disp, "RECHAZADA_ATASCO", sizeof(gStatus.ultima_disp));
          gStatus.pending_alert = {"ATASCO", "CRITICA", afterPct, "Sin descenso tras dispensar", millis() / 1000UL, true};
          gStatus.alert_dirty = true;
          Serial.printf("[FSM] ATASCO detectado (%d%% -> %d%%).\n", initialPct, afterPct);
        }
        gStatus.telemetry_dirty = true;
      }
    }

    if (millis() - lastTelemetryMs >= TX_TELEMETRY_MS) {
      gStatus.telemetry_dirty = true;
      lastTelemetryMs = millis();
    }
    xSemaphoreGive(stateMutex);

    // 500 ms reduce carga de pulseIn() en Wokwi (mejor velocidad de simulación)
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void taskMqttComms(void* pvParameters) {
  (void)pvParameters;
  WiFi.mode(WIFI_STA);
  const bool sleepOk = WiFi.setSleep(M4_WIFI_SLEEP);
  Serial.printf("[ENERGY] WiFi sleep solicitado=%d resultado=%d\n",
                M4_WIFI_SLEEP, sleepOk);

  mqttEmqx.begin(EMQX_HOST, EMQX_PORT, tlsEmqx);
  // keepAlive=60s (tolerante a Wokwi), cleanSession=true, timeout=5000ms (TLS/QoS 1)
  mqttEmqx.setOptions(60, true, 5000);
  mqttEmqx.onMessage(onMqttMessage);

  for (;;) {
    if (mqttEmqx.connected()) {
      mqttEmqx.loop();
    }

    if (mqttEmqx.connected()) {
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
      if (gWasMqttConnected) {
        gWasMqttConnected = false;
        Serial.printf("[MQTT] Desconectado (lastError=%d, returnCode=%d, uptime=%lus)\n",
                      mqttEmqx.lastError(), mqttEmqx.returnCode(), millis() / 1000UL);
        tlsEmqx.stop();
      }
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (gStatus.alert_dirty && gStatus.pending_alert.used) {
        enqueueAlertRam(gStatus.pending_alert);
        gStatus.pending_alert.used = false;
        gStatus.alert_dirty = false;
      }
      xSemaphoreGive(stateMutex);

      ensureMqttConnected();
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void setup() {
  const bool cpuOk = setCpuFrequencyMhz(M4_CPU_MHZ);
  Serial.begin(115200);
  Serial.printf("[ENERGY] CPU solicitada=%lu MHz resultado=%d efectiva=%lu MHz\n",
                (unsigned long)M4_CPU_MHZ, cpuOk,
                (unsigned long)getCpuFrequencyMhz());
  Serial.println("\n=== Iniciando ESP32-Feeder (Control + FreeRTOS) ===");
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
