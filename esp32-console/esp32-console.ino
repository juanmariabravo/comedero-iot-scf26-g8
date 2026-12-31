#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <MQTT.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>

#include "config.h"

// ============================================================================
// ESP32-Console (HMI) - Comedero IoT SCF26 G8 (Entregable 5)
// ----------------------------------------------------------------------------
// Periféricos:
//   - LCD 16x2 I2C (0x27): SDA = GPIO 21, SCL = GPIO 22
//   - Pulsador FEED (INPUT_PULLUP, activo LOW, debounce 50 ms): GPIO 27
//   - Zumbador piezoeléctrico de alarmas (PWM/tone): GPIO 26
//
// Contrato MQTT/TLS (EMQX Cloud Serverless, puerto 8883):
//   - SUB uclm/scf26/g8/telemetry (QoS 1, manejo de retain)
//   - SUB uclm/scf26/g8/alerts    (QoS 1)
//   - SUB uclm/scf26/g8/status    (QoS 1, manejo de retain + LWT OFFLINE)
//   - PUB uclm/scf26/g8/cmd       (QoS 1, retained=false)
//
// Regla clave de la rúbrica:
//   "Reflejar solo estado confirmado": pulsar FEED publica la orden remota y
//   muestra únicamente que está pendiente de confirmación; el LCD nunca asume
//   dispensación completada ni modifica el nivel de tolva hasta recibir la
//   telemetría o alerta confirmada por ESP32-Feeder.
// ============================================================================

constexpr int     PIN_I2C_SDA       = 21;
constexpr int     PIN_I2C_SCL       = 22;
constexpr int     PIN_BTN_FEED      = 27;
constexpr int     PIN_BUZZER        = 26;

constexpr uint8_t LCD_I2C_ADDR      = 0x27;
constexpr uint8_t LCD_COLS          = 16;
constexpr uint8_t LCD_ROWS          = 2;

constexpr unsigned long DEBOUNCE_MS            = 50UL;
constexpr unsigned long BTN_COOLDOWN_MS        = 2000UL;
constexpr int           CMD_DEFAULT_DURATION_S = 4;      // <= DURACION_MAX_S (8 s)
constexpr unsigned long CMD_TTL_S              = 15UL;   // == TTL_MAX_S (15 s) del Feeder
constexpr unsigned long CMD_CONFIRM_TIMEOUT_MS = 16000UL;
constexpr unsigned long TIMEOUT_BANNER_MS      = 4000UL;
constexpr unsigned long MQTT_RETRY_MS          = 5000UL;
constexpr unsigned long ALARM_REMINDER_MS      = 12000UL;
constexpr unsigned long LCD_ALT_CYCLE_MS       = 3000UL;

// Activa a true solo en pruebas rápidas de Wokwi si no se valida el CA raíz aún
constexpr bool ALLOW_INSECURE_TLS_FOR_SIM = false;

// --- Tipos de datos del nodo Consola ---

struct FeederConfirmedState {
  bool          statusKnown;
  bool          online;
  char          offlineReason[24];
  bool          telemetryKnown;
  int           tolva_pct;
  char          estado[20];
  char          ultima_disp[28];
  char          last_cmd_id[24];
  unsigned long ts;
};

struct ActiveAlert {
  bool          active;
  char          tipo[24];
  char          severidad[12];
  int           tolva_pct;
  char          detalle[64];
  unsigned long ts;
};

struct PendingCommand {
  bool          waitingAck;
  char          cmd_id[24];
  unsigned long sentMs;
  bool          timedOutBanner;
  unsigned long timedOutUntilMs;
};

struct ToneStep {
  uint16_t freqHz;     // 0 = silencio
  uint16_t durationMs;
};

enum BuzzerPattern {
  PATTERN_NONE,
  PATTERN_CMD_SENT,
  PATTERN_CMD_CONFIRMED,
  PATTERN_BLOCKED,
  PATTERN_ALERT_HIGH,
  PATTERN_ALERT_CRITICAL,
  PATTERN_OFFLINE,
  PATTERN_RECOVERED,
  PATTERN_REMINDER
};

// --- Patrones acústicos no bloqueantes ---

static const ToneStep SEQ_CMD_SENT[]       = {{1200, 60}};
static const ToneStep SEQ_CMD_CONFIRMED[]  = {{1500, 80}, {0, 70}, {2000, 110}};
static const ToneStep SEQ_BLOCKED[]        = {{420, 220}};
static const ToneStep SEQ_ALERT_HIGH[]     = {{1800, 150}, {0, 110}, {1800, 150}};
static const ToneStep SEQ_ALERT_CRITICAL[] = {{2400, 120}, {0, 90}, {2400, 120}, {0, 90}, {2400, 160}};
static const ToneStep SEQ_OFFLINE[]        = {{950, 180}, {0, 100}, {600, 280}};
static const ToneStep SEQ_RECOVERED[]      = {{1100, 70}, {0, 60}, {1650, 100}};
static const ToneStep SEQ_REMINDER[]       = {{1600, 90}, {0, 90}, {1600, 90}};

struct BuzzerState {
  const ToneStep* steps;
  size_t          count;
  size_t          index;
  unsigned long   stepStartedMs;
  bool            playing;
};

// --- Objetos globales ---

LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
WiFiClientSecure  tlsEmqx;
MQTTClient        mqttEmqx(512);

FeederConfirmedState gFeeder = {
  false, false, "", false, -1, "DESCONOCIDO", "NONE", "", 0UL
};
ActiveAlert gAlert = {
  false, "", "", -1, "", 0UL
};
PendingCommand gPending = {
  false, "", 0UL, false, 0UL
};
BuzzerState gBuzzer = {
  nullptr, 0, 0, 0UL, false
};

char          gTrackedCmdId[24]    = "";
unsigned long gCmdSeq              = 0UL;
unsigned long gLastBtnAcceptedMs   = 0UL;
unsigned long gLastMqttAttemptMs   = 0UL;
unsigned long gLastAlarmReminderMs = 0UL;
bool          gConfigError         = false;
bool          gWasMqttConnected    = false;
bool          gJustReconnected     = false;

// Estado del debounce del pulsador FEED
bool          gBtnLastRaw      = HIGH;
bool          gBtnStable       = HIGH;
unsigned long gBtnLastBounceMs = 0UL;

// Caché del LCD para evitar parpadeos
char gLcdPrevLine0[LCD_COLS + 1] = "";
char gLcdPrevLine1[LCD_COLS + 1] = "";

// ============================================================================
// Utilidades
// ============================================================================

static bool hasPlaceholderPrefix(const char* value) {
  return (value == nullptr) || (strncmp(value, "PLACEHOLDER_", 12) == 0);
}

static void formatLcdLine(char* dst, const char* src) {
  size_t len = strlen(src);
  if (len > LCD_COLS) len = LCD_COLS;
  memcpy(dst, src, len);
  for (size_t i = len; i < LCD_COLS; ++i) {
    dst[i] = ' ';
  }
  dst[LCD_COLS] = '\0';
}

static void writeLcdLines(const char* rawLine0, const char* rawLine1) {
  char line0[LCD_COLS + 1];
  char line1[LCD_COLS + 1];
  formatLcdLine(line0, rawLine0);
  formatLcdLine(line1, rawLine1);

  if (strcmp(line0, gLcdPrevLine0) != 0) {
    lcd.setCursor(0, 0);
    lcd.print(line0);
    strlcpy(gLcdPrevLine0, line0, sizeof(gLcdPrevLine0));
  }
  if (strcmp(line1, gLcdPrevLine1) != 0) {
    lcd.setCursor(0, 1);
    lcd.print(line1);
    strlcpy(gLcdPrevLine1, line1, sizeof(gLcdPrevLine1));
  }
}

// ============================================================================
// Gestión del zumbador (no bloqueante)
// ============================================================================

static void stopBuzzer() {
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
  gBuzzer.playing = false;
  gBuzzer.steps   = nullptr;
  gBuzzer.count   = 0;
  gBuzzer.index   = 0;
}

static void playBuzzerPattern(BuzzerPattern pattern) {
  const ToneStep* seq = nullptr;
  size_t count = 0;

  switch (pattern) {
    case PATTERN_CMD_SENT:
      seq = SEQ_CMD_SENT;       count = sizeof(SEQ_CMD_SENT) / sizeof(ToneStep); break;
    case PATTERN_CMD_CONFIRMED:
      seq = SEQ_CMD_CONFIRMED;  count = sizeof(SEQ_CMD_CONFIRMED) / sizeof(ToneStep); break;
    case PATTERN_BLOCKED:
      seq = SEQ_BLOCKED;        count = sizeof(SEQ_BLOCKED) / sizeof(ToneStep); break;
    case PATTERN_ALERT_HIGH:
      seq = SEQ_ALERT_HIGH;     count = sizeof(SEQ_ALERT_HIGH) / sizeof(ToneStep); break;
    case PATTERN_ALERT_CRITICAL:
      seq = SEQ_ALERT_CRITICAL; count = sizeof(SEQ_ALERT_CRITICAL) / sizeof(ToneStep); break;
    case PATTERN_OFFLINE:
      seq = SEQ_OFFLINE;        count = sizeof(SEQ_OFFLINE) / sizeof(ToneStep); break;
    case PATTERN_RECOVERED:
      seq = SEQ_RECOVERED;      count = sizeof(SEQ_RECOVERED) / sizeof(ToneStep); break;
    case PATTERN_REMINDER:
      seq = SEQ_REMINDER;       count = sizeof(SEQ_REMINDER) / sizeof(ToneStep); break;
    default:
      stopBuzzer();
      return;
  }

  gBuzzer.steps         = seq;
  gBuzzer.count         = count;
  gBuzzer.index         = 0;
  gBuzzer.stepStartedMs = millis();
  gBuzzer.playing       = true;

  if (seq[0].freqHz > 0) {
    tone(PIN_BUZZER, seq[0].freqHz);
  } else {
    noTone(PIN_BUZZER);
  }
}

static bool isFaultAlarmActive() {
  if (gFeeder.statusKnown && !gFeeder.online) return true;
  if (gAlert.active) return true;
  if (gFeeder.telemetryKnown &&
      (strcmp(gFeeder.estado, "ATASCO") == 0 || strcmp(gFeeder.estado, "SIN_PIENSO") == 0)) {
    return true;
  }
  return false;
}

static void updateBuzzer() {
  unsigned long now = millis();

  if (gBuzzer.playing) {
    if (now - gBuzzer.stepStartedMs >= gBuzzer.steps[gBuzzer.index].durationMs) {
      gBuzzer.index++;
      if (gBuzzer.index >= gBuzzer.count) {
        stopBuzzer();
      } else {
        gBuzzer.stepStartedMs = now;
        uint16_t freq = gBuzzer.steps[gBuzzer.index].freqHz;
        if (freq > 0) {
          tone(PIN_BUZZER, freq);
        } else {
          noTone(PIN_BUZZER);
        }
      }
    }
    return;
  }

  // Recordatorio periódico suave mientras persista una alarma (LWT, ATASCO o SIN_PIENSO)
  if (isFaultAlarmActive() && (now - gLastAlarmReminderMs >= ALARM_REMINDER_MS)) {
    gLastAlarmReminderMs = now;
    if (gFeeder.statusKnown && !gFeeder.online) {
      playBuzzerPattern(PATTERN_OFFLINE);
    } else if (strcmp(gFeeder.estado, "ATASCO") == 0 || strcmp(gAlert.tipo, "ATASCO") == 0) {
      playBuzzerPattern(PATTERN_ALERT_CRITICAL);
    } else {
      playBuzzerPattern(PATTERN_REMINDER);
    }
  }
}

// ============================================================================
// Manejo de mensajes MQTT entrantes (status, telemetry, alerts)
// ============================================================================

static void handleStatusMessage(const String& payload) {
  JsonDocument doc;
  if (deserializeJson(doc, payload) != DeserializationError::Ok) {
    Serial.println("[STATUS] JSON invalido recibido.");
    return;
  }

  bool isOnline = doc["online"] | false;
  const char* motivo = doc["motivo"] | "LWT_TIMEOUT";
  bool wasKnown  = gFeeder.statusKnown;
  bool wasOnline = gFeeder.online;

  gFeeder.statusKnown = true;
  gFeeder.online      = isOnline;

  if (!isOnline) {
    strlcpy(gFeeder.offlineReason, motivo, sizeof(gFeeder.offlineReason));
    gPending.waitingAck     = false;
    gPending.timedOutBanner = false;
    if (!wasKnown || wasOnline) {
      gLastAlarmReminderMs = millis();
      playBuzzerPattern(PATTERN_OFFLINE);
      Serial.printf("[STATUS] ALERTA COMEDERO OFFLINE (motivo=%s)\n", gFeeder.offlineReason);
    } else if (gJustReconnected) {
      Serial.printf("[STATUS] Comedero sigue OFFLINE (retain, motivo=%s)\n", gFeeder.offlineReason);
    }
  } else {
    gFeeder.offlineReason[0] = '\0';
    if (wasKnown && !wasOnline) {
      playBuzzerPattern(PATTERN_RECOVERED);
      Serial.println("[STATUS] Comedero reconectado ONLINE.");
    } else if (!wasKnown || gJustReconnected) {
      Serial.println("[STATUS] Comedero ONLINE (retain/inicial).");
    }
  }
  gJustReconnected = false;
}

static void handleTelemetryMessage(const String& payload) {
  JsonDocument doc;
  if (deserializeJson(doc, payload) != DeserializationError::Ok) {
    Serial.println("[TELEMETRY] JSON invalido recibido.");
    return;
  }

  int           newPct   = doc["tolva_pct"]   | -1;
  const char*   newEst   = doc["estado"]      | "DESCONOCIDO";
  const char*   newUlt   = doc["ultima_disp"] | "NONE";
  const char*   newCmdId = doc["cmd_id"]      | "";
  unsigned long newTs    = doc["ts"]          | 0UL;

  char prevEstado[20];
  strlcpy(prevEstado, gFeeder.estado, sizeof(prevEstado));
  bool wasTelemetryKnown = gFeeder.telemetryKnown;

  gFeeder.telemetryKnown = true;
  gFeeder.tolva_pct      = newPct;
  strlcpy(gFeeder.estado,      newEst,   sizeof(gFeeder.estado));
  strlcpy(gFeeder.ultima_disp, newUlt,   sizeof(gFeeder.ultima_disp));
  strlcpy(gFeeder.last_cmd_id, newCmdId, sizeof(gFeeder.last_cmd_id));
  gFeeder.ts = newTs;

  Serial.printf("[TELEMETRY] tolva=%d%% estado=%s ultima_disp=%s cmd_id=%s ts=%lu\n",
                gFeeder.tolva_pct, gFeeder.estado, gFeeder.ultima_disp,
                gFeeder.last_cmd_id, gFeeder.ts);

  // Limpiar alerta activa si el Feeder confirma recuperación a ESPERA (OK, reinicio NONE o tolva repuesta >= 15%)
  if (strcmp(gFeeder.estado, "ESPERA") == 0) {
    if (strcmp(gFeeder.ultima_disp, "OK") == 0 ||
        strcmp(gFeeder.ultima_disp, "NONE") == 0 ||
        (gAlert.active && strcmp(gAlert.tipo, "SIN_PIENSO") == 0 && gFeeder.tolva_pct >= 15)) {
      gAlert.active = false;
    }
  }

  // Si recibimos por retain un estado de fallo sin alerta previa en RAM, avisar
  if ((!wasTelemetryKnown || strcmp(prevEstado, gFeeder.estado) != 0) &&
      (!gFeeder.statusKnown || gFeeder.online)) {
    if (strcmp(gFeeder.estado, "ATASCO") == 0 && !gAlert.active) {
      gLastAlarmReminderMs = millis();
      playBuzzerPattern(PATTERN_ALERT_CRITICAL);
    } else if (strcmp(gFeeder.estado, "SIN_PIENSO") == 0 && !gAlert.active) {
      gLastAlarmReminderMs = millis();
      playBuzzerPattern(PATTERN_ALERT_HIGH);
    }
  }

  // Correlación con comando enviado por esta Consola (solo reflejar estado confirmado)
  bool matchesTracked = (gTrackedCmdId[0] != '\0') && (strcmp(newCmdId, gTrackedCmdId) == 0);

  if (gPending.waitingAck) {
    if (matchesTracked || strcmp(gFeeder.estado, "DISPENSANDO") == 0) {
      gPending.waitingAck     = false;
      gPending.timedOutBanner = false;
    }
  }

  if (matchesTracked) {
    if (strcmp(gFeeder.ultima_disp, "OK") == 0) {
      playBuzzerPattern(PATTERN_CMD_CONFIRMED);
      Serial.printf("[CMD] Confirmacion OK recibida para cmd_id=%s\n", gTrackedCmdId);
      gTrackedCmdId[0] = '\0';
    } else if (strncmp(gFeeder.ultima_disp, "RECHAZADA_", 10) == 0) {
      if (strcmp(gFeeder.ultima_disp, "RECHAZADA_ATASCO") == 0) {
        playBuzzerPattern(PATTERN_ALERT_CRITICAL);
      } else {
        playBuzzerPattern(PATTERN_ALERT_HIGH);
      }
      Serial.printf("[CMD] Orden rechazada por Feeder (%s) para cmd_id=%s\n",
                    gFeeder.ultima_disp, gTrackedCmdId);
      gTrackedCmdId[0] = '\0';
    } else if (strcmp(gFeeder.ultima_disp, "DUPLICADA_IGNORADA") == 0) {
      playBuzzerPattern(PATTERN_BLOCKED);
      Serial.printf("[CMD] Orden duplicada ignorada para cmd_id=%s\n", gTrackedCmdId);
      gTrackedCmdId[0] = '\0';
    }
  }
}

static void handleAlertMessage(const String& payload) {
  JsonDocument doc;
  if (deserializeJson(doc, payload) != DeserializationError::Ok) {
    Serial.println("[ALERTS] JSON invalido recibido.");
    return;
  }

  gAlert.active    = true;
  strlcpy(gAlert.tipo,      doc["tipo"]      | "ALERTA", sizeof(gAlert.tipo));
  strlcpy(gAlert.severidad, doc["severidad"] | "ALTA",   sizeof(gAlert.severidad));
  gAlert.tolva_pct = doc["tolva_pct"] | gFeeder.tolva_pct;
  strlcpy(gAlert.detalle,   doc["detalle"]   | "",       sizeof(gAlert.detalle));
  gAlert.ts        = doc["ts"] | 0UL;

  if (gAlert.tolva_pct >= 0) {
    gFeeder.tolva_pct = gAlert.tolva_pct;
  }

  gPending.waitingAck  = false;
  gTrackedCmdId[0]     = '\0';
  gLastAlarmReminderMs = millis();

  if (strcmp(gAlert.severidad, "CRITICA") == 0 || strcmp(gAlert.tipo, "ATASCO") == 0) {
    playBuzzerPattern(PATTERN_ALERT_CRITICAL);
  } else {
    playBuzzerPattern(PATTERN_ALERT_HIGH);
  }

  Serial.printf("[ALERTS] tipo=%s sev=%s tolva=%d%% detalle=%s\n",
                gAlert.tipo, gAlert.severidad, gAlert.tolva_pct, gAlert.detalle);
}

static void onMqttMessage(String& topic, String& payload) {
  if (topic == TOPIC_STATUS) {
    handleStatusMessage(payload);
  } else if (topic == TOPIC_TELEMETRY) {
    handleTelemetryMessage(payload);
  } else if (topic == TOPIC_ALERTS) {
    handleAlertMessage(payload);
  }
}

// ============================================================================
// Pulsador FEED (debounce software + envío QoS 1 sin asumir confirmación)
// ============================================================================

static void publishFeedCommand() {
  unsigned long now = millis();

  if (!mqttEmqx.connected()) {
    Serial.println("[BTN] MQTT desconectado: no se puede enviar orden FEED.");
    playBuzzerPattern(PATTERN_BLOCKED);
    return;
  }

  if (!gFeeder.statusKnown) {
    Serial.println("[BTN] Esperando estado ONLINE del comedero antes de enviar FEED.");
    playBuzzerPattern(PATTERN_BLOCKED);
    return;
  }

  if (!gFeeder.online) {
    Serial.println("[BTN] COMEDERO OFFLINE (LWT): orden FEED bloqueada.");
    playBuzzerPattern(PATTERN_BLOCKED);
    return;
  }

  if (gPending.waitingAck) {
    Serial.println("[BTN] Ya hay una orden pendiente de confirmacion.");
    playBuzzerPattern(PATTERN_BLOCKED);
    return;
  }

  if (now - gLastBtnAcceptedMs < BTN_COOLDOWN_MS) {
    return;
  }

  gCmdSeq++;
  char cmdId[24];
  snprintf(cmdId, sizeof(cmdId), "con-%lu-%lu", gCmdSeq, now / 1000UL);

  JsonDocument doc;
  doc["accion"]     = "FEED";
  doc["cmd_id"]     = cmdId;
  doc["duracion_s"] = CMD_DEFAULT_DURATION_S;
  doc["ttl_s"]      = CMD_TTL_S;

  char buf[160];
  serializeJson(doc, buf, sizeof(buf));

  // Publicación QoS 1 y retained=false para evitar re-ejecución tras reconexiones
  if (mqttEmqx.publish(TOPIC_CMD, buf, false, 1)) {
    gLastBtnAcceptedMs      = now;
    gPending.waitingAck     = true;
    gPending.sentMs         = now;
    gPending.timedOutBanner = false;
    strlcpy(gPending.cmd_id, cmdId, sizeof(gPending.cmd_id));
    strlcpy(gTrackedCmdId,   cmdId, sizeof(gTrackedCmdId));

    playBuzzerPattern(PATTERN_CMD_SENT);
    Serial.printf("[CMD] Publicado en %s (QoS 1): %s\n", TOPIC_CMD, buf);
  } else {
    Serial.println("[CMD] Error al publicar orden FEED.");
    playBuzzerPattern(PATTERN_BLOCKED);
  }
}

static void updateFeedButton() {
  bool reading = digitalRead(PIN_BTN_FEED);
  unsigned long now = millis();

  if (reading != gBtnLastRaw) {
    gBtnLastBounceMs = now;
    gBtnLastRaw      = reading;
  }

  if ((now - gBtnLastBounceMs) >= DEBOUNCE_MS) {
    if (reading != gBtnStable) {
      gBtnStable = reading;
      if (gBtnStable == LOW) {
        publishFeedCommand();
      }
    }
  }

  // Expiración del TTL local si el Feeder no confirma dentro del plazo
  if (gPending.waitingAck && (now - gPending.sentMs >= CMD_CONFIRM_TIMEOUT_MS)) {
    Serial.printf("[CMD] Timeout sin confirmacion para cmd_id=%s\n", gPending.cmd_id);
    gPending.waitingAck      = false;
    gPending.timedOutBanner  = true;
    gPending.timedOutUntilMs = now + TIMEOUT_BANNER_MS;
    gTrackedCmdId[0]         = '\0';
    playBuzzerPattern(PATTERN_BLOCKED);
  }

  if (gPending.timedOutBanner && now >= gPending.timedOutUntilMs) {
    gPending.timedOutBanner = false;
  }
}

// ============================================================================
// Conectividad Wi-Fi + MQTT/TLS (EMQX Cloud Serverless)
// ============================================================================

static void ensureNetworkAndMqtt() {
  if (gConfigError) return;

  if (WiFi.status() != WL_CONNECTED) {
    writeLcdLines("ESP32-CONSOLA", "CONECTANDO WIFI");
    if (strcmp(WIFI_SSID, "Wokwi-GUEST") == 0 &&
        (WIFI_PASS[0] == '\0' || hasPlaceholderPrefix(WIFI_PASS))) {
      WiFi.begin(WIFI_SSID, "", 6);
    } else {
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }

    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000UL) {
      updateBuzzer();
      delay(100);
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

  writeLcdLines("WIFI OK", "CONECTANDO MQTT");

  if (ALLOW_INSECURE_TLS_FOR_SIM || strstr(EMQX_ROOT_CA, "PLACEHOLDER_") != nullptr) {
    tlsEmqx.setInsecure();
  } else {
    tlsEmqx.setCACert(EMQX_ROOT_CA);
  }

  // NOTA: La Consola NO configura LWT sobre TOPIC_STATUS (pertenece al Feeder).
  // Cada nodo debe usar un EMQX_CLIENT_ID único en su config.h.
  if (mqttEmqx.connect(EMQX_CLIENT_ID, EMQX_USER, EMQX_PASS)) {
    Serial.printf("[MQTT] Conectado a EMQX (%s:%d) como %s\n",
                  EMQX_HOST, EMQX_PORT, EMQX_CLIENT_ID);

    // Al suscribirse, EMQX entrega inmediatamente los mensajes retained de status y telemetry
    gJustReconnected = true;
    bool okStatus = mqttEmqx.subscribe(TOPIC_STATUS, 1);
    bool okTel    = mqttEmqx.subscribe(TOPIC_TELEMETRY, 1);
    bool okAlerts = mqttEmqx.subscribe(TOPIC_ALERTS, 1);
    Serial.printf("[MQTT] Suscripciones QoS1 -> status=%d telemetry=%d alerts=%d\n",
                  okStatus, okTel, okAlerts);
    gWasMqttConnected = true;
  } else {
    Serial.printf("[MQTT] Reintento fallido (lastError=%d, returnCode=%d)\n",
                  mqttEmqx.lastError(), mqttEmqx.returnCode());
  }
}

// ============================================================================
// Renderizado del LCD 16x2 (solo estado confirmado)
// ============================================================================

static void updateLcdDisplay() {
  char line0[LCD_COLS + 1];
  char line1[LCD_COLS + 1];
  bool altPhase = ((millis() / LCD_ALT_CYCLE_MS) % 2UL) == 1UL;

  if (gConfigError) {
    writeLcdLines("CONFIG PENDIENTE", "REVISA config.h");
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    writeLcdLines("ESP32-CONSOLA", "SIN WIFI...");
    return;
  }

  if (!mqttEmqx.connected()) {
    writeLcdLines("WIFI OK", "RECONECT. MQTT");
    return;
  }

  // 1) Prioridad máxima: COMEDERO OFFLINE vía LWT (status retained/live)
  if (gFeeder.statusKnown && !gFeeder.online) {
    strlcpy(line0, "COMEDERO OFFLINE", sizeof(line0));
    if (altPhase && gFeeder.telemetryKnown && gFeeder.tolva_pct >= 0) {
      snprintf(line1, sizeof(line1), "ULT.TOLVA: %3d%%", gFeeder.tolva_pct);
    } else {
      snprintf(line1, sizeof(line1), "LWT: %.11s", gFeeder.offlineReason);
    }
    writeLcdLines(line0, line1);
    return;
  }

  // 2) Esperando primer mensaje retained/live del Feeder
  if (!gFeeder.telemetryKnown) {
    if (gFeeder.statusKnown && gFeeder.online) {
      writeLcdLines("COMEDERO ONLINE", "ESPERANDO DATOS");
    } else {
      writeLcdLines("MQTT CONECTADO", "ESPERANDO NODO..");
    }
    return;
  }

  // 3) Fallo crítico confirmado: ATASCO
  if (strcmp(gFeeder.estado, "ATASCO") == 0 ||
      (gAlert.active && strcmp(gAlert.tipo, "ATASCO") == 0)) {
    strlcpy(line0, "!ALERTA: ATASCO", sizeof(line0));
    if (altPhase) {
      strlcpy(line1, "REVISAR COMEDERO", sizeof(line1));
    } else {
      snprintf(line1, sizeof(line1), "TOLVA:%3d%% CRIT", gFeeder.tolva_pct);
    }
    writeLcdLines(line0, line1);
    return;
  }

  // 4) Fallo alto confirmado: SIN_PIENSO (< 15 %)
  if (strcmp(gFeeder.estado, "SIN_PIENSO") == 0 ||
      (gAlert.active && strcmp(gAlert.tipo, "SIN_PIENSO") == 0)) {
    snprintf(line0, sizeof(line0), "!SIN PIENSO %3d%%", gFeeder.tolva_pct);
    if (altPhase) {
      strlcpy(line1, "REPONER TOLVA", sizeof(line1));
    } else {
      strlcpy(line1, "NIVEL BAJO <15%", sizeof(line1));
    }
    writeLcdLines(line0, line1);
    return;
  }

  // 5) Vista normal: cabecera con último nivel confirmado del Feeder
  snprintf(line0, sizeof(line0), "TOLVA:%4d%% [ON]", gFeeder.tolva_pct);

  if (strcmp(gFeeder.estado, "DISPENSANDO") == 0) {
    strlcpy(line1, "EST: DISPENSANDO", sizeof(line1));
  } else if (strcmp(gFeeder.estado, "VERIFICANDO") == 0) {
    strlcpy(line1, "EST: VERIFICANDO", sizeof(line1));
  } else if (gPending.waitingAck) {
    // Nunca mostramos DISPENSANDO ni OK sin confirmación del Feeder
    strlcpy(line1, "CMD->ESPERA CONF", sizeof(line1));
  } else if (gPending.timedOutBanner) {
    strlcpy(line1, "CMD SIN CONFIRM.", sizeof(line1));
  } else if (strcmp(gFeeder.estado, "SEGURO") == 0) {
    strlcpy(line1, "EST: SEGURO (0g)", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "OK") == 0) {
    strlcpy(line1, "ESPERA | DISP:OK", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "RECHAZADA_SIN_PIENSO") == 0) {
    strlcpy(line1, "RECH: SIN PIENSO", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "RECHAZADA_ATASCO") == 0) {
    strlcpy(line1, "RECH: ATASCO", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "RECHAZADA_CADUCADA") == 0) {
    strlcpy(line1, "RECH: CADUCADA", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "DUPLICADA_IGNORADA") == 0) {
    strlcpy(line1, "CMD DUPLICADA", sizeof(line1));
  } else if (strcmp(gFeeder.ultima_disp, "EN_CURSO") == 0) {
    strlcpy(line1, "DISP: EN CURSO", sizeof(line1));
  } else {
    strlcpy(line1, "ESPERA | LISTO", sizeof(line1));
  }

  writeLcdLines(line0, line1);
}

// ============================================================================
// Setup y bucle principal
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Iniciando ESP32-Console (HMI) ===");

  pinMode(PIN_BTN_FEED, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  lcd.init();
  lcd.backlight();
  writeLcdLines("ESP32-CONSOLA", "INICIANDO HMI...");

  if (hasPlaceholderPrefix(EMQX_HOST) ||
      hasPlaceholderPrefix(EMQX_USER) ||
      hasPlaceholderPrefix(EMQX_PASS) ||
      hasPlaceholderPrefix(EMQX_CLIENT_ID)) {
    gConfigError = true;
    Serial.println("[MQTT] Configura valores reales en config.h (actualmente hay PLACEHOLDER_*).");
    Serial.println("[MQTT] Recuerda usar un EMQX_CLIENT_ID distinto al del Feeder.");
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  mqttEmqx.begin(EMQX_HOST, EMQX_PORT, tlsEmqx);
  // keepAlive=60s (tolerante a la velocidad <100% de Wokwi), cleanSession=true, timeout=5000ms (TLS)
  mqttEmqx.setOptions(60, true, 5000);
  mqttEmqx.onMessage(onMqttMessage);
}

void loop() {
  if (mqttEmqx.connected()) {
    mqttEmqx.loop();
  }

  if (!mqttEmqx.connected()) {
    if (gWasMqttConnected) {
      gWasMqttConnected = false;
      Serial.printf("[MQTT] Desconectado (lastError=%d, returnCode=%d, uptime=%lus)\n",
                    mqttEmqx.lastError(), mqttEmqx.returnCode(), millis() / 1000UL);
      tlsEmqx.stop();
    }
    ensureNetworkAndMqtt();
  }

  updateFeedButton();
  updateBuzzer();
  updateLcdDisplay();

  delay(10);
}
