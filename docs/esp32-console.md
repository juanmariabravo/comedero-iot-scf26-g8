# Diseño e Implementación del Nodo `ESP32-Console` (HMI) y Simulación en Wokwi

Documentación técnica del segundo nodo del sistema **Comedero IoT (SCF26 — Grupo 8)** correspondiente al **Entregable 5 (Miembro 2: Firmware ESP32-Console HMI + Wokwi)**.

---

## 1. Propósito del nodo y criterios de rúbrica cubiertos

El nodo **`ESP32-Console`** actúa como interfaz hombre-máquina (**HMI**) física y remota del comedero inteligente, cooperando de forma desacoplada con **`ESP32-Feeder`** a través del bróker **EMQX Cloud Serverless** mediante **MQTT sobre TLS (puerto 8883)**.

| Criterio de la rúbrica | Cómo lo asegura `ESP32-Console` |
| --- | --- |
| **Alcance y complejidad (varios nodos cooperando)** | Dos placas ESP32 independientes (`ESP32-Feeder` y `ESP32-Console`) simuladas en paralelo en Wokwi, comunicadas mediante topics MQTT con `Client ID` propios y separación de responsabilidades (actuación/control frente a supervisión/HMI). |
| **Órdenes remotas (reflejar solo estado confirmado)** | Al pulsar `FEED`, la Consola publica la orden JSON en `uclm/scf26/g8/cmd` (QoS 1, `retain=false`) y **nunca asume** que la dispensación ha comenzado o finalizado. Únicamente muestra `CMD->ESPERA CONF` hasta recibir confirmación explícita en `uclm/scf26/g8/telemetry` (correlacionada por `cmd_id`) o una alerta en `uclm/scf26/g8/alerts`. |
| **Informe (diseño final del nodo)** | Tabla de pines justificada, diagrama de flujo HMI, esquema completo multi-nodo en Wokwi, contrato MQTT (manejo de `retain` y alerta `COMEDERO OFFLINE` vía LWT) y guía reproducible de pruebas. |

---

## 2. Diseño hardware y tabla de pines (`ESP32-Console`)

El circuito de la Consola se basa en una placa **`ESP32 DevKitC V4`** (`board-esp32-devkit-c-v4` en Wokwi) con tres periféricos HMI:

1. **Display LCD 16x2 I2C (`0x27`)** (`wokwi-lcd1602`, adaptador PCF8574): muestra el nivel confirmado de tolva, el estado de la FSM del Feeder, el resultado de la última dispensación y las alertas críticas u `OFFLINE`.
2. **Pulsador `FEED`** (`wokwi-pushbutton`, color verde, atajo de teclado `F` en Wokwi): dispara manualmente una orden remota `FEED` con antirrebote (*debounce*) software de `50 ms` y protección *cooldown* de `2 s`.
3. **Zumbador piezoeléctrico** (`wokwi-buzzer`): emite avisos acústicos no bloqueantes diferenciados por evento y severidad.

### Tabla de pines de la Consola

| Señal / Periférico | Pin ESP32 | Dirección / Modo | Función en el nodo |
| --- | --- | --- | --- |
| `PIN_I2C_SDA` (LCD 16x2 `0x27`) | **GPIO 21** | Bus I2C (`SDA`) | Datos I2C hacia el display LCD 16x2 (PCF8574, dirección `0x27`). |
| `PIN_I2C_SCL` (LCD 16x2 `0x27`) | **GPIO 22** | Bus I2C (`SCL`) | Reloj I2C para actualización sin parpadeo del estado confirmado. |
| `PIN_BTN_FEED` (Pulsador `FEED`) | **GPIO 27** | Entrada digital (`INPUT_PULLUP`) | Disparo manual de orden remota `FEED` (activo en `LOW`, debounce `50 ms`). |
| `PIN_BUZZER` (Zumbador alarmas) | **GPIO 26** | Salida PWM / `tone()` | Patrones acústicos: confirmación, `SIN_PIENSO`, `ATASCO` y LWT `OFFLINE`. |
| Alimentación LCD (`VCC` / `GND`) | **5V / GND.2** | Alimentación | Alimentación 5V y masa del módulo LCD 16x2 I2C. |
| Masa periféricos (`GND`) | **GND.1** | Referencia `GND` | Masa común para pulsador `FEED` (pin `2.r`) y zumbador (pin `1`, negativo). |

![Tabla de pines de ESP32-Console](diagramas/console_tabla_pines.png)

### Criterios de selección de pines

- **GPIO 21 / GPIO 22**: pines I2C hardware por defecto del ESP32, evitando remapeos innecesarios y manteniendo el cableado corto hacia el LCD a la derecha de la placa.
- **GPIO 27 y GPIO 26**: GPIOs seguros de propósito general en el lateral izquierdo de la DevKitC V4; disponen de resistencia *pull-up* interna (a diferencia de los pines solo-entrada `GPIO 34–39`), no interfieren con el arranque (*strapping pins* `0, 2, 12, 15`) ni con la memoria flash interna (`GPIO 6–11`).

---

## 3. Arquitectura del firmware y lógica HMI

El firmware se encuentra en [`esp32-console/esp32-console.ino`](../esp32-console/esp32-console.ino) y sus dependencias Wokwi en [`esp32-console/libraries.txt`](../esp32-console/libraries.txt) (`MQTT`, `ArduinoJson`, `LiquidCrystal I2C`).

![Arquitectura y flujo HMI de ESP32-Console](diagramas/console_hmi_flujo.png)

### 3.1. Principio de «reflejar solo estado confirmado»

1. Cuando el usuario pulsa **`FEED`** y se supera el antirrebote (`50 ms`), la Consola valida que:
   - Existe conexión MQTT activa con EMQX.
   - El comedero no está marcado como `OFFLINE` vía LWT.
   - No hay otra orden pendiente de confirmación ni está activo el *cooldown* de `2 s`.
2. Se genera un `cmd_id` único (`con-<secuencia>-<segundos>`, siempre `< 24` bytes para ajustarse al buffer `char cmd_id[24]` del Feeder) y se publica en `uclm/scf26/g8/cmd` con **QoS 1** y **`retain = false`**:
   ```json
   {
     "accion": "FEED",
     "cmd_id": "con-1-42",
     "duracion_s": 4,
     "ttl_s": 15
   }
   ```
3. Inmediatamente tras publicar, el LCD **mantiene intacto el último `tolva_pct` confirmado** y muestra únicamente `CMD->ESPERA CONF` en la fila inferior, acompañado de un único pitido corto táctil (`PATTERN_CMD_SENT`).
4. Solo cuando **`ESP32-Feeder`** publica una actualización en `uclm/scf26/g8/telemetry` con el estado real (`DISPENSANDO`, `OK` o `RECHAZADA_*`) o una alerta en `uclm/scf26/g8/alerts`, la Consola actualiza la pantalla y emite la confirmación acústica correspondiente.
5. Si transcurren **`16 s`** (`CMD_TTL_S = 15 s` + `1 s` de margen de red) sin confirmación del Feeder, la Consola descarta la espera, muestra `CMD SIN CONFIRM.` durante `4 s` y emite un tono grave de aviso.

### 3.2. Prioridad de vistas en el LCD 16x2 (buffer sin parpadeo)

El renderizador mantiene un caché de las dos líneas de 16 caracteres (`gLcdPrevLine0`, `gLcdPrevLine1`) y solo transmite por I2C cuando el contenido real cambia. Las pantallas siguen un orden estricto de prioridad:

| Prioridad | Condición confirmada | Fila 0 (16 chars) | Fila 1 (16 chars) |
| :---: | --- | --- | --- |
| **0** | Sin configuración / Wi-Fi / MQTT | `CONFIG PENDIENTE` / `WIFI OK` | `REVISA config.h` / `RECONECT. MQTT` |
| **1** | **LWT `online: false`** (`status`) | `COMEDERO OFFLINE` | Alterna `LWT: LWT_TIMEOUT` y `ULT.TOLVA: XX%` |
| **2** | **Alerta crítica `ATASCO`** | `!ALERTA: ATASCO` | Alterna `TOLVA: XX% CRIT` y `REVISAR COMEDERO` |
| **3** | **Alerta alta `SIN_PIENSO` (< 15 %)** | `!SIN PIENSO XX%` | Alterna `NIVEL BAJO <15%` y `REPONER TOLVA` |
| **4** | **Dispensación confirmada** | `TOLVA: XX% [ON]` | `EST: DISPENSANDO` / `EST: VERIFICANDO` |
| **5** | **Espera normal / orden en tránsito** | `TOLVA: XX% [ON]` | `CMD->ESPERA CONF` / `ESPERA \| DISP:OK` / `RECH: ...` |

### 3.3. Patrones acústicos no bloqueantes del zumbador (`GPIO 26`)

El gestor `BuzzerManager` se ejecuta con temporización por `millis()` + `tone()` / `noTone()` sin utilizar `delay()`, por lo que nunca bloquea `mqttEmqx.loop()` ni el muestreo del pulsador:

| Patrón | Evento disparador | Secuencia acústica |
| --- | --- | --- |
| `PATTERN_CMD_SENT` | Pulsación válida de `FEED` publicada en `cmd` | 1 pitido corto (`1200 Hz`, `60 ms`) |
| `PATTERN_CMD_CONFIRMED` | Telemetría del Feeder confirma `ultima_disp: "OK"` para nuestro `cmd_id` | 2 tonos ascendentes (`1500 Hz` -> `2000 Hz`) |
| `PATTERN_BLOCKED` | Pulsación bloqueada (`OFFLINE` / sin MQTT / timeout sin confirmación) | 1 tono grave (`420 Hz`, `220 ms`) |
| `PATTERN_ALERT_HIGH` | Alerta `SIN_PIENSO` (severidad `ALTA`) o rechazo por nivel bajo | 2 pitidos medios (`1800 Hz` × 2) |
| `PATTERN_ALERT_CRITICAL` | Alerta `ATASCO` (severidad `CRITICA`) | 3 pitidos rápidos agudos (`2400 Hz` × 3) |
| `PATTERN_OFFLINE` | Recepción de LWT `{"online":false}` en `status` | 2 tonos descendentes (`950 Hz` -> `600 Hz`) |
| `PATTERN_RECOVERED` | El Feeder vuelve a publicar `{"online":true}` | 2 tonos suaves ascendentes (`1100 Hz` -> `1650 Hz`) |

Mientras persista una condición de fallo (`COMEDERO OFFLINE`, `ATASCO` o `SIN_PIENSO`), se emite un recordatorio periódico cada `12 s` y el zumbador se silencia automáticamente en cuanto el Feeder confirma recuperación.

---

## 4. Contrato MQTT/TLS, `retain` y LWT (`COMEDERO OFFLINE`)

La Consola se suscribe a los tres topics de estado/eventos publicados por el Feeder y solo publica en el topic de órdenes, manteniendo compatibilidad exacta con `esp32-feeder/esp32-feeder.ino` y con las reglas ACL de EMQX:

| Topic | Dirección (Consola) | QoS | `retain` | Payload JSON esperado / enviado |
| --- | :---: | :---: | :---: | --- |
| `uclm/scf26/g8/status` | **SUB** | 1 | Sí (del Feeder) | `{"online":true}` o LWT `{"online":false,"motivo":"LWT_TIMEOUT"}` |
| `uclm/scf26/g8/telemetry` | **SUB** | 1 | Sí (del Feeder) | `{"tolva_pct":85,"estado":"ESPERA","ultima_disp":"OK","cmd_id":"...","ts":123}` |
| `uclm/scf26/g8/alerts` | **SUB** | 1 | No | `{"tipo":"SIN_PIENSO"\|"ATASCO","severidad":"ALTA"\|"CRITICA","tolva_pct":10,"detalle":"...","ts":123}` |
| `uclm/scf26/g8/cmd` | **PUB** | 1 | **No** | `{"accion":"FEED","cmd_id":"con-1-42","duracion_s":4,"ttl_s":15}` |

### Manejo de `retain` y LWT

- **Arranque y reconexión (`retain`)**: al suscribirse a `status` y `telemetry`, EMQX entrega de inmediato los últimos mensajes retenidos. Si el Feeder ya estaba conectado, la Consola muestra el nivel real de tolva al instante; si el Feeder estaba caído, el `status` retenido con `{"online":false,"motivo":"LWT_TIMEOUT"}` dispara inmediatamente la pantalla **`COMEDERO OFFLINE`** y la alarma acústica sin esperar al siguiente ciclo de telemetría.
- **Protección del LWT**: `ESP32-Console` **no** configura LWT sobre `uclm/scf26/g8/status` ni publica en él, evitando pisar el estado de presencia del comedero si se reinicia la Consola.
- **Identidad única en EMQX (`config.h`)**: el archivo `config.h` local (excluido por `.gitignore`, creado a partir de `config.ejemplo.h`) debe definir un `EMQX_CLIENT_ID` **distinto** en cada placa para que el bróker no expulse a una de las sesiones al conectarse la otra:
  - Nodo Feeder: `EMQX_CLIENT_ID = "scf26-g8-feeder"`
  - Nodo Consola: `EMQX_CLIENT_ID = "scf26-g8-console"`

---

## 5. Montaje completo en Wokwi (ambos nodos) y guía de simulación

En Wokwi cada proyecto compila un único *sketch* `.ino` sobre un microcontrolador. Por ello, el circuito completo multi-nodo se simula ejecutando **dos pestañas/proyectos de Wokwi en paralelo** conectados al mismo clúster de **EMQX Cloud Serverless** mediante `Wokwi-GUEST`:

![Esquema completo multi-nodo en Wokwi](diagramas/wokwi_circuito_completo.png)

### Pasos para montar y ejecutar ambos nodos en Wokwi

1. **Instancia Wokwi #1 (`ESP32-Feeder`)**:
   - Crear proyecto ESP32 en [wokwi.com](https://wokwi.com).
   - Cargar `esp32-feeder/esp32-feeder.ino`, `esp32-feeder/diagram.json` y `esp32-feeder/libraries.txt`.
   - Añadir la pestaña `config.h` a partir de `config.ejemplo.h` con `WIFI_SSID = "Wokwi-GUEST"`, `WIFI_PASS = ""`, credenciales reales de EMQX y `EMQX_CLIENT_ID = "scf26-g8-feeder"`.
2. **Instancia Wokwi #2 (`ESP32-Console`)**:
   - Abrir un segundo proyecto ESP32 en otra ventana/pestaña de [wokwi.com](https://wokwi.com).
   - Cargar [`esp32-console/esp32-console.ino`](../esp32-console/esp32-console.ino), [`esp32-console/diagram.json`](../esp32-console/diagram.json) y [`esp32-console/libraries.txt`](../esp32-console/libraries.txt).
   - Añadir la pestaña `config.h` con los mismos datos de EMQX pero con **`EMQX_CLIENT_ID = "scf26-g8-console"`** (y usuario/clave ACL de Consola si se separan por rol).
3. **Arranque y captura limpia**:
   - Iniciar primero la simulación de `ESP32-Feeder` y después `ESP32-Console` (o en orden inverso para comprobar la entrega de mensajes `retain`).
   - Colocar ambas ventanas de Wokwi lado a lado junto con EMQX/Blynk para capturar la vista limpia de la simulación en ejecución y grabar los vídeos de casos de uso.
   - Una vez guardado el proyecto de la Consola en Wokwi, sustituir la URL de referencia en [`esp32-console/wokwi-project.txt`](../esp32-console/wokwi-project.txt).

### Verificación de casos de uso con la Consola

| Caso de uso | Acción en Wokwi | Comportamiento esperado en `ESP32-Console` |
| --- | --- | --- |
| **CU1 / CU2 (Dispensación normal + orden remota)** | Tolva en HC-SR04 a distancia baja (ej. `15 cm` -> ~`71 %`). Pulsar botón verde **`FEED`** (o tecla `F`). Bajar el nivel en HC-SR04 mientras el servo está a `90°`. | 1) Pitido corto y LCD muestra `CMD->ESPERA CONF` (sin falsear `OK`).<br>2) Al recibir telemetría del Feeder: `EST: DISPENSANDO`.<br>3) Al finalizar con descenso confirmado: nuevo `%`, `ESPERA \| DISP:OK` y doble pitido ascendente. |
| **CU3a (Tolva `< 15 %`, `SIN_PIENSO`)** | Ajustar HC-SR04 a `>= 35 cm` (`< 15 %`) y pulsar `FEED`. | Feeder rechaza la orden y publica alerta `SIN_PIENSO`. Consola muestra `!SIN PIENSO XX%` / `NIVEL BAJO <15%` y emite 2 pitidos medios. |
| **CU3b (Atasco mecánico, `ATASCO`)** | Con tolva `>= 15 %`, pulsar `FEED` y **no modificar** la distancia del HC-SR04 durante los `4 s` de apertura del servo. | Feeder detecta ausencia de descenso y publica alerta crítica `ATASCO`. Consola muestra `!ALERTA: ATASCO` / `REVISAR COMEDERO` y emite 3 pitidos agudos rápidos. |
| **CU5 (Corte de red / LWT `COMEDERO OFFLINE`)** | Detener la simulación de `ESP32-Feeder` (o desconectar su red) manteniendo activa `ESP32-Console`. | Al expirar el *keepalive* en EMQX, el bróker entrega el LWT `{"online":false,"motivo":"LWT_TIMEOUT"}`. Consola muestra **`COMEDERO OFFLINE`**, emite alarma descendente y bloquea nuevas pulsaciones de `FEED`. Al reiniciar el Feeder, recibe `{"online":true}` y restaura la vista normal con el último `retain`. |
