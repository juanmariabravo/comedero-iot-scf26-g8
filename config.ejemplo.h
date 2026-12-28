#pragma once

// --- Red Wi-Fi (en Wokwi se usa "Wokwi-GUEST" sin contraseña) ---
static const char* WIFI_SSID = "Wokwi-GUEST";
static const char* WIFI_PASS = "PLACEHOLDER_SECRET_WIFI_PASSWORD";

// --- Bróker MQTT principal: EMQX Cloud Serverless (TLS 8883) ---
static const char* EMQX_HOST      = "PLACEHOLDER_ENDPOINT_EMQX_HOST";  
static const int   EMQX_PORT      = 8883;
static const char* EMQX_USER      = "PLACEHOLDER_CREDENTIAL_EMQX_USER";
static const char* EMQX_PASS      = "PLACEHOLDER_SECRET_EMQX_PASSWORD";
static const char* EMQX_CLIENT_ID = "PLACEHOLDER_ID_EMQX_CLIENT_ID";   

// --- Topics MQTT (EMQX Cloud Serverless) ---
static const char* TOPIC_TELEMETRY = "uclm/scf26/g8/telemetry";
static const char* TOPIC_ALERTS    = "uclm/scf26/g8/alerts";
static const char* TOPIC_CMD       = "uclm/scf26/g8/cmd";
static const char* TOPIC_STATUS    = "uclm/scf26/g8/status";

// --- Certificado CA raíz TLS (EMQX) ---
static const char* EMQX_ROOT_CA = R"EOF(
-----BEGIN CERTIFICATE-----
PLACEHOLDER_CERT_EMQX_ROOT_CA_PEM
-----END CERTIFICATE-----
)EOF";

// --- Ampliación opcional: Blynk.Cloud (MQTT sobre TLS 8883) ---
static const char* BLYNK_HOST      = "lon1.blynk.cloud";
static const int   BLYNK_PORT      = 8883;
static const char* BLYNK_USER      = "device";
static const char* BLYNK_TOKEN     = "PLACEHOLDER_SECRET_BLYNK_AUTH_TOKEN";
static const char* BLYNK_CLIENT_ID = "PLACEHOLDER_ID_BLYNK_CLIENT_ID";       

static const char* BLYNK_ROOT_CA = R"EOF(
-----BEGIN CERTIFICATE-----
PLACEHOLDER_CERT_BLYNK_ROOT_CA_PEM
-----END CERTIFICATE-----
)EOF";