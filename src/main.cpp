// MAIN ORIGINAL:   Monitor de postura y carga - ESP32 - ARQUITECTURA DE 3 NODOS
//   Esclavo TORSO   : MPU6050 + FSR sacro (GPIO34)
//   Esclavo PIERNAS : FSR talon izq. (GPIO34) + FSR talon der. (GPIO35)
//   Maestro         : buzzer (GPIO26) + LED con 220 ohm (GPIO27)
//
// Menu por el monitor serie (115200). En cualquier modo, 'm' = volver al menu.
//   1) Lectura simultanea de los tres pines de FSR (calibracion)
//   2) MPU6050 y clasificacion de postura
//   3) Prueba WiFi + MQTT
//   4) ESCLAVO TORSO
//   5) ESCLAVO PIERNAS
//   6) MAESTRO
//   7) Medir offset del ADC y guardarlo EN ESA PLACA ('g' para guardar)
// Los modos 4, 5 y 6 quedan guardados: la placa arranca sola en ese rol 3 s
// despues de encender (escribe 'm' en esos 3 s para cancelar).
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "secretos.h"

// =====================================================================
//  CONFIGURACION
// =====================================================================
const char*    WIFI_SSID = WIFI_SSID_DEF;
const char*    WIFI_PASS = WIFI_PASS_DEF;
const char*    MQTT_HOST = MQTT_HOST_DEF;
const uint16_t MQTT_PORT = 1883;

// Pines
const int PIN_FSR[3] = {34, 35, 32}; // torso usa [0]; piernas usa [0] y [1]
// Qué posición de PIN_FSR usa cada esclavo (0 = GPIO34, 1 = GPIO35, 2 = GPIO32)
const int IDX_TORSO[1]   = {0};     // sacro: GPIO34
const int IDX_PIERNAS[2] = {1, 2};  // talón izq.: GPIO35, talón der.: GPIO32
const int SDA_PIN    = 21;
const int SCL_PIN    = 22;
const int PIN_BUZZER = 26;
const int PIN_LED    = 27;

const float OFFSET_DEFECTO_MV = 142; // cada placa guarda su propio offset (modo 7)

// MPU6050
const uint8_t MPU_ADDR         = 0x69;
const float   SIGNO_ROLL       = 1.0;
const float   ROLL_SUPINO_MAX  = 20.0;
const float   ROLL_LATERAL_MAX = 135.0;
const float   ALFA             = 0.2;
// Offsets del acelerómetro (en g), medidos en reposo y boca arriba
const float OFF_AX = -0.08;
const float OFF_AY = -0.02;
const float OFF_AZ = -0.01;

// Maestro. Zonas: 0 = sacro, 1 = talon izq., 2 = talon der.
const bool  BUZZER_ACTIVO_EN_LOW = false;
const float UMBRAL_CONTACTO_MV[3] = {150, 150, 80};
const unsigned long UMBRAL_S_DEFECTO   = 120;
const unsigned long T_CAMBIO_S_DEFECTO = 10;
const unsigned long TIMEOUT_ENLACE_MS  = 10000;

// Topicos MQTT
const char* TOPICO_TEST       = "monitor/test";
const char* T_TORSO_DATOS     = "monitor/torso/datos";
const char* T_TORSO_ESTADO    = "monitor/torso/estado";
const char* T_PIERNAS_DATOS   = "monitor/piernas/datos";
const char* T_PIERNAS_ESTADO  = "monitor/piernas/estado";
const char* T_ESTADO          = "monitor/maestro/estado";
const char* T_CONEXION        = "monitor/maestro/conexion";
const char* T_CFG_UMBRAL      = "monitor/config/umbral_s";
const char* T_CFG_CAMBIO      = "monitor/config/t_cambio_s";

// =====================================================================
//  GLOBALES
// =====================================================================
enum Modo { MENU, FSR, MPU, MQTT_TEST, TORSO, PIERNAS, MAESTRO, OFFSET };
Modo modo = MENU;

WiFiClient   wifi;
PubSubClient mqtt(wifi);
Preferences  prefs;

float offsetMv[3] = {OFFSET_DEFECTO_MV, OFFSET_DEFECTO_MV, OFFSET_DEFECTO_MV};
const char* CLAVE_OFFSET[3] = {"off0", "off1", "off2"};

float rollFiltrado = 0;
bool  mpuOk = false;
bool  wireIniciado = false;

// =====================================================================
//  FUNCIONES COMUNES
// =====================================================================
const char* clasificar(float r) {
  r *= SIGNO_ROLL;
  if (fabsf(r) < ROLL_SUPINO_MAX) return "SUPINO";
  if (r >= ROLL_SUPINO_MAX && r <= ROLL_LATERAL_MAX) return "LATERAL_DER";
  if (r <= -ROLL_SUPINO_MAX && r >= -ROLL_LATERAL_MAX) return "LATERAL_IZQ";
  return "INDETERMINADO";
}

// ---------- MPU6050 ----------
bool despertarMpu() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  return Wire.endTransmission(true) == 0;
}

void iniciarMpu() {
  if (!wireIniciado) {
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setTimeOut(50);
    wireIniciado = true;
  }
  if (!despertarMpu()) {
    Serial.println("MPU6050 no encontrado");
  }
  rollFiltrado = 0;
}

bool leerAccel(float &ax, float &ay, float &az) {
  static uint8_t fallos = 0;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  bool ok = (Wire.endTransmission(false) == 0) &&
            (Wire.requestFrom((int)MPU_ADDR, 6) == 6);

  if (ok) {
    int16_t v[3];
    for (int i = 0; i < 3; i++) {
      uint8_t hi = Wire.read();
      uint8_t lo = Wire.read();
      v[i] = (int16_t)((hi << 8) | lo);
    }
    // Todo en cero = sensor dormido o reiniciado
    if (v[0] == 0 && v[1] == 0 && v[2] == 0) {
      ok = false;
    } else {
      ax = v[0] / 16384.0f - OFF_AX;
      ay = v[1] / 16384.0f - OFF_AY;
      az = v[2] / 16384.0f - OFF_AZ;
    }
  }

  if (ok) {
    fallos = 0;
    return true;
  }

  // 5 fallos seguidos: reiniciar el bus I2C y despertar el sensor
  if (++fallos >= 5) {
    fallos = 0;
    Wire.end();
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setTimeOut(50);
    despertarMpu();
    Serial.println("MPU reiniciado");
  }
  return false;
}

bool actualizarRoll() {
  float ax, ay, az;
  mpuOk = leerAccel(ax, ay, az);
  if (mpuOk) {
    float r = atan2f(ay, az) * 180.0f / PI;
    rollFiltrado = (1 - ALFA) * rollFiltrado + ALFA * r;
  }
  return mpuOk;
}

// ---------- ADC / FSR ----------
float leerMv(int pin, float offset, int muestras) {
  uint32_t suma = 0;
  for (int k = 0; k < muestras; k++) {
    suma += analogReadMilliVolts(pin);
    delay(1);
  }
  float mv = (suma / (float)muestras) - offset;
  return mv < 0 ? 0 : mv;
}

float leerFsrMv(int i, int muestras) {
  return leerMv(PIN_FSR[i], offsetMv[i], muestras);
}

void configurarADC() {
  analogReadResolution(12);
  for (int i = 0; i < 3; i++) {
    analogSetPinAttenuation(PIN_FSR[i], ADC_11db);
  }
}

void cargarOffsets() {
  for (int i = 0; i < 3; i++) {
    offsetMv[i] = prefs.getFloat(CLAVE_OFFSET[i], OFFSET_DEFECTO_MV);
  }
}

// ---------- WiFi / MQTT ----------
void wifiIniciar() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void mantenerConexion(const char* id, const char* willTopic,
                      const char* willMsg, void (*alConectar)()) {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long tWifi = 0;
    if (millis() - tWifi > 10000) {
      tWifi = millis();
      Serial.printf("WiFi no conectado (estado=%d). Reintentando...\n", WiFi.status());
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }

  if (!mqtt.connected()) {
    static unsigned long tMqtt = 0;
    if (millis() - tMqtt > 3000) {
      tMqtt = millis();
      bool ok = willTopic ?
        mqtt.connect(id, nullptr, nullptr, willTopic, 0, true, willMsg) :
        mqtt.connect(id);
      if (ok) {
        Serial.print("WiFi OK, IP: ");
        Serial.print(WiFi.localIP());
        Serial.println(" | MQTT conectado");
        alConectar();
      } else {
        Serial.printf("Fallo MQTT, rc=%d\n", mqtt.state());
      }
    }
  }
}

void ignorarMensajes(char* topic, byte* payload, unsigned int len) {}

// =====================================================================
//  MODO 1: LECTURA DE LOS TRES PINES DE FSR
// =====================================================================
void fsrIniciar() {
  configurarADC();
  Serial.println("ms,GPIO34_mV,GPIO34_ADC,GPIO35_mV,GPIO35_ADC,GPIO32_mV,GPIO32_ADC");
  Serial.println("ADC cercano a 4095 = posible saturacion");
}

void fsrLoop() {
  static unsigned long t = 0;
  if (millis() - t < 500) return;
  t = millis();

  int adc[3] = {0, 0, 0};
  int mvLec[3] = {0, 0, 0};
  for (int i = 0; i < 3; i++) {
    long sumaADC = 0, sumaMV = 0;
    for (int k = 0; k < 20; k++) {
      sumaADC += analogRead(PIN_FSR[i]);
      sumaMV += analogReadMilliVolts(PIN_FSR[i]);
      delay(2);
    }
    adc[i] = sumaADC / 20;
    mvLec[i] = sumaMV / 20;
  }

  Serial.printf("%lu,%d,%d,%d,%d,%d,%d", millis(),
                mvLec[0], adc[0], mvLec[1], adc[1], mvLec[2], adc[2]);
  for (int i = 0; i < 3; i++) {
    if (adc[i] >= 4000) Serial.printf(",SATURACION_GPIO%d", PIN_FSR[i]);
  }
  Serial.println();
}

// =====================================================================
//  MODO 2: MPU6050
// =====================================================================
void mpuIniciarModo() {
  iniciarMpu();
  Serial.println("ax,ay,az,roll,postura");
}

void mpuLoop() {
  static unsigned long t = 0;
  if (millis() - t < 20) return;
  t = millis();

  static int contador = 0;
  float ax, ay, az;
  if (!leerAccel(ax, ay, az)) {
    if (++contador % 25 == 0) Serial.println("error de lectura I2C");
    return;
  }

  float r = atan2f(ay, az) * 180.0f / PI;
  rollFiltrado = (1 - ALFA) * rollFiltrado + ALFA * r;

  if (++contador % 5 == 0) {
    Serial.printf("%.2f,%.2f,%.2f,%.1f,%s\n", ax, ay, az,
                  rollFiltrado * SIGNO_ROLL, clasificar(rollFiltrado));
  }
}

// =====================================================================
//  MODO 3: PRUEBA MQTT
// =====================================================================
String testId;

void testRecibir(char* topic, byte* payload, unsigned int len) {
  Serial.print("Recibido en ");
  Serial.print(topic);
  Serial.print(": ");
  Serial.write(payload, len);
  Serial.println();
}

void testAlConectar() {
  mqtt.subscribe(TOPICO_TEST);
}

void testIniciar() {
  testId = "esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks();
  Serial.printf("Redes encontradas: %d\n", n);
  for (int i = 0; i < n; i++) {
    Serial.printf(" - '%s' (%d dBm)\n", WiFi.SSID(i).c_str(), WiFi.RSSI(i));
  }
  Serial.printf("Buscando: '%s'\n", WIFI_SSID);
  wifiIniciar();
  mqtt.setCallback(testRecibir);
}

void testLoop() {
  mantenerConexion(testId.c_str(), nullptr, nullptr, testAlConectar);
  mqtt.loop();

  static unsigned long t = 0;
  if (mqtt.connected() && millis() - t > 2000) {
    t = millis();
    String msg = testId + " ping " + String(millis() / 1000);
    mqtt.publish(TOPICO_TEST, msg.c_str());
  }
}

// =====================================================================
//  MODOS 4 y 5: ESCLAVOS (TORSO y PIERNAS)
// =====================================================================
const char* esId = "";
const char* esTopicoDatos = "";
const char* esTopicoEstado = "";
bool esConMpu = false;
int  esNFsr = 0;

void esclavoAlConectar() {
  mqtt.publish(esTopicoEstado, "online", true);
}

void esclavoIniciar(Modo m) {
  if (m == TORSO) {
    esId = "esp32-torso";
    esTopicoDatos = T_TORSO_DATOS;
    esTopicoEstado = T_TORSO_ESTADO;
    esConMpu = true;
    esNFsr = 1; // sacro = GPIO34
  } else {
    esId = "esp32-piernas";
    esTopicoDatos = T_PIERNAS_DATOS;
    esTopicoEstado = T_PIERNAS_ESTADO;
    esConMpu = false;
    esNFsr = 2; // talon izq. = GPIO34, talon der. = GPIO35
  }
  configurarADC();
  if (esConMpu) iniciarMpu();
  wifiIniciar();
  mqtt.setCallback(ignorarMensajes);
}

void esclavoPublicar() {
  JsonDocument doc;
  if (esConMpu) {
    doc["roll"] = roundf(rollFiltrado * 10) / 10.0f;
    doc["mpu_ok"] = mpuOk;
  }
  JsonArray mvA = doc["mv"].to<JsonArray>();
  JsonArray sat = doc["sat"].to<JsonArray>();
  const int* idx = esConMpu ? IDX_TORSO : IDX_PIERNAS;
  for (int i = 0; i < esNFsr; i++) {
  int adc = analogRead(PIN_FSR[idx[i]]);
  mvA.add((int)leerFsrMv(idx[i], 20));
  sat.add(adc >= 4000);
  }

  char buf[200];
  serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(esTopicoDatos, buf);
  Serial.println(buf);
}

void esclavoLoop() {
  mantenerConexion(esId, esTopicoEstado, "offline", esclavoAlConectar);
  mqtt.loop();

  if (esConMpu) {
    static unsigned long tMpu = 0;
    if (millis() - tMpu >= 20) {
      tMpu = millis();
      actualizarRoll();
    }
  }

  static unsigned long tPub = 0;
  if (millis() - tPub >= 1000) {
    tPub = millis();
    if (mqtt.connected()) esclavoPublicar();
    else Serial.println("Esperando conexion MQTT...");
  }
}

// =====================================================================
//  MODO 6: MAESTRO
// =====================================================================
const uint8_t NIVEL_ON  = BUZZER_ACTIVO_EN_LOW ? LOW : HIGH;
const uint8_t NIVEL_OFF = BUZZER_ACTIVO_EN_LOW ? HIGH : LOW;

unsigned long umbralS  = UMBRAL_S_DEFECTO;
unsigned long tCambioS = T_CAMBIO_S_DEFECTO;

float rollRx = 0;
float mv[3] = {0, 0, 0}; // 0 sacro, 1 talon izq., 2 talon der.

bool hayTorso = false, torsoOnline = false;
bool hayPiernas = false, piernasOnline = false;
unsigned long ultimoTorso = 0, ultimoPiernas = 0;
bool enlaceTorso = false, enlacePiernas = false;

const char*   postActual    = "---";
const char*   postCandidata = "---";
unsigned long tCandidata = 0;
unsigned long tInicioPostura = 0;

unsigned long inicioContacto[3] = {0, 0, 0};
unsigned long ultimoContacto[3] = {0, 0, 0};
unsigned long tZonaS[3] = {0, 0, 0};

bool alerta = false;

void maestroRecibir(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, T_TORSO_DATOS) == 0) {
    JsonDocument doc;
    if (deserializeJson(doc, payload, len)) return;
    bool mpuBueno = doc["mpu_ok"] | true;
    if (mpuBueno) rollRx = doc["roll"] | 0.0f;
    mv[0] = doc["mv"][0] | 0.0f;
    hayTorso = true;
    ultimoTorso = millis();

  } else if (strcmp(topic, T_PIERNAS_DATOS) == 0) {
    JsonDocument doc;
    if (deserializeJson(doc, payload, len)) return;
    mv[1] = doc["mv"][0] | 0.0f;
    mv[2] = doc["mv"][1] | 0.0f;
    hayPiernas = true;
    ultimoPiernas = millis();

  } else if (strcmp(topic, T_TORSO_ESTADO) == 0) {
    torsoOnline = (len == 6 && memcmp(payload, "online", 6) == 0);

  } else if (strcmp(topic, T_PIERNAS_ESTADO) == 0) {
    piernasOnline = (len == 6 && memcmp(payload, "online", 6) == 0);

  } else {
    char tmp[16];
    unsigned int n = len < 15 ? len : 15;
    memcpy(tmp, payload, n);
    tmp[n] = 0;
    long v = atol(tmp);
    if (v <= 0) return;
    if (strcmp(topic, T_CFG_UMBRAL) == 0) umbralS = v;
    if (strcmp(topic, T_CFG_CAMBIO) == 0) tCambioS = v;
  }
}

void maestroAlConectar() {
  mqtt.publish(T_CONEXION, "online", true);
  mqtt.subscribe(T_TORSO_DATOS);
  mqtt.subscribe(T_TORSO_ESTADO);
  mqtt.subscribe(T_PIERNAS_DATOS);
  mqtt.subscribe(T_PIERNAS_ESTADO);
  mqtt.subscribe(T_CFG_UMBRAL);
  mqtt.subscribe(T_CFG_CAMBIO);
}

void maestroIniciar() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, NIVEL_OFF);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  umbralS = UMBRAL_S_DEFECTO;
  tCambioS = T_CAMBIO_S_DEFECTO;
  rollRx = 0;
  for (int i = 0; i < 3; i++) {
    mv[i] = 0;
    inicioContacto[i] = 0;
    ultimoContacto[i] = 0;
    tZonaS[i] = 0;
  }
  hayTorso = torsoOnline = hayPiernas = piernasOnline = false;
  enlaceTorso = enlacePiernas = false;
  postActual = "---";
  postCandidata = "---";
  alerta = false;

  wifiIniciar();
  mqtt.setCallback(maestroRecibir);
}

void maestroLogica(unsigned long ahora) {
  enlaceTorso = hayTorso && torsoOnline && (ahora - ultimoTorso < TIMEOUT_ENLACE_MS);
  enlacePiernas = hayPiernas && piernasOnline && (ahora - ultimoPiernas < TIMEOUT_ENLACE_MS);

  // Postura con antirrebote (solo si el torso esta enlazado)
  if (!enlaceTorso) {
    postActual = "---";    // al reconectar, el conteo empieza de nuevo
    postCandidata = "---";
  } else {
    const char* p = clasificar(rollRx);
    if (strcmp(postActual, "---") == 0) {
      postActual = p;
      postCandidata = p;
      tCandidata = ahora;
      tInicioPostura = ahora;
    }
    if (strcmp(p, postCandidata) != 0) {
      postCandidata = p;
      tCandidata = ahora;
    }
    if (strcmp(postCandidata, postActual) != 0 &&
        ahora - tCandidata >= tCambioS * 1000UL) {
      postActual = postCandidata;
      tInicioPostura = ahora;
    }
  }

  // Tiempo continuo de contacto por zona (0 sacro viene del torso; 1 y 2 de piernas)
  for (int i = 0; i < 3; i++) {
    bool enlaceZona = (i == 0) ? enlaceTorso : enlacePiernas;
    if (!enlaceZona) {
      inicioContacto[i] = 0;
      tZonaS[i] = 0;
      continue;
    }
    bool contacto = mv[i] > UMBRAL_CONTACTO_MV[i];
    if (contacto) {
      ultimoContacto[i] = ahora;
      if (inicioContacto[i] == 0) inicioContacto[i] = ahora;
    } else if (inicioContacto[i] != 0 &&
               ahora - ultimoContacto[i] >= tCambioS * 1000UL) {
      inicioContacto[i] = 0;
    }
    tZonaS[i] = inicioContacto[i] ? (ahora - inicioContacto[i]) / 1000 : 0;
  }

  bool hayPostura = strcmp(postActual, "---") != 0;
  alerta = enlaceTorso && hayPostura && ((ahora - tInicioPostura) / 1000 >= umbralS);
}

void maestroPublicar(unsigned long ahora) {
  bool hayPostura = strcmp(postActual, "---") != 0;
  unsigned long tPost = hayPostura ? (ahora - tInicioPostura) / 1000 : 0;

  JsonDocument d;
  d["postura"]        = postActual;
  d["t_postura_s"]    = tPost;
  d["umbral_s"]       = umbralS;
  d["alerta"]         = alerta;
  d["enlace_torso"]   = enlaceTorso;
  d["enlace_piernas"] = enlacePiernas;
  d["roll"]           = roundf(rollRx * 10) / 10.0f;
  JsonArray z = d["t_zona_s"].to<JsonArray>();
  JsonArray m = d["mv"].to<JsonArray>();
  for (int i = 0; i < 3; i++) {
    z.add(tZonaS[i]);
    m.add((int)mv[i]);
  }

  char buf[320];
  serializeJson(d, buf, sizeof(buf));
  if (mqtt.connected()) mqtt.publish(T_ESTADO, buf);
  Serial.println(buf);
}

void maestroSalidas(unsigned long ahora) {
  bool pitido = alerta && ((ahora / 500) % 2 == 0);
  digitalWrite(PIN_BUZZER, pitido ? NIVEL_ON : NIVEL_OFF);

  bool led;
  if (alerta) led = true;                                // fijo = reposicionar
  else if (!enlaceTorso) led = ((ahora / 250) % 2 == 0); // parpadeo rapido = sin torso
  else if (!enlacePiernas) led = ((ahora / 1000) % 2 == 0); // parpadeo lento = sin piernas
  else led = false;
  digitalWrite(PIN_LED, led ? HIGH : LOW);
}

void maestroLoop() {
  mantenerConexion("esp32-maestro", T_CONEXION, "offline", maestroAlConectar);
  mqtt.loop();

  unsigned long ahora = millis();
  static unsigned long tLogica = 0;
  if (ahora - tLogica >= 1000) {
    tLogica = ahora;
    maestroLogica(ahora);
    maestroPublicar(ahora);
  }
  maestroSalidas(ahora);
}

// =====================================================================
//  MODO 7: OFFSET DEL ADC (se guarda en la placa con 'g')
// =====================================================================
float offsetMedido[3] = {0, 0, 0};
bool  offsetListo = false;

void offsetIniciar() {
  configurarADC();
  offsetListo = false;
  Serial.println("No presiones ningun FSR. Cada 2 s se mide el offset.");
  Serial.println("Escribe 'g' para guardarlo en ESTA placa, 'm' para salir.");
}

void offsetLoop() {
  static unsigned long t = 0;
  if (millis() - t < 2000) return;
  t = millis();

  for (int i = 0; i < 3; i++) {
    offsetMedido[i] = leerMv(PIN_FSR[i], 0, 100);
  }
  offsetListo = true;
  Serial.printf("offset medido (GPIO34, 35, 32): %.0f, %.0f, %.0f mV\n",
                offsetMedido[0], offsetMedido[1], offsetMedido[2]);
}

void guardarOffsets() {
  if (!offsetListo) {
    Serial.println("Aun no hay medicion; espera 2 s.");
    return;
  }
  for (int i = 0; i < 3; i++) {
    offsetMv[i] = offsetMedido[i];
    prefs.putFloat(CLAVE_OFFSET[i], offsetMedido[i]);
  }
  Serial.println("Offsets guardados en esta placa.");
}

// =====================================================================
//  MENU
// =====================================================================
void mostrarMenu() {
  Serial.println();
  Serial.println("========= MONITOR DE POSTURA Y CARGA =========");
  Serial.println(" 1) Lectura de los tres pines de FSR (calibracion)");
  Serial.println(" 2) MPU6050 y clasificacion de postura");
  Serial.println(" 3) Prueba WiFi + MQTT");
  Serial.println(" 4) ESCLAVO TORSO   (MPU6050 + FSR sacro en GPIO34)");
  Serial.println(" 5) ESCLAVO PIERNAS (FSR talon izq. GPIO34, der. GPIO35)");
  Serial.println(" 6) MAESTRO (logica, buzzer y LED)");
  Serial.println(" 7) Medir y guardar offset del ADC en esta placa");
  Serial.println(" Escribe el numero. En cualquier modo, 'm' = menu");
  Serial.println("==============================================");
}

void elegir(char c) {
  switch (c) {
    case '1': modo = FSR;       Serial.println("\n== Lectura FSR ==");      fsrIniciar();      break;
    case '2': modo = MPU;       Serial.println("\n== MPU6050 ==");         mpuIniciarModo();  break;
    case '3': modo = MQTT_TEST; Serial.println("\n== Prueba MQTT ==");      testIniciar();     break;
    case '4': modo = TORSO;     Serial.println("\n== ESCLAVO TORSO ==");   prefs.putChar("modo", c); esclavoIniciar(TORSO);   break;
    case '5': modo = PIERNAS;   Serial.println("\n== ESCLAVO PIERNAS =="); prefs.putChar("modo", c); esclavoIniciar(PIERNAS); break;
    case '6': modo = MAESTRO;   Serial.println("\n== MAESTRO ==");         prefs.putChar("modo", c); maestroIniciar();      break;
    case '7': modo = OFFSET;    Serial.println("\n== Offset del ADC ==");   offsetIniciar();    break;
    case '\n': case '\r': case ' ': break;
    default: mostrarMenu(); break;
  }
}

void salirAlMenu() {
  prefs.putChar("modo", 0);

  if ((modo == TORSO || modo == PIERNAS) && mqtt.connected()) {
    mqtt.publish(esTopicoEstado, "offline", true);
  }
  if (modo == MAESTRO) {
    digitalWrite(PIN_BUZZER, NIVEL_OFF);
    digitalWrite(PIN_LED, LOW);
    if (mqtt.connected()) mqtt.publish(T_CONEXION, "offline", true);
  }
  if (mqtt.connected()) mqtt.disconnect();

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  modo = MENU;
  mostrarMenu();
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);

  configurarADC();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);

  prefs.begin("monitor", false);
  cargarOffsets();

  char guardado = prefs.getChar("modo", 0);
  if (guardado == '4' || guardado == '5' || guardado == '6') {
    Serial.printf("\nArrancando modo %c en 3 s (escribe 'm' para cancelar)\n", guardado);
    bool cancelar = false;
    unsigned long t0 = millis();
    while (millis() - t0 < 3000) {
      if (Serial.available()) {
        char c = Serial.read();
        if (c == 'm' || c == 'M') cancelar = true;
      }
    }
    if (cancelar) {
      prefs.putChar("modo", 0);
      mostrarMenu();
    } else {
      elegir(guardado);
    }
  } else {
    mostrarMenu();
  }
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (modo == MENU) elegir(c);
    else if (c == 'm' || c == 'M') salirAlMenu();
    else if (modo == OFFSET && (c == 'g' || c == 'G')) guardarOffsets();
  }

  switch (modo) {
    case FSR:       fsrLoop();      break;
    case MPU:       mpuLoop();      break;
    case MQTT_TEST: testLoop();     break;
    case TORSO:
    case PIERNAS:   esclavoLoop();  break;
    case MAESTRO:   maestroLoop();  break;
    case OFFSET:    offsetLoop();   break;
    default: break;
  }
}