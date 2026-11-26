
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "secretos.h"

// CONFIGURACION
const char* WIFI_SSID = WIFI_SSID_DEF;
const char* WIFI_PASS = WIFI_PASS_DEF;
const char* MQTT_HOST = MQTT_HOST_DEF;
const uint16_t MQTT_PORT = 1883;

// Pines
const int PIN_FSR[3] = {34, 35, 32};
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int PIN_BUZZER = 26;
const int PIN_LED = 27;

// FSR
const float R_FIJA = 10000.0;
const float R_FIJA_CAL = 2200.0;
const float VCC_MV = 3300.0;

// Offset de los tres sensores
const float OFFSET_MV[3] = {142, 142, 142};

// Calibracion del FSR (modo 1)
const int PIN_FSR_CAL = 34;
const float OFFSET_CAL_MV = 142;
const float UMBRAL_SIN_CARGA_MV = 100.0;

// MPU6050
const uint8_t MPU_ADDR = 0x68;
const float SIGNO_ROLL = 1.0;
const float ROLL_SUPINO_MAX = 20.0;
const float ROLL_LATERAL_MAX = 135.0;
const float ALFA = 0.2;

// Maestro
const bool BUZZER_ACTIVO_EN_LOW = false;
const float UMBRAL_CONTACTO_MV[3] = {150, 150, 150};
const unsigned long UMBRAL_S_DEFECTO = 120;
const unsigned long T_CAMBIO_S_DEFECTO = 10;
const unsigned long TIMEOUT_ENLACE_MS = 10000;

// MQTT
const char* TOPICO_TEST = "monitor/test";
const char* T_DATOS = "monitor/esclavo/datos";
const char* T_ESCLAVO_ESTADO = "monitor/esclavo/estado";
const char* T_ESTADO = "monitor/maestro/estado";
const char* T_CONEXION = "monitor/maestro/conexion";
const char* T_CFG_UMBRAL = "monitor/config/umbral_s";
const char* T_CFG_CAMBIO = "monitor/config/t_cambio_s";

// GLOBALES
enum Modo { MENU, FSR, MPU, MQTT_TEST, ESCLAVO, MAESTRO, OFFSET };
Modo modo = MENU;

WiFiClient wifi;
PubSubClient mqtt(wifi);
Preferences prefs;

float rollFiltrado = 0;
bool mpuOk = false;
bool wireIniciado = false;

// FUNCIONES COMUNES
const char* clasificar(float r) {
  r *= SIGNO_ROLL;
  if (fabsf(r) < ROLL_SUPINO_MAX) return "SUPINO";
  if (r >= ROLL_SUPINO_MAX && r <= ROLL_LATERAL_MAX) return "LATERAL_DER";
  if (r <= -ROLL_SUPINO_MAX && r >= -ROLL_LATERAL_MAX) return "LATERAL_IZQ";
  return "INDETERMINADO";
}

void iniciarMpu() {
  if (!wireIniciado) {
    Wire.begin(SDA_PIN, SCL_PIN);
    wireIniciado = true;
  }

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  if (Wire.endTransmission(true) != 0) {
    Serial.println("MPU6050 no encontrado");
  }

  rollFiltrado = 0;
}

bool leerAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;

  int16_t v[3];

  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }

  ax = v[0] / 16384.0f;
  ay = v[1] / 16384.0f;
  az = v[2] / 16384.0f;

  return true;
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

// Lectura de voltaje con offset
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
  return leerMv(PIN_FSR[i], OFFSET_MV[i], muestras);
}

void wifiIniciar() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void mantenerConexion(const char* id, const char* willTopic, const char* willMsg, void (*alConectar)()) {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long tWifi = 0;

    if (millis() - tWifi > 5000) {
      tWifi = millis();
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

// MODO 1: CALIBRACION FSR
void fsrIniciar() {
  for (int i = 0; i < 3; i++) {
    analogSetPinAttenuation(PIN_FSR[i], ADC_11db);
  }

  Serial.println("Leyendo los tres FSR simultaneamente");
  Serial.println("ms,GPIO34_mV,GPIO34_ADC,GPIO35_mV,GPIO35_ADC,GPIO32_mV,GPIO32_ADC");
}

void fsrLoop() {
  static unsigned long t = 0;

  if (millis() - t < 500) return;
  t = millis();

  int adc[3] = {0, 0, 0};
  int mv[3] = {0, 0, 0};

  for (int i = 0; i < 3; i++) {
    for (int k = 0; k < 20; k++) {
      adc[i] += analogRead(PIN_FSR[i]);
      mv[i] += analogReadMilliVolts(PIN_FSR[i]);
      delay(1);
    }

    adc[i] /= 20;
    mv[i] /= 20;
  }

  Serial.printf("%lu,%d,%d,%d,%d,%d,%d\n",
                millis(),
                mv[0], adc[0],
                mv[1], adc[1],
                mv[2], adc[2]);
}

// MODO 2: MPU6050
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
    Serial.printf("%.2f,%.2f,%.2f,%.1f,%s\n",
                  ax, ay, az, rollFiltrado * SIGNO_ROLL,
                  clasificar(rollFiltrado));
  }
}

// MODO 3: MQTT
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

// MODO 4: ESCLAVO
void esclavoAlConectar() {
  mqtt.publish(T_ESCLAVO_ESTADO, "online", true);
}

void esclavoIniciar() {
  for (int i = 0; i < 3; i++) {
    analogSetPinAttenuation(PIN_FSR[i], ADC_11db);
  }

  iniciarMpu();
  wifiIniciar();
  mqtt.setCallback(ignorarMensajes);
}

void esclavoPublicar() {
  JsonDocument doc;

  doc["roll"] = roundf(rollFiltrado * 10) / 10.0f;
  JsonArray mv = doc["mv"].to<JsonArray>();

  for (int i = 0; i < 3; i++) {
    mv.add((int)leerFsrMv(i, 8));
  }

  doc["mpu_ok"] = mpuOk;

  char buf[160];
  serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(T_DATOS, buf);
  Serial.println(buf);
}

void esclavoLoop() {
  mantenerConexion("esp32-esclavo", T_ESCLAVO_ESTADO, "offline", esclavoAlConectar);
  mqtt.loop();

  static unsigned long tMpu = 0;

  if (millis() - tMpu >= 20) {
    tMpu = millis();
    actualizarRoll();
  }

  static unsigned long tPub = 0;

  if (millis() - tPub >= 1000) {
    tPub = millis();

    if (mqtt.connected()) esclavoPublicar();
    else Serial.println("Esperando conexión MQTT...");
  }
}

// MODO 5: MAESTRO
const uint8_t NIVEL_ON = BUZZER_ACTIVO_EN_LOW ? LOW : HIGH;
const uint8_t NIVEL_OFF = BUZZER_ACTIVO_EN_LOW ? HIGH : LOW;

unsigned long umbralS = UMBRAL_S_DEFECTO;
unsigned long tCambioS = T_CAMBIO_S_DEFECTO;

float rollRx = 0;
float mv[3] = {0, 0, 0};
bool hayDato = false;
bool esclavoOnline = false;
unsigned long ultimoDato = 0;

const char* postActual = "---";
const char* postCandidata = "---";
unsigned long tCandidata = 0;
unsigned long tInicioPostura = 0;

unsigned long inicioContacto[3] = {0, 0, 0};
unsigned long ultimoContacto[3] = {0, 0, 0};
unsigned long tZonaS[3] = {0, 0, 0};

bool enlaceOk = false;
bool alerta = false;

void maestroRecibir(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, T_DATOS) == 0) {
    JsonDocument doc;

    if (deserializeJson(doc, payload, len)) return;

    rollRx = doc["roll"] | 0.0f;

    for (int i = 0; i < 3; i++) {
      mv[i] = doc["mv"][i] | 0.0f;
    }

    hayDato = true;
    ultimoDato = millis();

  } else if (strcmp(topic, T_ESCLAVO_ESTADO) == 0) {
    esclavoOnline = (len == 6 && memcmp(payload, "online", 6) == 0);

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
  mqtt.subscribe(T_DATOS);
  mqtt.subscribe(T_ESCLAVO_ESTADO);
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

  hayDato = false;
  esclavoOnline = false;
  postActual = "---";
  postCandidata = "---";
  enlaceOk = false;
  alerta = false;

  wifiIniciar();
  mqtt.setCallback(maestroRecibir);
}

void maestroLogica(unsigned long ahora) {
  enlaceOk = hayDato && esclavoOnline && (ahora - ultimoDato < TIMEOUT_ENLACE_MS);
  if (!hayDato) return;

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

  for (int i = 0; i < 3; i++) {
    bool contacto = mv[i] > UMBRAL_CONTACTO_MV[i];

    if (contacto) {
      ultimoContacto[i] = ahora;
      if (inicioContacto[i] == 0) inicioContacto[i] = ahora;

    } else if (inicioContacto[i] != 0 &&
               ahora - ultimoContacto[i] >= tCambioS * 1000UL) {
      inicioContacto[i] = 0;
    }

    tZonaS[i] = inicioContacto[i] ?
      (ahora - inicioContacto[i]) / 1000 : 0;
  }

  unsigned long tPost = (ahora - tInicioPostura) / 1000;
  alerta = enlaceOk && tPost >= umbralS;
}

void maestroPublicar(unsigned long ahora) {
  unsigned long tPost =
    (strcmp(postActual, "---") == 0) ? 0 :
    (ahora - tInicioPostura) / 1000;

  JsonDocument d;

  d["postura"] = postActual;
  d["t_postura_s"] = tPost;
  d["umbral_s"] = umbralS;
  d["alerta"] = alerta;
  d["enlace"] = enlaceOk;
  d["roll"] = roundf(rollRx * 10) / 10.0f;

  JsonArray z = d["t_zona_s"].to<JsonArray>();

  for (int i = 0; i < 3; i++) {
    z.add(tZonaS[i]);
  }

  char buf[256];
  serializeJson(d, buf, sizeof(buf));

  if (mqtt.connected()) mqtt.publish(T_ESTADO, buf);

  Serial.println(buf);
}

void maestroSalidas(unsigned long ahora) {
  bool pitido = alerta && ((ahora / 500) % 2 == 0);
  digitalWrite(PIN_BUZZER, pitido ? NIVEL_ON : NIVEL_OFF);

  bool led;

  if (alerta) led = true;
  else if (!enlaceOk) led = ((ahora / 250) % 2 == 0);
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

// MODO 6: OFFSET
void offsetIniciar() {
  for (int i = 0; i < 3; i++) {
    analogSetPinAttenuation(PIN_FSR[i], ADC_11db);
  }

  Serial.println("No presiones ningun FSR. Cada 2 s se imprime el offset.");
}

void offsetLoop() {
  static unsigned long t = 0;

  if (millis() - t < 2000) return;
  t = millis();

  float o[3];

  for (int i = 0; i < 3; i++) {
    o[i] = leerMv(PIN_FSR[i], 0, 100);
  }

  Serial.printf("const float OFFSET_MV[3] = {%.0f, %.0f, %.0f};\n",
                o[0], o[1], o[2]);
}

// MENU
void mostrarMenu() {
  Serial.println();
  Serial.println("========= MONITOR DE POSTURA Y CARGA =========");
  Serial.println(" 1) Paso 2: calibracion de un FSR");
  Serial.println(" 2) Paso 3: MPU6050 y clasificacion de postura");
  Serial.println(" 3) Paso 4: prueba WiFi + MQTT");
  Serial.println(" 4) Paso 5: ESCLAVO (3 FSR + MPU6050 -> MQTT)");
  Serial.println(" 5) Paso 5: MAESTRO (logica, buzzer y LED)");
  Serial.println(" 6) Medir offset del ADC (pines del esclavo)");
  Serial.println(" Escribe el numero. En cualquier modo, 'm' = volver al menu");
  Serial.println("==============================================");
}

void elegir(char c) {
  switch (c) {
    case '1':
      modo = FSR;
      Serial.println("\n== Paso 2: calibracion FSR ==");
      fsrIniciar();
      break;

    case '2':
      modo = MPU;
      Serial.println("\n== Paso 3: MPU6050 ==");
      mpuIniciarModo();
      break;

    case '3':
      modo = MQTT_TEST;
      Serial.println("\n== Paso 4: prueba MQTT ==");
      testIniciar();
      break;

    case '4':
      modo = ESCLAVO;
      Serial.println("\n== Paso 5: ESCLAVO ==");
      prefs.putChar("modo", c);
      esclavoIniciar();
      break;

    case '5':
      modo = MAESTRO;
      Serial.println("\n== Paso 5: MAESTRO ==");
      prefs.putChar("modo", c);
      maestroIniciar();
      break;

    case '6':
      modo = OFFSET;
      Serial.println("\n== Medicion de offset ==");
      offsetIniciar();
      break;

    case '\n':
    case '\r':
    case ' ':
      break;

    default:
      mostrarMenu();
      break;
  }
}

void salirAlMenu() {
  prefs.putChar("modo", 0);

  if (modo == ESCLAVO && mqtt.connected()) {
    mqtt.publish(T_ESCLAVO_ESTADO, "offline", true);
  }

  if (modo == MAESTRO) {
    digitalWrite(PIN_BUZZER, NIVEL_OFF);
    digitalWrite(PIN_LED, LOW);

    if (mqtt.connected()) {
      mqtt.publish(T_CONEXION, "offline", true);
    }
  }

  if (mqtt.connected()) mqtt.disconnect();

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  modo = MENU;
  mostrarMenu();
}

// SETUP
void setup() {
  Serial.begin(115200);
  delay(500);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);

  prefs.begin("monitor", false);

  char guardado = prefs.getChar("modo", 0);

  if (guardado == '4' || guardado == '5') {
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
  }

  switch (modo) {
    case FSR:
      fsrLoop();
      break;

    case MPU:
      mpuLoop();
      break;

    case MQTT_TEST:
      testLoop();
      break;

    case ESCLAVO:
      esclavoLoop();
      break;

    case MAESTRO:
      maestroLoop();
      break;

    case OFFSET:
      offsetLoop();
      break;

    default:
      break;
  }
}
