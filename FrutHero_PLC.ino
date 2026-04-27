#include <avr/wdt.h>
#include <TinyGPS.h>
#include <HX711_ADC.h>
#include <Wire.h>
#include <Adafruit_INA260.h>
#include <RTClib.h>
#include <ParserLib.h>
#include <BlueDot_BME280.h>
#include <EEPROM.h>


// ── Configuración EEPROM ───────────────────────────────────────────────────
struct MyConfig {
  float calVal_L1;
};
const int eeAddress = 0;
MyConfig PLC_Vars;
float calibrationValue_L1 = 220.0;

// ── Sensores ───────────────────────────────────────────────────────────────
BlueDot_BME280 bme280 = BlueDot_BME280();
int BME280_FAIL = 0;

Adafruit_INA260 ina260;
int INA260_FAIL = 0;

Parser parser;

RTC_DS3231 rtc;
int RTC_FAIL = 0;

TinyGPS gps;

// ── GPS estado ─────────────────────────────────────────────────────────────
bool newDataGPS = false;
float flat = 0.0, flon = 0.0;

// ── HX711 ──────────────────────────────────────────────────────────────────
const int dout_L1 = 24;
const int sck_L1  = 25;
HX711_ADC LoadCell_L1(dout_L1, sck_L1);

// ── Buffer de trama (sin heap dinámico) ────────────────────────
char command[220];

int TARE = 0;

// ====================================SETUP====================================
void setup()
{
  wdt_disable();
  Wire.begin();   // Bus I2C principal  (pines 20/21) — BME280
  //Wire1.begin();  // Bus I2C secundario (pines 70/71) — RTC DS3231

  Serial1.begin(9600);  // GPS a 9600 baudios
  Serial.begin(9600);

  // ── BME280 (Wire principal) ──────────────────────────────────────────────
  bme280.parameter.communication     = 0;
  bme280.parameter.I2CAddress        = 0x76;
  bme280.parameter.sensorMode        = 0b11;
  bme280.parameter.IIRfilter         = 0b100;
  bme280.parameter.humidOversampling = 0b101;
  bme280.parameter.tempOversampling  = 0b101;
  bme280.parameter.pressOversampling = 0b101;
  bme280.parameter.pressureSeaLevel  = 1013.25;
  bme280.parameter.tempOutsideCelsius = 15;
  if (bme280.init() != 0x60) {
    BME280_FAIL = 1;
  }

  // ── RTC DS3231  
  if (!rtc.begin()) {
   RTC_FAIL = 1;
  }
  if (rtc.lostPower()) {
   RTC_FAIL = 1;
   rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));  // fecha de compilación
  }

  // if (!rtc.begin()) {
  //   Serial.println(F("RTC no encontrado — revisa cableado"));
  //   RTC_FAIL = 1;
  // } else {
  //   Serial.print(F("RTC OK — hora actual: "));
  //   DateTime now = rtc.now();
  //   Serial.print(now.year()); Serial.print(F("/"));
  //   Serial.print(now.month()); Serial.print(F("/"));
  //   Serial.print(now.day()); Serial.print(F(" "));
  //   Serial.print(now.hour()); Serial.print(F(":"));
  //   Serial.print(now.minute()); Serial.print(F(":"));
  //   Serial.println(now.second());
    
  //   if (now.year() < 2026) {
  //     Serial.println(F("Fecha invalida — ajustando a fecha de compilacion"));
  //     rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  //   }
  // }
  // INA260 ────────────────────────────────────────────────────────────────
  if (!ina260.begin(0x40)) {
    //Serial.println(F("INA260 no encontrado"));
    INA260_FAIL = 1;
  } 

  // ── HX711 ────────────────────────────────────────────────────────────────
  EEPROM.get(eeAddress, PLC_Vars);
  // Protección: si la EEPROM está vacía (valor NAN o 0), usar valor por defecto
  if (isnan(PLC_Vars.calVal_L1) || PLC_Vars.calVal_L1 == 0.0) {
    calibrationValue_L1 = 220.0;
  } else {
    calibrationValue_L1 = PLC_Vars.calVal_L1;
  }

  LoadCell_L1.begin();
  LoadCell_L1.start(2000, true);  // estabilización 2s + tare automático
  if (LoadCell_L1.getTareTimeoutFlag()) {
    // HX711 no responde — continúa sin bloquearse
    // Puedes añadir un flag de error si lo necesitas
  }
  LoadCell_L1.setCalFactor(calibrationValue_L1);
}

// ====================================LOOP=====================================
void loop()
{

  static boolean newDataReady  = false;
  static float   L1            = 0.0;
  static float   TOTAL         = 0.0;
  static unsigned long lastPrint = 0;

  // ── Comandos por puerto serie ──────────────────────────────────────────────
  if (Serial.available() > 0) {
    char inByte = Serial.read();
    switch (inByte)
    {
      case 'T':
        TARE = fun_tarar();
        break;

      case 'A': {
        String reader = Serial.readStringUntil('\n');
        if (reader.length() > 0) {
          parser.Init(reader);
          int Y  = parser.Read_Int16(); parser.Skip(1);
          int Mo = parser.Read_Int16(); parser.Skip(1);
          int D  = parser.Read_Int16(); parser.Skip(1);
          int H  = parser.Read_Int16(); parser.Skip(1);
          int mi = parser.Read_Int16(); parser.Skip(1);
          int s  = parser.Read_Int16();
          parser.Reset();
          rtc.adjust(DateTime(Y, Mo, D, H, mi, s));
        }
        break;
      }

      case 'C': {
        String reade = Serial.readStringUntil('\n');
        if (reade.length() > 0) {
          parser.Init(reade);
          float cL1 = parser.Read_Float();
          parser.Reset();
          fun_updatEEprom(cL1);
          LoadCell_L1.setCalFactor(cL1);
          calibrationValue_L1 = cL1;
          TARE = 1;
        }
        break;
      }
    }
  }

  // ── HX711 no bloqueante ────────────────────────────────────────────────────
  if (LoadCell_L1.update()) newDataReady = true;

  // ── GPS no bloqueante ──────────────────────────────────────────────────────
  while (Serial1.available()) {
    char c = Serial1.read();
    if (gps.encode(c)) {
      newDataGPS = true;
    }
  }

  // ── Publicación cada 200ms ─────────────────────────────────────────────────
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();

    // Tomar dato HX711 si está listo
    if (newDataReady) {
      L1    = LoadCell_L1.getData();
      TOTAL = L1;
      newDataReady = false;
    }

    // Tomar dato GPS si hay uno nuevo
    if (newDataGPS) {
      unsigned long age;
      gps.f_get_position(&flat, &flon, &age);
      if (flat == TinyGPS::GPS_INVALID_F_ANGLE) flat = 0.0;
      if (flon == TinyGPS::GPS_INVALID_F_ANGLE) flon = 0.0;
      newDataGPS = false;
    }

    float busVoltage = ina260.readBusVoltage() / 1000.0;  // mV → V
    float current    = ina260.readCurrent() / 1000.0;     // mA → A

    if (TARE == 1) TARE = 0;
    DateTime now = rtc.now();

    // ── Trama con buffer fijo  ───────────────
    // dtostrf(valor, ancho_min, decimales, buffer_destino)
    char sFlat[12], sFlon[12];
    char sTOTAL[10], sCalib[10], sL1[10];
    char sTemp[8],   sHum[8],    sPres[10], sAlt[8];
    char sBusV[8],   sCurr[8];

    dtostrf(flat,               1, 6, sFlat);
    dtostrf(flon,               1, 6, sFlon);
    dtostrf(TOTAL,              1, 2, sTOTAL);
    dtostrf(calibrationValue_L1,1, 2, sCalib);
    dtostrf(L1,                 1, 2, sL1);
    dtostrf(busVoltage,         1, 2, sBusV);
    dtostrf(current,            1, 2, sCurr);
    dtostrf(bme280.readTempC(),        1, 2, sTemp);
    dtostrf(bme280.readHumidity(),     1, 2, sHum);
    dtostrf(bme280.readPressure(),     1, 2, sPres);
    dtostrf(bme280.readAltitudeMeter(),1, 2, sAlt);

    snprintf(command, sizeof(command),
      "<=%s=%s=%d=%s=%s=%s=%s=%s=%d=%d=%d/%d/%d=%d:%d:%d=%d=%s=%s=%s=%s=>",
      sFlat, sFlon,
      INA260_FAIL, sBusV, sCurr,
      sTOTAL, sCalib, sL1,
      TARE, RTC_FAIL,
      now.year(), now.month(), now.day(),
      now.hour(), now.minute(), now.second(),
      BME280_FAIL, sTemp, sHum, sPres, sAlt
    );

    Serial.println(command);
  }
}

// ====================================FUNCIONES================================
int fun_tarar() {
  unsigned long inicio = millis();
  while (millis() - inicio < 3000) {  // máximo 3 segundos
    LoadCell_L1.tareNoDelay();
    if (LoadCell_L1.getTareStatus()) return 1;
  }
  return 0;  // timeout — fallo silencioso
}

void fun_updatEEprom(float L1) {
  PLC_Vars.calVal_L1 = L1;
  EEPROM.put(eeAddress, PLC_Vars);
}
