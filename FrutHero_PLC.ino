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
int inaRetries  = 0;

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
int HX711_FAIL  = 0;
int hx711Faults = 0;

// ── Buffer de trama (sin heap dinámico) ────────────────────────
char command[260];

int TARE = 0;

// ── Reintentos de sensores ─────────────────────────────────────────────────
const unsigned long RETRY_MS = 5000;
unsigned long lastRetryBME   = 0;
unsigned long lastRetryINA   = 0;
unsigned long lastRetryRTC   = 0;
unsigned long lastRetryHX711 = 0;

// ====================================SETUP====================================
void setup()
{
  MCUSR = 0;        // Limpiar bandera de reset por watchdog
  wdt_disable();
  Wire.begin();   // Bus I2C principal  (pines 20/21) — BME280

  Serial1.begin(9600);     // GPS a 9600 baudios (velocidad fijada por el módulo)
  Serial.begin(115200);    // Enlace con FH0_v1.py
  Serial.setTimeout(200);  // No bloquear el loop esperando '\n'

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
  } else if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));  // fecha de compilación
    RTC_FAIL = 0;                                    // ya está en hora
  }

  // ── INA260 ───────────────────────────────────────────────────────────────
  if (!ina260.begin(0x40)) {
    INA260_FAIL = 1;
  }

  // ── HX711 ────────────────────────────────────────────────────────────────
  EEPROM.get(eeAddress, PLC_Vars);
  // Protección: valor NAN, fuera de rango o EEPROM virgen (0xFFFFFFFF)
  if (!isfinite(PLC_Vars.calVal_L1) ||
      PLC_Vars.calVal_L1 < 1.0 || PLC_Vars.calVal_L1 > 10000.0) {
    calibrationValue_L1 = 220.0;
  } else {
    calibrationValue_L1 = PLC_Vars.calVal_L1;
  }

  LoadCell_L1.begin();
  LoadCell_L1.start(2000, true);  // estabilización 2s + tare automático
  if (LoadCell_L1.getTareTimeoutFlag()) {
    HX711_FAIL = 1;               // HX711 no responde
  }
  LoadCell_L1.setCalFactor(calibrationValue_L1);

  wdt_enable(WDTO_4S);
}

// ====================================LOOP=====================================
void loop()
{
  wdt_reset();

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
        TARE = fun_tarar() ? 1 : 0;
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
          // ParserLib devuelve 0 si el campo no es numérico: validar rangos
          if (Y >= 2020 && Y <= 2099 && Mo >= 1 && Mo <= 12 && D >= 1 && D <= 31 &&
              H >= 0 && H <= 23 && mi >= 0 && mi <= 59 && s >= 0 && s <= 59) {
            rtc.adjust(DateTime(Y, Mo, D, H, mi, s));
            RTC_FAIL = 0;
          }
        }
        break;
      }

      case 'C': {
        String reade = Serial.readStringUntil('\n');
        if (reade.length() > 0) {
          parser.Init(reade);
          float cL1 = parser.Read_Float();
          parser.Reset();
          // Un factor 0 o negativo provoca división por cero en HX711_ADC
          if (isfinite(cL1) && cL1 >= 1.0 && cL1 <= 10000.0) {
            fun_updatEEprom(cL1);
            LoadCell_L1.setCalFactor(cL1);
            calibrationValue_L1 = cL1;
            TARE = 1;
          }
        }
        break;
      }
    }
  }

  // ── HX711 no bloqueante ────────────────────────────────────────────────────
  if (LoadCell_L1.update()) {
    newDataReady = true;
    hx711Faults  = 0;
    HX711_FAIL   = 0;
  } else if (LoadCell_L1.getSignalTimeoutFlag()) {
    if (hx711Faults < 10) hx711Faults++;
    if (hx711Faults >= 3) HX711_FAIL = 1;   // 3 timeouts seguidos = sensor caído
  }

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
      long lat_i, lon_i;
      unsigned long age;
      gps.get_position(&lat_i, &lon_i, &age);
      // TinyGPS::f_get_position usa 'lat' para calcular la longitud (bug de la
      // librería): se usa get_position y se convierte a mano.
      if (lat_i != TinyGPS::GPS_INVALID_ANGLE && lon_i != TinyGPS::GPS_INVALID_ANGLE &&
          age != TinyGPS::GPS_INVALID_AGE && age < 5000) {
        flat = lat_i / 1000000.0;
        flon = lon_i / 1000000.0;
      } else {
        flat = 0.0;
        flon = 0.0;
      }
      newDataGPS = false;
    }

    // ── INA260 con control de error ──────────────────────────────────────────
    float busVoltage = 0.0;
    float current    = 0.0;
    if (!INA260_FAIL) {
      busVoltage = ina260.readBusVoltage() / 1000.0;  // mV → V
      current    = ina260.readCurrent() / 1000.0;     // mA → A
      if (!isfinite(busVoltage) || busVoltage < 0.0 || busVoltage > 100.0 ||
          !isfinite(current) || current < -100.0 || current > 100.0) {
        busVoltage = 0.0;
        current    = 0.0;
        INA260_FAIL = 1;
      }
    }

    // ── BME280 con control de error ──────────────────────────────────────────
    float tempC = 0.0, hum = 0.0, pres = 0.0, alt = 0.0;
    if (!BME280_FAIL) {
      tempC = bme280.readTempC();
      hum   = bme280.readHumidity();
      pres  = bme280.readPressure();
      alt   = bme280.readAltitudeMeter();
      if (!isfinite(tempC) || tempC < -40.0 || tempC > 85.0 ||
          !isfinite(hum)   || hum   < 0.0   || hum   > 100.0 ||
          !isfinite(pres)  || pres  < 300.0 || pres  > 1100.0) {
        tempC = 0.0; hum = 0.0; pres = 0.0; alt = 0.0;
        BME280_FAIL = 1;
      }
    }
    if (alt >  9999.99) alt =  9999.99;
    if (alt < -9999.99) alt = -9999.99;

    // ── Reintentos de recuperación ───────────────────────────────────────────
    if (BME280_FAIL && (millis() - lastRetryBME >= RETRY_MS)) {
      lastRetryBME = millis();
      if (bme280.init() == 0x60) BME280_FAIL = 0;
    }
    // Adafruit_INA260::begin() reserva memoria en cada llamada: limitar reintentos
    if (INA260_FAIL && inaRetries < 3 && (millis() - lastRetryINA >= RETRY_MS)) {
      lastRetryINA = millis();
      inaRetries++;
      if (ina260.begin(0x40)) INA260_FAIL = 0;
    }
    if (RTC_FAIL && (millis() - lastRetryRTC >= RETRY_MS)) {
      lastRetryRTC = millis();
      if (rtc.begin()) {
        if (rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        RTC_FAIL = 0;
      }
    }
    if (HX711_FAIL && (millis() - lastRetryHX711 >= RETRY_MS)) {
      lastRetryHX711 = millis();
      LoadCell_L1.begin();
      LoadCell_L1.start(500, true);
      if (!LoadCell_L1.getTareTimeoutFlag()) {
        LoadCell_L1.setCalFactor(calibrationValue_L1);
        HX711_FAIL  = 0;
        hx711Faults = 0;
      }
    }

    DateTime now = rtc.now();
    int PLC_STATUS = HX711_FAIL ? 1 : 0;   // 1 = fallo crítico (báscula)

    // ── Trama con buffer fijo  ───────────────
    // dtostrf(valor, ancho_min, decimales, buffer_destino)
    char sFlat[16], sFlon[16];
    char sTOTAL[16], sCalib[16], sL1[16];
    char sTemp[16],  sHum[16],  sPres[16], sAlt[16];
    char sBusV[16],  sCurr[16];

    dtostrf(flat,               1, 6, sFlat);
    dtostrf(flon,               1, 6, sFlon);
    dtostrf(TOTAL,              1, 2, sTOTAL);
    dtostrf(calibrationValue_L1,1, 2, sCalib);
    dtostrf(L1,                 1, 2, sL1);
    dtostrf(busVoltage,         1, 2, sBusV);
    dtostrf(current,            1, 2, sCurr);
    dtostrf(tempC,              1, 2, sTemp);
    dtostrf(hum,                1, 2, sHum);
    dtostrf(pres,               1, 2, sPres);
    dtostrf(alt,                1, 2, sAlt);

    // 20 campos: 0=estado, 1..16=información, 17..19=fallos de sensor
    snprintf(command, sizeof(command),
      "<=%d=%s=%s=%s=%s=%s=%s=%s=%s=%d=%d/%d/%d=%d:%d:%d=%d=%s=%s=%s=%s=%d=%d=%d=>",
      PLC_STATUS, sFlat, sFlon, sBusV, sCurr,
      sTOTAL, sCalib, sL1, sCalib,
      TARE,
      now.year(), now.month(), now.day(),
      now.hour(), now.minute(), now.second(),
      RTC_FAIL, sTemp, sHum, sPres, sAlt,
      INA260_FAIL, BME280_FAIL, HX711_FAIL
    );

    Serial.println(command);
    if (TARE == 1) TARE = 0;   // Resetear DESPUÉS de publicarlo
  }
}

// ====================================FUNCIONES================================
bool fun_tarar() {
  unsigned long inicio = millis();
  while (millis() - inicio < 3000) {  // máximo 3 segundos
    wdt_reset();                      // el tare bloquea: no dejar caer el WDT
    LoadCell_L1.tareNoDelay();
    if (LoadCell_L1.getTareStatus()) return true;
  }
  return false;  // timeout
}

void fun_updatEEprom(float L1) {
  PLC_Vars.calVal_L1 = L1;
  EEPROM.put(eeAddress, PLC_Vars);
}
