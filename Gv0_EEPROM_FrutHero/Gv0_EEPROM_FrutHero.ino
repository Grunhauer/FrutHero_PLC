// Grabar EEPROM Fruthero v0 2026-04-04
#include <EEPROM.h>

struct MyConfig{
  float calVal_L1;
};

void setup() {
  Serial.begin(115200);
  const int eeAddress = 0;
  MyConfig PLC_Vars = {
    222.00,  // scale calibration Value
  };
  EEPROM.put(eeAddress, PLC_Vars);
  delay(1000);
  EEPROM.get(eeAddress, PLC_Vars);
  
  Serial.println(PLC_Vars.calVal_L1);
}

void loop() {
  // put your main code here, to run repeatedly:

}
