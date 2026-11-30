#include <Wire.h>

void setup()
{
  Serial.begin(115200);
  Wire.begin(21, 22);   // SDA, SCL
  delay(1000);
  Serial.println("Procurando dispositivos I2C...");
}

void loop()
{
  int achados = 0;

  for (byte endereco = 1; endereco < 127; endereco++)
  {
    Wire.beginTransmission(endereco);
    if (Wire.endTransmission() == 0)
    {
      Serial.print("Encontrado: 0x");
      if (endereco < 16) Serial.print("0");
      Serial.println(endereco, HEX);
      achados++;
    }
  }

  if (achados == 0)
    Serial.println("Nenhum dispositivo. Confira SDA, SCL, VCC e GND.");

  Serial.println("---");
  delay(3000);
}