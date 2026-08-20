#include <Arduino.h>
#include "DHT.h"

#define DHTPIN 4        // GPIO do ESP32
#define DHTTYPE DHT22   // Altere para DHT11 se necessário

DHT dht(DHTPIN, DHTTYPE);

void setup() {
  Serial.begin(115200);
  dht.begin();
  Serial.println("Sensor iniciado!");
}

void loop() {
  delay(2000);

  float temp = dht.readTemperature();
  float umid = dht.readHumidity();

  if (isnan(temp) || isnan(umid)) {
    Serial.println("Falha ao ler o sensor!");
    return;
  }

  Serial.printf("Temperatura: %.1f °C | Umidade: %.1f %%\n", temp, umid);
}