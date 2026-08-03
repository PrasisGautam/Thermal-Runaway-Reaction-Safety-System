#include <OneWire.h>
#include <DallasTemperature.h>

#define ONE_WIRE_BUS 2

// ---------- Rolling buffer ----------
#define BUFFER_SIZE 10

float tempBuffer[BUFFER_SIZE];
int bufferIndex = 0;
bool bufferFull = false;

// ---------- Sensor ----------
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensor(&oneWire);

// ---------- Variables ----------
float lastValidTemp = 25.0;

void setup() {
  Serial.begin(9600);
  sensor.begin();

  // Initialize buffer
  for (int i = 0; i < BUFFER_SIZE; i++) {
    tempBuffer[i] = 25.0;
  }

  Serial.println("=========================================");
  Serial.println(" Time(s)\tTemp (C)\tdT/dt (C/s)");
  Serial.println("=========================================");
}

void loop() {
  static unsigned long lastTime = 0;
  static unsigned long elapsed = 0;

  // Sample every second
  if (millis() - lastTime < 1000)
    return;

  lastTime = millis();
  elapsed++;

  // Read temperature
  sensor.requestTemperatures();
  float rawTemp = sensor.getTempCByIndex(0);

  float tempC;

  // Handle bad readings
  if (rawTemp == DEVICE_DISCONNECTED_C || rawTemp < -100) {
    tempC = lastValidTemp;
  } else {
    tempC = rawTemp;
    lastValidTemp = tempC;
  }

  // Store in rolling buffer
  tempBuffer[bufferIndex] = tempC;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;

  if (bufferIndex == 0)
    bufferFull = true;

  // Calculate dT/dt
  float dTdt = 0.0;

  if (bufferFull) {
    int oldest = bufferIndex;
    int newest = (bufferIndex + BUFFER_SIZE - 1) % BUFFER_SIZE;

    dTdt = (tempBuffer[newest] - tempBuffer[oldest]) / (BUFFER_SIZE - 1);
  }

  // Print data
  Serial.print(elapsed);
  Serial.print("\t\t");

  Serial.print(tempC, 2);
  Serial.print("\t\t");

  Serial.println(dTdt, 3);
}