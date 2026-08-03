#include <OneWire.h>
#include <DallasTemperature.h>

// ── Configuration Constants ────────────────
#define ONE_WIRE_BUS 2

#define RELAY_PUMP    8   // Relay Module (Active LOW: LOW=ON, HIGH=OFF)
#define DIRECT_LED    9   // Direct Pin Connection (Active HIGH: HIGH=ON, LOW=OFF)
#define DIRECT_BUZZER 10  // Direct Pin Connection (Active HIGH: HIGH=ON, LOW=OFF)

#define TEMP_WARNING 30   // Cooling threshold (C)
#define TEMP_ALARM   35   // Absolute danger threshold (C)
#define RATE_LIMIT   2.0    // Critical rate-of-rise threshold (C/second)

// ── Rolling buffer for dT/dt ─────────────
#define BUFFER_SIZE 10
float tempBuffer[BUFFER_SIZE];
int bufferIndex = 0;
bool bufferFull = false;

// ── Objects ──────────────────────────────
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature tempSensor(&oneWire);

// ── State tracking ───────────────────────
bool pumpActive = false;
bool alarmActive = false;
bool shutdownDone = false;
float lastValidTemp = 25.0; // Keeps track of the last good reading to bypass disconnects

// ── Helper Function for Alarm Activation ──
void triggerAlarm() {
  digitalWrite(DIRECT_BUZZER, HIGH); // Turn Buzzer ON
  digitalWrite(DIRECT_LED, HIGH);    // Turn LED ON
  digitalWrite(RELAY_PUMP, LOW);     // Force Pump ON max cooling
  pumpActive = true;
  alarmActive = true;
  Serial.println(">>> ALARM ACTIVATED <<<");}

void setup() {
  Serial.begin(9600);

  pinMode(RELAY_PUMP, OUTPUT);
  pinMode(DIRECT_LED, OUTPUT);
  pinMode(DIRECT_BUZZER, OUTPUT);

  // Initialize hardware states to completely OFF
  digitalWrite(RELAY_PUMP, HIGH);   // Relay OFF (High = OFF)
  digitalWrite(DIRECT_LED, LOW);    // Direct Pin OFF (Low = OFF)
  digitalWrite(DIRECT_BUZZER, LOW); // Direct Pin OFF (Low = OFF)

  tempSensor.begin();

  // Initialize buffer with a reasonable baseline ambient temperature
  for (int i = 0; i < BUFFER_SIZE; i++) {
    tempBuffer[i] = 25.0;
  }

  Serial.println("=================================");
  Serial.println("  Thermal Runaway Safety System  ");
  Serial.println("=================================");
  Serial.println("Time(s) | Temp(C) | dT/dt | State");
  Serial.println("---------------------------------");
}

void loop() {
  static unsigned long lastTime = 0;
  static unsigned long elapsed = 0;

  // Enforce a strict 1-second sample loop execution interval
  if (millis() - lastTime < 1000) return;
  lastTime = millis();
  elapsed++;

  // Acquire Temperature Data
  tempSensor.requestTemperatures();
  float rawTemp = tempSensor.getTempCByIndex(0);

  // ── SOFT FILTER FOR SENSOR DISCONNECTS ──
  // Instead of halting and buzzing, we filter out intermittent bad reads
  float tempC;
  if (rawTemp == DEVICE_DISCONNECTED_C || rawTemp < -100) {
    tempC = lastValidTemp; // Fall back to previous valid reading seamlessly
  } else {
    tempC = rawTemp;       // Update valid baseline
    lastValidTemp = rawTemp;
  }

  // ── HARDWARE EMERGENCY LOCKDOWN ──
  if (shutdownDone) {
    Serial.print(elapsed);
    Serial.println("s | SYSTEM LOCKED: Permanent Emergency Shutdown Mode.");
    return; 
  }

  // Update rolling buffer
  tempBuffer[bufferIndex] = tempC;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  if (bufferIndex == 0) bufferFull = true;

  // Calculate dT/dt
  float dTdt = 0.0;
  if (bufferFull) {
    int oldest = bufferIndex; 
    int newest = (bufferIndex + BUFFER_SIZE - 1) % BUFFER_SIZE;
    dTdt = (tempBuffer[newest] - tempBuffer[oldest]) / (float)(BUFFER_SIZE - 1);
  }

  // ── 1. ALARM EVALUATION (Absolute Temp or Sustained Rate-of-Rise) ──
  static int rateBreachCounter = 0;

  if (tempC >= TEMP_ALARM) {
    if (!alarmActive) triggerAlarm();
  } 
  else if (dTdt >= RATE_LIMIT) {
    rateBreachCounter++;
    if (rateBreachCounter >= 2 && !alarmActive) { // Sustained over limit for 2 seconds
      triggerAlarm();
      Serial.print("Trigger: Sustained Critical Rate-of-Rise: ");
      Serial.print(dTdt, 2);
      Serial.println(" C/s");
    }
  } 
  else {
    rateBreachCounter = 0; 
  }

  // ── 2. RUNAWAY SUSTAINED DETECTION ──
  static int alarmSeconds = 0;
  if (alarmActive) {
    alarmSeconds++;
    if (alarmSeconds >= 10) {
      Serial.println(">>> CRITICAL RUNAWAY DETECTED: Hard System Lockdown Triggered!");
      digitalWrite(RELAY_PUMP, LOW);     
      digitalWrite(DIRECT_BUZZER, HIGH); 
      digitalWrite(DIRECT_LED, HIGH);    
      shutdownDone = true; 
      alarmSeconds = 0;
    }
  } else {
    alarmSeconds = 0;
  }

  // ── 3. CLEAR ALARMS (If things cool down before lockdown) ──
  if (alarmActive && !shutdownDone && tempC < TEMP_ALARM && dTdt < 0) {
    digitalWrite(DIRECT_BUZZER, LOW);  // Turn off Buzzer
    digitalWrite(DIRECT_LED, LOW);     // Turn off LED
    alarmActive = false;
    Serial.println(">>> Alarms De-escalated: Alarms Reset.");
  }

  // ── 4. WARNING & PUMP EVALUATION ──
  float warningClearThreshold = TEMP_WARNING + 2.0; // Clear early at 42.0C if actively cooling

  if (tempC >= TEMP_WARNING || alarmActive) {
    if (!pumpActive) {
      digitalWrite(RELAY_PUMP, LOW); // Pump ON
      pumpActive = true;
      Serial.println(">>> WARNING: Pump ON");
    }
  }
  // If we are below the threshold, OR under the 42°C mark and clearly cooling down
  else if (tempC < TEMP_WARNING || (tempC < warningClearThreshold && dTdt < 0)) {
    if (pumpActive) {
      digitalWrite(RELAY_PUMP, HIGH); // Pump OFF
      pumpActive = false;
      Serial.println(">>> NORMAL: Pump OFF");
    }
  }

  // ── 5. Status Output Display ──
  String state = "NORMAL";
  if (shutdownDone)     state = "SHUTDOWN";
  else if (alarmActive) state = "ALARM";
  else if (pumpActive)  state = "WARNING";

  Serial.print(elapsed); Serial.print("s | ");
  Serial.print(tempC, 2); Serial.print(" C | ");
  Serial.print(dTdt, 2); Serial.print(" C/s | ");
  Serial.println(state);
}