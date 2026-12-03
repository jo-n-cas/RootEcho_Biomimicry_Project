//Connect GNDs to GND rail, VCs to 5V rail
//A0: moisture sensor, A1: Piezo, A4: SDA from axelerometer, A5: SCL from axelerometer, D4: Temperature Sensor

#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>

// --- PINS & CONSTANTS ---
const int MOISTURE_PIN = A0;
const int PIEZO_PIN    = A1;
const int ONE_WIRE_BUS = 4;
const uint8_t MPU_ADDR = 0x68;

const int AIR_VALUE   = 509;
const int WATER_VALUE = 250;

// --- TIMING (milliseconds / microseconds) ---
const unsigned long INITIAL_BURST_MS  = 10000UL;   // 10-second piezo-only burst right on startup
const unsigned long REPEAT_BURST_MS   = 10000UL;   // 10-second piezo-only burst per cycle
const unsigned long BURST_EVERY_MS    = 600000UL;  // Repeat burst every 10 minutes (change if desired)
const unsigned long PIEZO_SAMPLE_US   = 1000UL;    // ~1000 Hz target during burst
const unsigned long OTHER_INTERVAL_MS = 2000UL;    // Every 2 seconds for moisture, temp, and MPU-6500

unsigned long lastBurstStartMs  = 0;
unsigned long burstDurationMs   = INITIAL_BURST_MS;
unsigned long lastPiezoSampleUs = 0;
unsigned long lastOtherReadMs   = 0;
bool piezoBurstActive           = true;

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature tempSensors(&oneWire);

void wakeMPU6500() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up
  Wire.endTransmission();
}

void readAndPrintOtherSensors(unsigned long nowMs) {
  // 1. Moisture (A0)
  int moistureRaw = analogRead(MOISTURE_PIN);
  int intervals = (AIR_VALUE - WATER_VALUE) / 3;
  const char* moistureState = "Mid";
  if (moistureRaw > WATER_VALUE && moistureRaw < (WATER_VALUE + intervals)) {
    moistureState = "Very Wet";
  } else if (moistureRaw >= (WATER_VALUE + intervals) && moistureRaw <= (AIR_VALUE - intervals)) {
    moistureState = "Wet";
  } else if (moistureRaw > (AIR_VALUE - intervals) && moistureRaw < AIR_VALUE) {
    moistureState = "Dry";
  }

  // 2. Temperature (D4)
  tempSensors.requestTemperatures();
  float tempC = tempSensors.getTempCByIndex(0);

  // 3. MPU-6500 (I2C 0x68)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true);
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float gX = ax / 16384.0;
  float gY = ay / 16384.0;
  float gZ = az / 16384.0;

  Serial.print("ENV,");
  Serial.print(nowMs);
  Serial.print(",moist:"); Serial.print(moistureRaw);
  Serial.print(" ("); Serial.print(moistureState); Serial.print(")");
  Serial.print(",temp_c:"); Serial.print(tempC, 2);
  Serial.print(",gX:"); Serial.print(gX, 2);
  Serial.print(",gY:"); Serial.print(gY, 2);
  Serial.print(",gZ:"); Serial.println(gZ, 2);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  wakeMPU6500();
  tempSensors.begin();

  unsigned long nowMs = millis();
  lastBurstStartMs = nowMs;
  lastPiezoSampleUs = micros();
  lastOtherReadMs = nowMs;
  piezoBurstActive = true;

  Serial.println("PIEZO_BURST_START");
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  // Trigger periodic bursts after the initial startup burst
  if (!piezoBurstActive && (nowMs - lastBurstStartMs >= BURST_EVERY_MS)) {
    lastBurstStartMs = nowMs;
    burstDurationMs = REPEAT_BURST_MS;
    lastPiezoSampleUs = nowUs;
    piezoBurstActive = true;
    Serial.println("PIEZO_BURST_START");
  }

  // During a burst: ONLY read and stream the piezo sensor
  if (piezoBurstActive) {
    if (nowMs - lastBurstStartMs >= burstDurationMs) {
      piezoBurstActive = false;
      lastOtherReadMs = nowMs;
      Serial.println("PIEZO_BURST_END");
    } else if (nowUs - lastPiezoSampleUs >= PIEZO_SAMPLE_US) {
      lastPiezoSampleUs = nowUs;
      int piezoVal = analogRead(PIEZO_PIN);
      Serial.print("P,");
      Serial.print(nowUs);
      Serial.print(",");
      Serial.println(piezoVal);
    }
    return; // Skip other sensors during the burst
  }

  // Outside a burst: read moisture, temperature, and MPU-6500 every 2 seconds
  if (nowMs - lastOtherReadMs >= OTHER_INTERVAL_MS) {
    lastOtherReadMs = nowMs;
    readAndPrintOtherSensors(nowMs);
  }
}