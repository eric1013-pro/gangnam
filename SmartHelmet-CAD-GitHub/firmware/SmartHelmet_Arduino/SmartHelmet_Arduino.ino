/*
 * SmartHelmet_Arduino.ino
 * Smart Safety Helmet Sensor Node (Arduino Uno R3 · 16MHz · 5V)
 *
 * [Hardware Consolidation Notice]
 *   - REMOVED: Front Green LED (D12, 150 Ohm) -> D12 unused
 *   - REMOVED: Rear Ultrasonic #2 (HC-SR04, D4/D5) -> D4, D5 unused
 *   - KEPT:    Upper Falling-Object HC-SR04 #1 (D2 TRIG, D3 ECHO)
 *              5-Way Inter-Shell Tactile Switches (D6~D10, INPUT_PULLUP)
 *              Single Front Red Warning LED (D11, 220 Ohm)
 *              Active Buzzer (D13 -> 1k Ohm -> 2N2222 + 1N4148)
 *              Internal Helmet Temp/Humidity Sensor (A0, 10k Ohm Pull-up)
 *              Optional MQ-2 Gas (A1) & KY-037 Sound (A2)
 *              Wired UART TX -> ATmega128 TPK-128V2.4 PE0 RXD0 (D1 TX, 9600bps)
 *
 * [Sensor Macro Toggle]
 *   Set DHT_SENSOR_TYPE to 22 for DHT22 (default) or 11 for DHT11 kit module.
 *
 * [Required Libraries in Arduino IDE]
 *   - DHT sensor library (Adafruit)
 *   - Adafruit Unified Sensor
 */

#include <Arduino.h>
#include <math.h>
#include <DHT.h>

// =========================================
// 1. Sensor Type & Hardware Pin Map
// =========================================

// 11 = DHT11 (active kit blue sensor), 22 = DHT22
#define DHT_SENSOR_TYPE 11

#if DHT_SENSOR_TYPE == 11
  #define DHT_MODEL DHT11
#else
  #define DHT_MODEL DHT22
#endif

// Optional MQ-2 gas sensor enable (0 = unmounted, 1 = mounted on A1)
#define ENABLE_MQ2 0

// Upper Falling-Object Ultrasonic #1 (NOTE: Rear HC-SR04 #2 on D4/D5 removed)
static const uint8_t PIN_TRIG_TOP   = 2;
static const uint8_t PIN_ECHO_TOP   = 3;

// 5-Way Inter-Shell Tactile Switches (Active Low with internal pull-up)
// Index: 1=NORTH(D6), 2=SOUTH(D7), 3=EAST(D8), 4=WEST(D9), 5=CROWN(D10)
static const uint8_t TACT_PINS[5] = {6, 7, 8, 9, 10};

// Local Visual/Acoustic Alarms (NOTE: Front Green LED on D12 removed)
static const uint8_t PIN_RED_LED    = 11;
static const uint8_t PIN_BUZZER     = 13;

// Internal Helmet Microclimate Sensor & Optional Analogs
static const uint8_t PIN_DHT_IN     = A0;
static const uint8_t PIN_MQ2_GAS    = A1;
static const uint8_t PIN_KY037_SND  = A2;

DHT dhtIn(PIN_DHT_IN, DHT_MODEL);

// =========================================
// 2. State Variables & Timing Intervals
// =========================================

// Fixed-point x10 integer values to minimize ATmega128 float overhead
int tempIn10 = 250;         // e.g., 250 = 25.0 C
int humIn10  = 600;         // e.g., 600 = 60.0 %
float currentTempC = 25.0f; // Used for ultrasonic speed-of-sound c(T)

uint8_t impactDir = 0;      // 0 = none, 1..5 = N/S/E/W/Crown
bool sensorValid = false;

bool fallingDetected = false;
int topDistCm = 300;
float prevTopDistCm = 300.0f;
unsigned long prevTopMs = 0;
unsigned long fallingHoldUntil = 0;

int gasPpm = 45;

unsigned long lastDhtMeasureMs = 0;
unsigned long lastSonicMs      = 0;
unsigned long lastImpactMs     = 0;
unsigned long lastTransmitMs   = 0;

static const unsigned long DHT_INTERVAL_MS      = 2200UL;
static const unsigned long SONIC_INTERVAL_MS    = 65UL;
static const unsigned long IMPACT_HOLD_MS       = 5000UL;
static const unsigned long FALLING_HOLD_MS      = 3000UL;
static const unsigned long TRANSMIT_INTERVAL_MS = 100UL;

// =========================================
// 3. Setup
// =========================================

void setup()
{
    Serial.begin(9600);

    pinMode(PIN_TRIG_TOP, OUTPUT);
    digitalWrite(PIN_TRIG_TOP, LOW);
    pinMode(PIN_ECHO_TOP, INPUT);

    for (uint8_t i = 0; i < 5; i++)
    {
        pinMode(TACT_PINS[i], INPUT_PULLUP);
    }

    pinMode(PIN_RED_LED, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_RED_LED, LOW);
    digitalWrite(PIN_BUZZER, LOW);

    dhtIn.begin();
}

// =========================================
// 4. 5-Way Inter-Shell Impact Detection
// =========================================

void checkImpactSwitches(unsigned long now)
{
    for (uint8_t i = 0; i < 5; i++)
    {
        if (digitalRead(TACT_PINS[i]) == LOW)
        {
            impactDir = i + 1; // 1=N, 2=S, 3=E, 4=W, 5=Crown
            lastImpactMs = now;
            break;
        }
    }

    if (impactDir != 0 && (now - lastImpactMs) >= IMPACT_HOLD_MS)
    {
        impactDir = 0;
    }
}

// =========================================
// 5. Internal DHT22 / DHT11 Measurement
// =========================================

void readInternalDht(unsigned long now)
{
    if ((now - lastDhtMeasureMs) >= DHT_INTERVAL_MS)
    {
        lastDhtMeasureMs = now;

        float temperature = dhtIn.readTemperature();
        float humidity    = dhtIn.readHumidity();

        if (isnan(temperature) || isnan(humidity))
        {
            sensorValid = false;
        }
        else
        {
            currentTempC = temperature;
            tempIn10 = (int)lroundf(temperature * 10.0f);
            humIn10  = (int)lroundf(humidity * 10.0f);
            sensorValid = true;
        }
    }
}

// =========================================
// 6. Upper Ultrasonic #1 (Temperature-Compensated)
// =========================================

void measureUpperUltrasonic(unsigned long now)
{
    if ((now - lastSonicMs) < SONIC_INTERVAL_MS)
    {
        return;
    }
    lastSonicMs = now;

    // 10us ultrasonic trigger pulse
    digitalWrite(PIN_TRIG_TOP, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG_TOP, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG_TOP, LOW);

    // Timeout 25ms (~4.2m max) to keep loop responsive
    unsigned long echoUs = pulseIn(PIN_ECHO_TOP, HIGH, 25000UL);
    if (echoUs > 0UL)
    {
        // Rudyk et al. linear speed-of-sound model: c(T) = 331.3 + 0.606*T (m/s)
        float tempForSound = sensorValid ? currentTempC : 20.0f;
        float speedMPerS = 331.3f + 0.606f * tempForSound;
        float distCmF = ((float)echoUs * (speedMPerS / 10000.0f)) * 0.5f;

        if (distCmF > 2.0f && distCmF <= 400.0f)
        {
            if (prevTopMs > 0UL && now > prevTopMs)
            {
                float dtSec = (float)(now - prevTopMs) / 1000.0f;
                float closingCmPerSec = (prevTopDistCm - distCmF) / dtSec;
                if (closingCmPerSec >= 120.0f && distCmF <= 260.0f)
                {
                    fallingDetected = true;
                    fallingHoldUntil = now + FALLING_HOLD_MS;
                }
            }
            topDistCm = (int)lroundf(distCmF);
            prevTopDistCm = distCmF;
            prevTopMs = now;
        }
    }

    if (fallingDetected && (long)(now - fallingHoldUntil) >= 0L)
    {
        fallingDetected = false;
    }
}

// =========================================
// 7. Optional MQ-2 Gas & Local Helmet Alarm
// =========================================

void updateOptionalAndAlarms(unsigned long now)
{
#if ENABLE_MQ2
    int rawGas = analogRead(PIN_MQ2_GAS);
    gasPpm = (int)map(rawGas, 0, 1023, 20, 800);
#else
    (void)PIN_MQ2_GAS;
    (void)PIN_KY037_SND;
    gasPpm = 45;
#endif

    bool critical = fallingDetected || (impactDir != 0) || (ENABLE_MQ2 && gasPpm >= 300);
    bool heatWarn = sensorValid && (tempIn10 >= 360); // >= 36.0 C local warning

    if (critical)
    {
        // IEC 60073 Fast Red Blink (2.5Hz) + Rapid Buzzer
        bool ledOn = ((now / 200UL) % 2UL) == 0UL;
        bool buzOn = ((now / 150UL) % 2UL) == 0UL;
        digitalWrite(PIN_RED_LED, ledOn ? HIGH : LOW);
        digitalWrite(PIN_BUZZER,  buzOn ? HIGH : LOW);
    }
    else if (heatWarn)
    {
        // IEC 60073 Slow Red Warning (1.0Hz) + Intermittent Buzzer
        bool ledOn = ((now / 500UL) % 2UL) == 0UL;
        bool buzOn = (now % 1000UL) < 150UL;
        digitalWrite(PIN_RED_LED, ledOn ? HIGH : LOW);
        digitalWrite(PIN_BUZZER,  buzOn ? HIGH : LOW);
    }
    else
    {
        digitalWrite(PIN_RED_LED, LOW);
        digitalWrite(PIN_BUZZER,  LOW);
    }
}

// =========================================
// 8. UART Packet Transmission to ATmega128
// =========================================
// Format: @<tempIn10>,<humIn10>,<impactDir>,<valid>,<falling>,<topDistCm>,<gasPpm>\n
// Example: @330,600,0,1,0,280,45

void transmitPacket(unsigned long now)
{
    if ((now - lastTransmitMs) >= TRANSMIT_INTERVAL_MS)
    {
        lastTransmitMs = now;

        Serial.print('@');
        Serial.print(tempIn10);
        Serial.print(',');
        Serial.print(humIn10);
        Serial.print(',');
        Serial.print(impactDir);
        Serial.print(',');
        Serial.print(sensorValid ? 1 : 0);
        Serial.print(',');
        Serial.print(fallingDetected ? 1 : 0);
        Serial.print(',');
        Serial.print(topDistCm);
        Serial.print(',');
        Serial.println(gasPpm);
    }
}

// =========================================
// 9. Main Loop
// =========================================

void loop()
{
    unsigned long now = millis();

    checkImpactSwitches(now);
    readInternalDht(now);
    measureUpperUltrasonic(now);
    updateOptionalAndAlarms(now);
    transmitPacket(now);
}
