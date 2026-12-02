/*
 * main.c
 * Smart Safety Helmet Central Monitoring Station (ATmega128 · TPK-128V2.4)
 *
 * [Hardware Architecture — Conflict-Free TPK-128V2.4 Course Standard]
 *   - CPU Clock  : F_CPU = 14.7456 MHz (Course Ch 3/8/10 -> UBRR0 = 95, 0.0% UART error)
 *   - UART0      : PE0 (RXD0), PE1 (TXD0) [J15] <- Arduino Uno D1 TX (9600-8N1)
 *   - LCD (16x2) : PA0~PA7 [J18->J28] + PC0~PC2 [J19->J27] (tpk_lcd8.h)
 *   - 8x LED     : PD0~PD7 [J20->J29] Active Low (Worker W1~W8 status)
 *   - 7-Seg FND  : PB0~PB7 [J16->J31] + PG0~PG3 [J17->J30] (CA Active Low, T/C2 scan)
 *   - Ext Tacts  : PE4~PE7 [J4 X4~X7, INT4~INT7] (FND mode / worker / ack / EEPROM view)
 *   - Buzzer     : PE3 [J32 BUZZER, TR5 driver]
 *   - Ext DHT    : PF1 [J14 PF1, 10k Ohm pull-up, Timer3 timing]
 *   - Ext Red LED: PF2 [J14 PF2, 330 Ohm series, Optional external alarm LED]
 *   - JTAG Saved : PF4~PF7 left completely untouched
 *   - Removed    : Rear HC-SR04 #2 & Helmet Green LED (D12) removed from system
 *
 * [Sensor Macro Toggle]
 *   #define DHT_SENSOR_TYPE 22 -> DHT22 (default)
 *   #define DHT_SENSOR_TYPE 11 -> DHT11 (kit blue sensor)
 */

#ifndef F_CPU
#define F_CPU 14745600UL
#endif

// 11 = DHT11 (active kit blue sensor), 22 = DHT22
#ifndef DHT_SENSOR_TYPE
#define DHT_SENSOR_TYPE 11
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdint.h>
#include <stdlib.h>

#include "tpk_lcd8.h"

// =========================================
// 1. Pin & System Threshold Configuration
// =========================================

#define EXT_DHT_PORT    PORTF
#define EXT_DHT_DDR     DDRF
#define EXT_DHT_PINREG  PINF
#define EXT_DHT_BIT     PF1      /* J14 PF1 (10k Ohm external pull-up) */

#define EXT_LED_PORT    PORTF
#define EXT_LED_DDR     DDRF
#define EXT_LED_BIT     PF2      /* J14 PF2 (Optional 330 Ohm red alarm LED) */

#define BUZZER_PORT     PORTE
#define BUZZER_DDR      DDRE
#define BUZZER_BIT      PE3      /* J32 Onboard Active Buzzer (TR5) */

#define BAUD            9600UL
#define UBRR_VALUE      ((F_CPU / (16UL * BAUD)) - 1UL) /* 95 @ 14.7456MHz */

// Timer3 tick conversion (prescaler 8: 1.8432MHz @ 14.7456MHz, 2.0MHz @ 16MHz)
#define T3_TICKS_US(us) ((uint16_t)(((uint32_t)(us) * (F_CPU / 800UL)) / 10000UL))

// All temperature & humidity values are scaled x10 (30 = +3.0 C)
#define HEAT_THRESHOLD          30
#define USE_ABSOLUTE_LIMIT      0
#define ABSOLUTE_LIMIT          380  /* 38.0 C */

// 0 = <25C graceful fallback (prevents false alarm in cool 20C classroom demos)
// 1 = Strict 25~40C / 25~100% table range alarm
#define STRICT_TABLE_RANGE_ALARM 0

#define STARTUP_GRACE_MS        3500UL
#define SENSOR_INTERVAL_MS      2200UL
#define UART_TIMEOUT_MS         1000UL
#define GAS_DANGER_PPM          300

// =========================================
// 2. Runtime State Variables
// =========================================

typedef enum {
    ALARM_SAFE = 0,
    ALARM_HEAT_DIFF,
    ALARM_HEAT_ABS,
    ALARM_IMPACT,
    ALARM_FALLING,
    ALARM_GAS,
    ALARM_UART_ERR,
    ALARM_SENSOR_ERR,
    ALARM_RANGE_ERR
} AlarmReason;

typedef enum {
    FND_MODE_CODE = 0,
    FND_MODE_HI_IN,
    FND_MODE_HI_OUT,
    FND_MODE_DELTA
} FndMode;

static int16_t tempIn  = 250;
static int16_t humIn   = 600;
static int16_t tempOut = 250;
static int16_t humOut  = 600;

static uint16_t heatIndexIn  = 250;
static uint16_t heatIndexOut = 250;
static uint16_t heatLimit    = 280;

static uint8_t  impactDir      = 0;
static uint8_t  fallingFlag    = 0;
static int16_t  topDistCm      = 300;
static int16_t  gasPpm         = 45;
static uint8_t  internalValid  = 0;
static uint8_t  externalValid  = 0;
static uint8_t  receivedPacket = 0;

static AlarmReason activeReason = ALARM_SAFE;
static AlarmReason lastLoggedReason = ALARM_SAFE;
static uint8_t  alarmMuted      = 0;
static uint8_t  selectedWorker  = 1; /* 1..8 */
static FndMode  fndMode         = FND_MODE_CODE;
static uint8_t  showLogBanner   = 0;
static uint32_t logBannerUntil  = 0;

static uint32_t lastMeasureMs = 0;
static uint32_t lastReceiveMs = 0;

volatile uint32_t systemMillis = 0;
volatile uint8_t  goldenSec    = 0;
volatile uint8_t  t0SubTick    = 0;
volatile uint8_t  blinkToggle  = 0;

// External Interrupt switch event flags (Course Ch 7 short-ISR pattern)
volatile uint8_t flagBtnX4 = 0;
volatile uint8_t flagBtnX5 = 0;
volatile uint8_t flagBtnX6 = 0;
volatile uint8_t flagBtnX7 = 0;

// UART0 RX Ring Buffer (Course Ch 10)
#define RX_BUFFER_SIZE 64
volatile uint8_t rxBuffer[RX_BUFFER_SIZE];
volatile uint8_t rxHead = 0;
volatile uint8_t rxTail = 0;

static char    receiveBuffer[44];
static uint8_t receiveIndex = 0;
static uint8_t receiving    = 0;

// Common Anode 7-Segment LUT (Active Low: 0 = Segment ON)
// Bit order: dp g f e d c b a
static const uint8_t FND_FONT_DIGITS[10] PROGMEM = {
    0xC0, 0xF9, 0xA4, 0xB0, 0x99,
    0x92, 0x82, 0xF8, 0x80, 0x90
};
#define FND_CHAR_BLANK 0xFF
#define FND_CHAR_H     0x89
#define FND_CHAR_F     0x8E
#define FND_CHAR_E     0x86
#define FND_CHAR_I     0xCF
#define FND_CHAR_O     0xC0
#define FND_CHAR_A     0x88
#define FND_CHAR_G     0x82
#define FND_CHAR_U     0xC1
#define FND_CHAR_S     0x92
#define FND_CHAR_C     0xC6
#define FND_CHAR_DASH  0xBF

volatile uint8_t fndDigits[4] = {0xFF, 0xFF, 0xFF, 0xFF};
static   uint8_t fndScanPos   = 0;

// Dirty-checked 16x2 LCD line buffers
static char lcdCurLine1[17] = "                ";
static char lcdCurLine2[17] = "                ";

// =========================================
// 3. 16x16 PROGMEM Heat Index Table (512 Bytes)
// =========================================
// Rows : RH 25%..100% in 5% steps
// Cols : Temp 25C..40C in 1C steps
// Value: Apparent Temperature (Heat Index) * 10

const uint16_t heatIndexTable[16][16] PROGMEM = {
/* Temp:  25   26   27   28   29   30   31   32   33   34   35   36   37   38   39   40 */
/* 25% */ {222,231,240,249,258,267,276,285, 295,304,313,322,331,340,350,359},
/* 30% */ {228,237,246,255,265,274,283,292, 302,311,320,330,339,348,358,367},
/* 35% */ {233,242,252,261,270,280,289,299, 308,318,327,337,346,356,365,375},
/* 40% */ {238,247,257,266,276,285,295,304, 314,324,333,343,353,362,372,382},
/* 45% */ {242,252,261,271,281,290,300,310, 320,329,339,349,359,369,378,388},
/* 50% */ {246,256,266,276,286,295,305,315, 325,335,345,354,364,374,384,394},
/* 55% */ {251,260,270,280,290,300,310,320, 330,340,350,360,370,380,390,400},
/* 60% */ {255,265,275,284,294,304,314,324, 335,345,355,365,375,385,395,405},
/* 65% */ {259,269,279,289,299,309,319,329, 339,349,359,369,380,390,400,410},
/* 70% */ {262,272,282,293,303,313,323,333, 343,354,364,374,384,395,405,415},
/* 75% */ {266,276,286,297,307,317,327,337, 348,358,368,378,389,399,409,420},
/* 80% */ {270,280,290,300,311,321,331,341, 352,362,372,383,393,404,414,424},
/* 85% */ {273,284,294,304,314,325,335,345, 356,366,377,387,397,408,418,429},
/* 90% */ {277,287,297,308,318,329,339,349, 360,370,381,391,402,412,423,433},
/* 95% */ {280,291,301,311,322,332,343,353, 364,374,385,395,406,416,427,437},
/*100% */ {284,294,305,315,326,336,346,357, 367,378,389,399,410,420,431,441}
};

// =========================================
// 4. Timers & Millisecond Timebase
// =========================================

void timer_init(void)
{
    // Timer0 CTC: 14.7456MHz / 1024 / 225 = 64.000 Hz (Course Ch 8)
    TCCR0 = (1 << WGM01) | (1 << CS02) | (1 << CS01) | (1 << CS00);
    OCR0  = 224;
    TIMSK |= (1 << OCIE0);

    // Timer1 CTC: clk/8 -> 1ms exact tick
    TCCR1A = 0;
    TCNT1  = 0;
    OCR1A  = (uint16_t)((F_CPU / 8UL / 1000UL) - 1UL);
    TCCR1B = (1 << WGM12) | (1 << CS11);
    TIMSK |= (1 << OCIE1A);

    // Timer2 CTC: clk/256 -> ~2.0ms FND multiplexing scan
    TCCR2 = (1 << WGM21) | (1 << CS22);
    OCR2  = (uint8_t)((F_CPU / 256UL / 500UL) - 1UL);
    TIMSK |= (1 << OCIE2);

    // Timer3 Normal: clk/8 for sub-microsecond DHT22/DHT11 pulse capture
    TCCR3A = 0;
    TCNT3  = 0;
    TCCR3B = (1 << CS31);
}

ISR(TIMER0_COMP_vect)
{
    t0SubTick++;
    if ((t0SubTick % 16U) == 0U) {
        blinkToggle ^= 1U;
    }
    if (t0SubTick >= 64U) {
        t0SubTick = 0;
        if (activeReason != ALARM_SAFE && goldenSec < 99U) {
            goldenSec++;
        } else if (activeReason == ALARM_SAFE) {
            goldenSec = 0;
        }
    }
}

ISR(TIMER1_COMPA_vect)
{
    systemMillis++;
}

ISR(TIMER2_COMP_vect)
{
    // Disable all 4 Common-Anode digit transistors first to prevent ghosting
    PORTG = (uint8_t)((PORTG & 0xF0U) | 0x0FU);
    PORTB = fndDigits[fndScanPos];
    PORTG = (uint8_t)((PORTG & 0xF0U) | ((uint8_t)~(1U << fndScanPos) & 0x0FU));
    fndScanPos = (uint8_t)((fndScanPos + 1U) & 0x03U);
}

uint32_t millis_avr(void)
{
    uint32_t value;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        value = systemMillis;
    }
    return value;
}

// =========================================
// 5. Internal 4KB EEPROM Safe Logger (Ch 13)
// =========================================

#define EEPROM_ADDR_REASON  0x0010U
#define EEPROM_ADDR_WORKER  0x0011U

static void eeprom_safe_write_byte(uint16_t addr, uint8_t data)
{
    while (EECR & (1 << EEWE)) {
        ;
    }
    EEAR = addr;
    EEDR = data;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        EECR |= (1 << EEMWE);
        EECR |= (1 << EEWE);
    }
}

static uint8_t eeprom_safe_read_byte(uint16_t addr)
{
    while (EECR & (1 << EEWE)) {
        ;
    }
    EEAR = addr;
    EECR |= (1 << EERE);
    return EEDR;
}

// =========================================
// 6. External Interrupts INT4~INT7 (Ch 7)
// =========================================

void ext_int_init(void)
{
    DDRE &= ~((1 << PE4) | (1 << PE5) | (1 << PE6) | (1 << PE7));
    PORTE |= (1 << PE4) | (1 << PE5) | (1 << PE6) | (1 << PE7);

    // Falling edge trigger on INT4~INT7
    EICRB = 0xAA;
    EIMSK |= (1 << INT4) | (1 << INT5) | (1 << INT6) | (1 << INT7);
}

ISR(INT4_vect) { flagBtnX4 = 1; }
ISR(INT5_vect) { flagBtnX5 = 1; }
ISR(INT6_vect) { flagBtnX6 = 1; }
ISR(INT7_vect) { flagBtnX7 = 1; }

// =========================================
// 7. UART0 RX Ring Buffer & CSV Parser (Ch 10)
// =========================================

void UART_init(void)
{
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
    UBRR0L = (uint8_t)UBRR_VALUE;
    UCSR0A = 0;
    UCSR0B = (1 << RXEN0) | (1 << RXCIE0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); /* 8N1 */
}

ISR(USART0_RX_vect)
{
    uint8_t status = UCSR0A;
    uint8_t data   = UDR0;

    if (status & ((1 << FE0) | (1 << DOR0) | (1 << UPE0))) {
        return;
    }

    uint8_t next = (uint8_t)((rxHead + 1U) % RX_BUFFER_SIZE);
    if (next != rxTail) {
        rxBuffer[rxHead] = data;
        rxHead = next;
    }
}

int16_t UART_receive(void)
{
    uint8_t data;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (rxHead == rxTail) {
            return -1;
        }
        data = rxBuffer[rxTail];
        rxTail = (uint8_t)((rxTail + 1U) % RX_BUFFER_SIZE);
    }
    return (int16_t)data;
}

static uint8_t parse_csv_packet(const char *buf, int16_t *fields, uint8_t maxFields)
{
    uint8_t count = 0;
    const char *p = buf;

    while (*p != '\0' && count < maxFields) {
        char *endPtr = NULL;
        long v = strtol(p, &endPtr, 10);
        if (endPtr == p) {
            return 0;
        }
        fields[count++] = (int16_t)v;
        if (*endPtr == ',') {
            p = endPtr + 1;
        } else if (*endPtr == '\0') {
            break;
        } else {
            return 0;
        }
    }
    return count;
}

void receiveArduinoData(void)
{
    int16_t value;

    while ((value = UART_receive()) >= 0) {
        char ch = (char)value;

        if (ch == '@') {
            receiveIndex = 0;
            receiving    = 1;
            continue;
        }
        if (!receiving || ch == '\r') {
            continue;
        }

        if (ch == '\n') {
            receiveBuffer[receiveIndex] = '\0';

            int16_t f[7] = {0};
            uint8_t n = parse_csv_packet(receiveBuffer, f, 7);

            // Supports both 4-field (@t,h,imp,valid) and 7-field (@t,h,imp,valid,fall,dist,gas)
            if (n >= 4 &&
                f[0] >= -400 && f[0] <= 800 &&
                f[1] >= 0    && f[1] <= 1000 &&
                f[2] >= 0    && f[2] <= 5 &&
                (f[3] == 0 || f[3] == 1))
            {
                tempIn        = f[0];
                humIn         = f[1];
                impactDir     = (uint8_t)f[2];
                internalValid = (uint8_t)f[3];
                fallingFlag   = (n >= 5 && f[4] != 0) ? 1U : 0U;
                topDistCm     = (n >= 6) ? f[5] : 300;
                gasPpm        = (n >= 7) ? f[6] : 45;

                lastReceiveMs  = millis_avr();
                receivedPacket = 1U;
            }

            receiveIndex = 0;
            receiving    = 0;
        } else if (receiveIndex < (uint8_t)(sizeof(receiveBuffer) - 1U)) {
            receiveBuffer[receiveIndex++] = ch;
        } else {
            receiveIndex = 0;
            receiving    = 0;
        }
    }
}

// =========================================
// 8. External DHT22 / DHT11 Reader (PF1 + Timer3)
// =========================================

static uint8_t DHT_waitLevel(uint8_t level, uint16_t timeout_us)
{
    uint16_t start = TCNT3;
    uint16_t limit = T3_TICKS_US(timeout_us);

    while ((((EXT_DHT_PINREG & (1 << EXT_DHT_BIT)) != 0U) ? 1U : 0U) != level) {
        if ((uint16_t)(TCNT3 - start) >= limit) {
            return 0U;
        }
    }
    return 1U;
}

uint8_t DHT_read_external(int16_t *temperature, int16_t *humidity)
{
    uint8_t data[5] = {0, 0, 0, 0, 0};

    // Host Start Signal: output LOW (2ms for DHT22, 20ms for DHT11)
    EXT_DHT_PORT &= ~(1 << EXT_DHT_BIT);
    EXT_DHT_DDR  |=  (1 << EXT_DHT_BIT);
#if DHT_SENSOR_TYPE == 11
    _delay_ms(20);
#else
    _delay_ms(2);
#endif

    // Release bus to input (10k Ohm external pull-up required)
    EXT_DHT_DDR  &= ~(1 << EXT_DHT_BIT);
    _delay_us(30);

    uint8_t ok = 1U;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        if (!DHT_waitLevel(0, 120) ||
            !DHT_waitLevel(1, 120) ||
            !DHT_waitLevel(0, 120))
        {
            ok = 0U;
        }
        else
        {
            uint16_t bitThreshold = T3_TICKS_US(50);
            for (uint8_t i = 0; i < 40U; i++) {
                if (!DHT_waitLevel(1, 120)) {
                    ok = 0U;
                    break;
                }
                uint16_t start = TCNT3;
                if (!DHT_waitLevel(0, 120)) {
                    ok = 0U;
                    break;
                }
                uint16_t pulseTicks = (uint16_t)(TCNT3 - start);
                data[i >> 3] <<= 1;
                if (pulseTicks > bitThreshold) {
                    data[i >> 3] |= 1U;
                }
            }
        }
    }

    if (!ok) {
        return 0U;
    }

    uint8_t checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (checksum != data[4]) {
        return 0U;
    }

#if DHT_SENSOR_TYPE == 11
    int16_t h = (int16_t)data[0] * 10 + (data[1] < 10U ? (int16_t)data[1] : 0);
    int16_t t = (int16_t)data[2] * 10 + (data[3] < 10U ? (int16_t)data[3] : 0);
    if (h < 0 || h > 1000 || t < 0 || t > 600) {
        return 0U;
    }
#else
    int16_t h = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    int16_t t = (int16_t)(((uint16_t)(data[2] & 0x7FU) << 8) | data[3]);
    if (data[2] & 0x80U) {
        t = (int16_t)(-t);
    }
    if (h < 0 || h > 1000 || t < -400 || t > 800) {
        return 0U;
    }
#endif

    *temperature = t;
    *humidity    = h;
    return 1U;
}

// =========================================
// 9. Heat Index Table Lookup (PROGMEM)
// =========================================

uint16_t getHeatIndex(int16_t temperature, int16_t humidity)
{
    if (temperature < 250 || temperature > 400 ||
        humidity < 250    || humidity > 1000)
    {
#if STRICT_TABLE_RANGE_ALARM
        return 0U;
#else
        if (temperature < 250 && temperature >= -400 && humidity >= 0 && humidity <= 1000) {
            return (uint16_t)(temperature < 0 ? 0 : temperature);
        }
        return 0U;
#endif
    }

    uint8_t col = (uint8_t)((temperature - 250 + 5) / 10);
    uint8_t row = (uint8_t)((humidity - 250 + 25) / 50);

    return pgm_read_word(&heatIndexTable[row][col]);
}

// =========================================
// 10. LEDs, Buzzer, FND & LCD Rendering
// =========================================

static void outputs_init(void)
{
    // 8x Worker Green LEDs on PORTD (J20->J29, Active Low -> 0xFF all off)
    DDRD  = 0xFF;
    PORTD = 0xFF;

    // 4-Digit CA 7-Segment FND on PORTB + PORTG 0..3
    DDRB   = 0xFF;
    PORTB  = 0xFF;
    DDRG  |= 0x0F;
    PORTG |= 0x0F;

    // Onboard Buzzer (PE3) + Optional External Red Alarm LED (PF2)
    BUZZER_DDR   |=  (1 << BUZZER_BIT);
    BUZZER_PORT  &= ~(1 << BUZZER_BIT);

    EXT_LED_DDR  |=  (1 << EXT_LED_BIT);
    EXT_LED_PORT &= ~(1 << EXT_LED_BIT);

    // External DHT pin input (high-Z, uses external 10k pull-up)
    EXT_DHT_DDR  &= ~(1 << EXT_DHT_BIT);
    EXT_DHT_PORT &= ~(1 << EXT_DHT_BIT);
}

static void alarm_set(uint8_t on)
{
    if (on && !alarmMuted) {
        BUZZER_PORT  |=  (1 << BUZZER_BIT);
        EXT_LED_PORT |=  (1 << EXT_LED_BIT);
    } else if (on && alarmMuted) {
        BUZZER_PORT  &= ~(1 << BUZZER_BIT);
        EXT_LED_PORT |=  (1 << EXT_LED_BIT);
    } else {
        BUZZER_PORT  &= ~(1 << BUZZER_BIT);
        EXT_LED_PORT &= ~(1 << EXT_LED_BIT);
    }
}

static uint8_t encode_fnd_digit(uint8_t d, uint8_t dp)
{
    uint8_t seg = pgm_read_byte(&FND_FONT_DIGITS[d % 10U]);
    if (dp) {
        seg &= (uint8_t)~0x80U;
    }
    return seg;
}

static void update_fnd_buffer(void)
{
    uint8_t d0 = FND_CHAR_BLANK;
    uint8_t d1 = FND_CHAR_BLANK;
    uint8_t d2 = FND_CHAR_BLANK;
    uint8_t d3 = FND_CHAR_BLANK;

    if (fndMode == FND_MODE_CODE) {
        d0 = encode_fnd_digit(0U, 0U);
        d1 = encode_fnd_digit(selectedWorker, 1U);
        if (activeReason == ALARM_SAFE) {
            d2 = FND_CHAR_O;
            d3 = FND_CHAR_DASH;
        } else if (activeReason == ALARM_FALLING) {
            d2 = FND_CHAR_F;
            d3 = encode_fnd_digit(1U, 0U);
        } else if (activeReason == ALARM_IMPACT) {
            d2 = FND_CHAR_A;
            d3 = encode_fnd_digit(impactDir, 0U);
        } else if (activeReason == ALARM_GAS) {
            d2 = FND_CHAR_G;
            d3 = encode_fnd_digit(1U, 0U);
        } else if (activeReason == ALARM_HEAT_DIFF || activeReason == ALARM_HEAT_ABS) {
            d2 = FND_CHAR_H;
            d3 = encode_fnd_digit(1U, 0U);
        } else {
            d2 = FND_CHAR_E;
            d3 = encode_fnd_digit((uint8_t)activeReason, 0U);
        }
    } else {
        uint16_t val10 = 0;
        if (fndMode == FND_MODE_HI_IN) {
            val10 = heatIndexIn;
        } else if (fndMode == FND_MODE_HI_OUT) {
            val10 = heatIndexOut;
        } else {
            int16_t diff = (int16_t)heatIndexIn - (int16_t)heatIndexOut;
            val10 = (uint16_t)(diff < 0 ? 0 : diff);
        }
        d0 = FND_CHAR_H;
        d1 = encode_fnd_digit((uint8_t)((val10 / 100U) % 10U), 0U);
        d2 = encode_fnd_digit((uint8_t)((val10 / 10U) % 10U), 1U);
        d3 = encode_fnd_digit((uint8_t)(val10 % 10U), 0U);
    }

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        fndDigits[0] = d0;
        fndDigits[1] = d1;
        fndDigits[2] = d2;
        fndDigits[3] = d3;
    }
}

static void update_worker_leds(void)
{
    // Active Low: W1~W8 mapped to PD0~PD7 (0 = LED ON, 1 = LED OFF)
    uint8_t mask = 0x00U;
    if (activeReason != ALARM_SAFE) {
        if (blinkToggle) {
            mask |= (uint8_t)(1U << (selectedWorker - 1U));
        }
    }
    PORTD = mask;
}

static void format_temp10(char *dst, int16_t val10)
{
    int16_t v = val10;
    if (v < 0) v = 0;
    if (v > 999) v = 999;
    dst[0] = (char)('0' + ((v / 100) % 10));
    dst[1] = (char)('0' + ((v / 10) % 10));
    dst[2] = '.';
    dst[3] = (char)('0' + (v % 10));
}

static void format_16_padded(char *out17, const char *src)
{
    uint8_t i = 0;
    while (i < 16U && src[i] != '\0') {
        out17[i] = src[i];
        i++;
    }
    while (i < 16U) {
        out17[i++] = ' ';
    }
    out17[16] = '\0';
}

static void lcd_write_if_changed(const char *raw1, const char *raw2)
{
    char next1[17];
    char next2[17];
    format_16_padded(next1, raw1);
    format_16_padded(next2, raw2);

    uint8_t dirty1 = 0U;
    uint8_t dirty2 = 0U;
    for (uint8_t i = 0; i < 16U; i++) {
        if (next1[i] != lcdCurLine1[i]) dirty1 = 1U;
        if (next2[i] != lcdCurLine2[i]) dirty2 = 1U;
    }

    if (dirty1) {
        lcd_display_position(1, 1);
        lcd_string(next1);
        for (uint8_t i = 0; i < 17U; i++) lcdCurLine1[i] = next1[i];
    }
    if (dirty2) {
        lcd_display_position(2, 1);
        lcd_string(next2);
        for (uint8_t i = 0; i < 17U; i++) lcdCurLine2[i] = next2[i];
    }
}

static void update_lcd_status(uint32_t now)
{
    if (showLogBanner && (int32_t)(now - logBannerUntil) >= 0) {
        showLogBanner = 0U;
    }

    if (showLogBanner) {
        uint8_t savedReason = eeprom_safe_read_byte(EEPROM_ADDR_REASON);
        uint8_t savedWorker = eeprom_safe_read_byte(EEPROM_ADDR_WORKER);
        char l1[17] = "EEPROM LAST LOG ";
        char l2[17] = "W0 CODE:00      ";
        l2[1] = (char)('0' + ((savedWorker >= 1U && savedWorker <= 8U) ? savedWorker : 1U));
        l2[8] = (char)('0' + ((savedReason / 10U) % 10U));
        l2[9] = (char)('0' + (savedReason % 10U));
        lcd_write_if_changed(l1, l2);
        return;
    }

    char hiInStr[5];
    char hiOutStr[5];
    format_temp10(hiInStr,  (int16_t)heatIndexIn);
    format_temp10(hiOutStr, (int16_t)heatIndexOut);

    char l1[17];
    char l2[17];

    switch (activeReason) {
        case ALARM_FALLING:
            format_16_padded(l1, "WARNING: FALLING");
            format_16_padded(l2, "W1 HEAD OVERHEAD");
            break;
        case ALARM_IMPACT:
            format_16_padded(l1, "ALERT: TACT HIT ");
            format_16_padded(l2, "W1 IMPACT ALARM ");
            break;
        case ALARM_GAS:
            format_16_padded(l1, "DANGER: GAS LEAK");
            format_16_padded(l2, "W1 MQ2 >=300 PPM");
            break;
        case ALARM_HEAT_DIFF:
        case ALARM_HEAT_ABS:
            format_16_padded(l1, "W01:HEAT! IN    ");
            l1[1]  = (char)('0' + ((selectedWorker / 10U) % 10U));
            l1[2]  = (char)('0' + (selectedWorker % 10U));
            l1[12] = hiInStr[0];
            l1[13] = hiInStr[1];
            l1[14] = hiInStr[2];
            l1[15] = hiInStr[3];
            format_16_padded(l2, "OUT     LIM+3.0C");
            l2[3] = hiOutStr[0];
            l2[4] = hiOutStr[1];
            l2[5] = hiOutStr[2];
            l2[6] = hiOutStr[3];
            break;
        case ALARM_UART_ERR:
            format_16_padded(l1, "ERR: UART LINK  ");
            format_16_padded(l2, "CHECK UNO TX-PE0");
            break;
        case ALARM_SENSOR_ERR:
            format_16_padded(l1, "ERR: DHT SENSOR ");
            format_16_padded(l2, internalValid ? "EXT PF1 NO DATA " : "INT UNO NO DATA ");
            break;
        case ALARM_RANGE_ERR:
            format_16_padded(l1, "ERR: HI RANGE   ");
            format_16_padded(l2, "OUT OF 25-40C   ");
            break;
        default:
            format_16_padded(l1, "SAFE HI:        ");
            l1[8]  = hiInStr[0];
            l1[9]  = hiInStr[1];
            l1[10] = hiInStr[2];
            l1[11] = hiInStr[3];
            l1[12] = 'C';
            format_16_padded(l2, "OUT:            ");
            l2[4] = hiOutStr[0];
            l2[5] = hiOutStr[1];
            l2[6] = hiOutStr[2];
            l2[7] = hiOutStr[3];
            l2[8] = 'C';
            l2[10] = 'O';
            l2[11] = 'K';
            break;
    }

    lcd_write_if_changed(l1, l2);
}

// =========================================
// 11. Alarm Judgment & Tact Switch Handlers
// =========================================

static void handle_control_buttons(uint32_t now)
{
    if (flagBtnX4) {
        flagBtnX4 = 0U;
        fndMode = (FndMode)((fndMode + 1U) % 4U);
    }
    if (flagBtnX5) {
        flagBtnX5 = 0U;
        selectedWorker = (uint8_t)((selectedWorker % 8U) + 1U);
    }
    if (flagBtnX6) {
        flagBtnX6 = 0U;
        alarmMuted ^= 1U;
    }
    if (flagBtnX7) {
        flagBtnX7 = 0U;
        showLogBanner  = 1U;
        logBannerUntil = now + 2500UL;
    }
}

void checkAlarm(uint32_t now)
{
    if (fallingFlag) {
        activeReason = ALARM_FALLING;
        alarm_set(1U);
    } else if (impactDir != 0U) {
        activeReason = ALARM_IMPACT;
        alarm_set(1U);
    } else if (gasPpm >= GAS_DANGER_PPM) {
        activeReason = ALARM_GAS;
        alarm_set(1U);
    } else if (now >= STARTUP_GRACE_MS &&
               (!receivedPacket || (now - lastReceiveMs) >= UART_TIMEOUT_MS))
    {
        activeReason = ALARM_UART_ERR;
        alarm_set(1U);
    } else if (now >= STARTUP_GRACE_MS && (!internalValid || !externalValid)) {
        activeReason = ALARM_SENSOR_ERR;
        alarm_set(1U);
    } else {
        heatIndexOut = getHeatIndex(tempOut, humOut);
        heatIndexIn  = getHeatIndex(tempIn, humIn);

        if (heatIndexOut == 0U || heatIndexIn == 0U) {
            activeReason = ALARM_RANGE_ERR;
            alarm_set(1U);
        } else {
            heatLimit = (uint16_t)(heatIndexOut + HEAT_THRESHOLD);
            if (heatIndexIn >= heatLimit) {
                activeReason = ALARM_HEAT_DIFF;
                alarm_set(1U);
            } else if (USE_ABSOLUTE_LIMIT && heatIndexIn >= ABSOLUTE_LIMIT) {
                activeReason = ALARM_HEAT_ABS;
                alarm_set(1U);
            } else {
                activeReason = ALARM_SAFE;
                alarmMuted   = 0U;
                alarm_set(0U);
            }
        }
    }

    // Write hazard log to internal 4KB EEPROM only on state transitions
    if (activeReason != lastLoggedReason) {
        lastLoggedReason = activeReason;
        if (activeReason != ALARM_SAFE) {
            eeprom_safe_write_byte(EEPROM_ADDR_REASON, (uint8_t)activeReason);
            eeprom_safe_write_byte(EEPROM_ADDR_WORKER, selectedWorker);
        }
    }
}

// =========================================
// 12. Main Entry Point
// =========================================

int main(void)
{
    outputs_init();
    lcd_init();
    UART_init();
    ext_int_init();
    timer_init();

    sei();

    lcd_write_if_changed("SMART HELMET V2 ", "TPK128 READY... ");

    while (1) {
        receiveArduinoData();

        uint32_t now = millis_avr();
        handle_control_buttons(now);

        if ((now - lastMeasureMs) >= SENSOR_INTERVAL_MS || lastMeasureMs == 0UL) {
            lastMeasureMs = now;
            externalValid = DHT_read_external(&tempOut, &humOut);
        }

        checkAlarm(now);
        update_worker_leds();
        update_fnd_buffer();
        update_lcd_status(now);
    }

    return 0;
}
