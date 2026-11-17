/*
   //      _______ __  _________ _________
   //      \_     |  |/  .  \   |   \ ___/
   //        / :  |   \  /   \  |   / _>_
   //       /      \ | \ |   /  |  /     \
   //      /   |___/___/____/ \___/_     /
   //      \___/--------TECH--------\___/
   //        ==== ABOVE SINCE 1994 ====
   //
   //   Ab0VE TECH - HONDA Prelude Odometer
 */

/* Controller connections
   //            +-----------+
   //            • TX    Vin •
   //            • RX  A Gnd •  <- GND
   //            • RST R RST •
   //     GND -> • GND D  +5 •  <- +5V Reg. LM2596HV
   //     VSS -> • 2   U  A7 •
   //     RPM -> • 3   I  A6 •
   // LED DAT <- • 4   N  A5 • -> FRAM SCL
   // LED Reg <- • 5   O  A4 • -> FRAM SDA
   // LED Clk <- • 6      A3 •
   //  LED En <- • 7   N  A2 •
   // LED RST -> • 8   A  A1 •
   //  Needle <- • 9   N  A0 • <- DIMMING
   // Indiglo <- • 10  O Arf •
   //   Setup -> • 11    3V3 •
   //  Button -> • 12 ||| 13 • <- OneWire DS1820
   //            +-----------+
 */

// TODO
//   racelogic bum edition )))
//   longterm l/100km
//   instant l/100km

//#define DEBUG

#include <avr/pgmspace.h>
#include <util/atomic.h>
#include <math.h>
#include <string.h>
#include <Arduino.h>
#include <LedDisplay.h>
#include <FM24.h>
#include <OneWire.h> // platformio lib install "OneWire"

#define disk1 0x50 // page of FM24C

OneWire ds(13); // DS1820 Temperature sensor

// ---------------------------------------------------------------------------
// Display modes
#define TRIP_A 0
#define TRIP_B 1
#define MOTOR_HOUR 2
#define OUTSIDE_TEMP 3
#define MAX_SHOW 3

// ---------------------------------------------------------------------------
// Tires. Default tire size 205/55R15
#define TIRE_WIDTH_DEFAULT 4
#define TIRE_SIDE_DEFAULT 6
#define TIRE_RIM_DEFAULT 2

const uint16_t TIRE_WIDTH_ARRAY[] = {165, 175, 185, 195, 205, 215, 225, 235, 245, 255, 265, 275, 285, 295, 305};
const uint8_t TIRE_SIDE_ARRAY[] = {25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85};
const uint8_t TIRE_RIM_ARRAY[] = {13, 14, 15, 16, 17, 18, 19, 20, 21, 22};
#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

// VSS pulses per wheel revolution (configurable in setup)
#define VSS_PPR_DEFAULT 4
#define VSS_PPR_MAX 32

// RPM signal pulses per crankshaft revolution
#define RPM_PPR 4

// ---------------------------------------------------------------------------
// Illumination
#define NEEDLE_STEP 16
#define NEEDLE_DIMMED_DEFAULT 127
#define NEEDLE_UNDIMMED_DEFAULT 255

#define MIN_DISPLAY 1 // Minimal visible display
#define MAX_DISPLAY 15
#define DISPLAY_DIMMED_DEFAULT 10
#define DISPLAY_UNDIMMED_DEFAULT 15

#define INDIGLO_STEP 16
#define INDIGLO_DIMMED_DEFAULT 127
#define INDIGLO_UNDIMMED_DEFAULT 255

// ---------------------------------------------------------------------------
// Motor hours
#define NOMINAL_RPM_DEFAULT 2000 // RPM with 1 hour == 1 motor hour
#define MIN_NOMINAL 1000
#define MAX_NOMINAL 6000
#define NOMINAL_STEP 200
#define DEFAULT_MOTOR_HOURS_LIMIT 200
#define MOTOR_HOURS_STEP 10
#define MIN_MOTOR_HOURS MOTOR_HOURS_STEP
#define MAX_MOTOR_HOURS 1000

// ---------------------------------------------------------------------------
// PINS CONFIG
#define VSS_PIN 2
#define RPM_PIN 3
#define BUTTON 12
#define NEEDLE 9
#define DIMPIN 14 // A0 as DIGITAL_PIN
#define SETUP_PIN 11
#define INDIGLO 10

#define LED_dataPin 4
#define LED_registerSelect 5
#define LED_clockPin 6
#define LED_enable 7
#define LED_reset 8
#define LED_displayLength 16 // Two HCMS-297x led matrix displays
LedDisplay myDisplay = LedDisplay(LED_dataPin, LED_registerSelect, LED_clockPin, LED_enable,
                                  LED_reset, LED_displayLength);

// ---------------------------------------------------------------------------
// Timings
#define LOGO_DELAY 500           // first logo output delay
#define LONGPRESS_TIME 1000
#define DEBOUNCE_TIME 30
#define BLINK_TIME 500           // motor hours limit blink half-period
#define SAVE_INTERVAL 250        // min interval between counter writes to FRAM
#define STORAGE_RETRY_TIME 2000  // retry FRAM init when it was not available
#define TEMP_CONVERSION_TIME 800 // DS18x20 12-bit conversion takes up to 750ms
#define TEMP_SEARCH_TIME 5000    // retry sensor search
#define TEMP_MAX_FAILS 3

// ---------------------------------------------------------------------------
// FRAM layout.
// Old firmware area (0..37, 200..201) is kept untouched and only read once
// for migration. New records are stored twice (A/B slot) with sequence
// number and CRC, so a power loss during write never destroys the data.
#define COUNTERS_SLOT0 64
#define COUNTERS_SLOT1 96
#define CONFIG_SLOT0 128
#define CONFIG_SLOT1 160
#define COUNTERS_MAGIC 0xA5
#define CONFIG_MAGIC 0x5B

#define TRIP_WRAP_M 10000000UL     // A/B trip up to 9999.9 km
#define TOTAL_DISPLAY_WRAP 100000000UL // 8 digits on display

struct __attribute__((packed)) Counters
{
        uint8_t magic;
        uint32_t seq;
        uint32_t total_m; // meters
        uint32_t tripA_m; // meters
        uint32_t tripB_m; // meters
        uint32_t motor_s; // nominal motor seconds
        uint8_t crc;
};

struct __attribute__((packed)) Config
{
        uint8_t magic;
        uint32_t seq;
        uint8_t tireWidth;
        uint8_t tireSide;
        uint8_t tireRim;
        uint8_t needleDimmed;
        uint8_t needleUndimmed;
        uint8_t displayDimmed;
        uint8_t displayUndimmed;
        uint8_t indigloDimmed;
        uint8_t indigloUndimmed;
        uint16_t nominalRpm;
        uint16_t motorHoursLimit;
        uint8_t leadingZero;
        uint8_t currentShow;
        uint8_t vssPpr;
        uint8_t crc;
};

Counters cnt;
Config cfg;
bool storageLoaded = false;
bool countersDirty = false;
unsigned long lastSave = 0;
unsigned long lastStorageTry = 0;

// counter resets made while FRAM was not available
#define RESET_A 1
#define RESET_B 2
#define RESET_M 4
uint8_t pendingResets = 0;

// ---------------------------------------------------------------------------
// Pulse counters (changed in ISR)
volatile uint16_t VSS_COUNT = 0;
volatile uint16_t RPM_COUNT = 0;
float LENPERPULSE = 0;     // meters
float distRemainder = 0;   // meters, < 1
float motorRemainder = 0;  // seconds, < 1

#ifdef DEBUG
unsigned long rpmWindowStart = 0;
uint32_t rpmWindowCount = 0;
unsigned int RPMs = 0;
#endif

// ---------------------------------------------------------------------------
// Temperature
uint8_t addr[8];
uint8_t data[9];
bool type_s = false;
bool sensorFound = false;
bool tempConverting = false;
bool tempValid = false;
bool tempFirstRead = true;
int16_t tempTenths = 0; // 0.1 C
uint8_t tempFails = 0;
unsigned long tempTime = 0;
unsigned long tempSearchTime = 0;

// ---------------------------------------------------------------------------
// UI
#define DISPLAY_TRIP 0
#define DISPLAY_SETUP 1
uint8_t DISPLAY_MODE = DISPLAY_TRIP;
uint8_t SETUP_POS = 0;
#define CONFIG_POS_MAX 12

char line[LED_displayLength + 1];
char lastLine[LED_displayLength + 1];

#define EV_NONE 0
#define EV_SHORT 1
#define EV_LONG 2

struct Button
{
        uint8_t pin;
        bool repeat;       // fire EV_LONG every LONGPRESS_TIME while held
        bool pressed;      // debounced state
        bool lastRaw;
        bool longFired;
        unsigned long rawChange;
        unsigned long pressTime;
};

Button modeButton = {BUTTON, true, false, false, false, 0, 0};
Button setupButton = {SETUP_PIN, false, false, false, false, 0, 0};

// currently applied illumination
uint8_t curDisplay = 0xFF, curNeedle = 0, curIndiglo = 0;
bool lightInit = false;

// ---------------------------------------------------------------------------

void VSS() // VSS signal interrupt
{
        VSS_COUNT++;
}

void RPM() // RPM signal interrupt
{
        RPM_COUNT++;
}

void CalcTire()
{
        // diameter = rim + 2 * sidewall height
        float sidewall = TIRE_WIDTH_ARRAY[cfg.tireWidth] * (TIRE_SIDE_ARRAY[cfg.tireSide] / 100.0); // mm
        float diameter = TIRE_RIM_ARRAY[cfg.tireRim] * 25.4 + 2 * sidewall;                        // mm
        float circumference = diameter * PI / 1000;                                                 // m
        LENPERPULSE = circumference / cfg.vssPpr;                                                   // m
#ifdef DEBUG
        Serial.print("TIRE CIRCUMFERENCE: ");
        Serial.print(circumference, 4);
        Serial.println("m");
        Serial.print("LEN PER PULSE: ");
        Serial.print(LENPERPULSE, 4);
        Serial.println("m");
#endif
}

void setBrightness(uint8_t bright)
{
        // set the brightness: for each 4 chars
        for (int a = 1; a < LED_displayLength / 4; a++)
                myDisplay.loadControlRegister(B01110000 + (bright & B00001111));
}

void applyLight(uint8_t disp, uint8_t needle, uint8_t indiglo)
{
        if (!lightInit || disp != curDisplay)
                setBrightness(disp);
        if (!lightInit || needle != curNeedle)
                analogWrite(NEEDLE, needle);
        if (!lightInit || indiglo != curIndiglo)
                analogWrite(INDIGLO, indiglo);
        curDisplay = disp;
        curNeedle = needle;
        curIndiglo = indiglo;
        lightInit = true;
}

// ---------------------------------------------------------------------------
// Storage

void setDefaultConfig(Config &c)
{
        c.tireWidth = TIRE_WIDTH_DEFAULT;
        c.tireSide = TIRE_SIDE_DEFAULT;
        c.tireRim = TIRE_RIM_DEFAULT;
        c.needleDimmed = NEEDLE_DIMMED_DEFAULT;
        c.needleUndimmed = NEEDLE_UNDIMMED_DEFAULT;
        c.displayDimmed = DISPLAY_DIMMED_DEFAULT;
        c.displayUndimmed = DISPLAY_UNDIMMED_DEFAULT;
        c.indigloDimmed = INDIGLO_DIMMED_DEFAULT;
        c.indigloUndimmed = INDIGLO_UNDIMMED_DEFAULT;
        c.nominalRpm = NOMINAL_RPM_DEFAULT;
        c.motorHoursLimit = DEFAULT_MOTOR_HOURS_LIMIT;
        c.leadingZero = 0;
        c.currentShow = TRIP_A;
        c.vssPpr = VSS_PPR_DEFAULT;
}

// fix possible eeprom errata, same limits as in setup menu
void validateConfig(Config &c)
{
        if (c.tireWidth >= ARRAY_LEN(TIRE_WIDTH_ARRAY))
                c.tireWidth = TIRE_WIDTH_DEFAULT;
        if (c.tireSide >= ARRAY_LEN(TIRE_SIDE_ARRAY))
                c.tireSide = TIRE_SIDE_DEFAULT;
        if (c.tireRim >= ARRAY_LEN(TIRE_RIM_ARRAY))
                c.tireRim = TIRE_RIM_DEFAULT;
        if (c.needleDimmed < 1)
                c.needleDimmed = NEEDLE_DIMMED_DEFAULT;
        if (c.needleUndimmed < 1)
                c.needleUndimmed = NEEDLE_UNDIMMED_DEFAULT;
        if (c.displayDimmed < MIN_DISPLAY || c.displayDimmed > MAX_DISPLAY)
                c.displayDimmed = DISPLAY_DIMMED_DEFAULT;
        if (c.displayUndimmed < MIN_DISPLAY || c.displayUndimmed > MAX_DISPLAY)
                c.displayUndimmed = DISPLAY_UNDIMMED_DEFAULT;
        if (c.indigloDimmed < 1)
                c.indigloDimmed = INDIGLO_DIMMED_DEFAULT;
        if (c.indigloUndimmed < 1)
                c.indigloUndimmed = INDIGLO_UNDIMMED_DEFAULT;
        if (c.nominalRpm < MIN_NOMINAL || c.nominalRpm > MAX_NOMINAL)
                c.nominalRpm = NOMINAL_RPM_DEFAULT;
        if (c.motorHoursLimit < MIN_MOTOR_HOURS || c.motorHoursLimit > MAX_MOTOR_HOURS)
                c.motorHoursLimit = DEFAULT_MOTOR_HOURS_LIMIT;
        if (c.leadingZero > 1) // blank FRAM (0xFF) -> default off
                c.leadingZero = 0;
        if (c.currentShow > MAX_SHOW)
                c.currentShow = TRIP_A;
        if (c.vssPpr < 1 || c.vssPpr > VSS_PPR_MAX)
                c.vssPpr = VSS_PPR_DEFAULT;
}

#define SLOT_OK 0
#define SLOT_INVALID 1
#define SLOT_IO_ERROR 2

uint8_t readSlot(uint8_t address, void *rec, uint8_t size, uint8_t magic)
{
        uint8_t *p = (uint8_t *)rec;
        if (!FM24C_read(disk1, address, rec, size))
                return SLOT_IO_ERROR;
        if (p[0] != magic || OneWire::crc8(p, size - 1) != p[size - 1])
                return SLOT_INVALID;
        return SLOT_OK;
}

uint32_t recordSeq(const void *rec)
{
        uint32_t s;
        memcpy(&s, (const uint8_t *)rec + 1, sizeof(s));
        return s;
}

// read newest valid copy of a record
// return SLOT_OK, SLOT_INVALID (no valid copy) or SLOT_IO_ERROR
template <typename T>
uint8_t loadRecord(uint8_t slot0, uint8_t slot1, uint8_t magic, T &out)
{
        T a, b;
        uint8_t ra = readSlot(slot0, &a, sizeof(T), magic);
        uint8_t rb = readSlot(slot1, &b, sizeof(T), magic);
        if (ra == SLOT_IO_ERROR || rb == SLOT_IO_ERROR)
                return SLOT_IO_ERROR;
        if (ra == SLOT_OK && rb == SLOT_OK)
                out = ((int32_t)(recordSeq(&b) - recordSeq(&a)) > 0) ? b : a;
        else if (ra == SLOT_OK)
                out = a;
        else if (rb == SLOT_OK)
                out = b;
        else
                return SLOT_INVALID;
        return SLOT_OK;
}

// write record into the older slot
template <typename T>
bool saveRecord(uint8_t slot0, uint8_t slot1, uint8_t magic, T &rec)
{
        uint8_t *p = (uint8_t *)&rec;
        uint32_t seq = recordSeq(&rec) + 1;
        p[0] = magic;
        memcpy(p + 1, &seq, sizeof(seq));
        p[sizeof(T) - 1] = OneWire::crc8(p, sizeof(T) - 1);
        if (FM24C_write(disk1, (seq & 1) ? slot1 : slot0, &rec, sizeof(T)))
                return true;
        // failed: keep sequence, so retry goes into the same (already damaged) slot
        seq--;
        memcpy(p + 1, &seq, sizeof(seq));
        return false;
}

bool readOldFloat(uint8_t address, float maxValue, float &value)
{
        if (!FM24C_read(disk1, address, &value, sizeof(value)))
                return false;
        if (!isfinite(value) || value < 0 || value >= maxValue)
                value = 0;
        return true;
}

// convert counters of the old firmware (float km / hours)
bool migrateCounters(Counters &c)
{
        float total, a, b, motor;
        memset(&c, 0, sizeof(c));
        if (!readOldFloat(0, 4.0e6, total) || !readOldFloat(4, 10000, a) ||
            !readOldFloat(9, 10000, b) || !readOldFloat(24, 1.0e6, motor))
                return false;
        c.total_m = (uint32_t)(total * 1000);
        c.tripA_m = (uint32_t)(a * 1000) % TRIP_WRAP_M;
        c.tripB_m = (uint32_t)(b * 1000) % TRIP_WRAP_M;
        c.motor_s = (uint32_t)(motor * 3600);
        return true;
}

// read config of the old firmware
bool migrateConfig(Config &c)
{
        bool ok = true;
        memset(&c, 0, sizeof(c));
        ok &= FM24C_read(disk1, 37, &c.tireWidth, 1);
        ok &= FM24C_read(disk1, 18, &c.tireSide, 1);
        ok &= FM24C_read(disk1, 19, &c.tireRim, 1);
        ok &= FM24C_read(disk1, 20, &c.needleDimmed, 1);
        ok &= FM24C_read(disk1, 21, &c.needleUndimmed, 1);
        ok &= FM24C_read(disk1, 22, &c.displayDimmed, 1);
        ok &= FM24C_read(disk1, 23, &c.displayUndimmed, 1);
        ok &= FM24C_read(disk1, 28, &c.nominalRpm, 2);
        ok &= FM24C_read(disk1, 32, &c.motorHoursLimit, 2);
        ok &= FM24C_read(disk1, 34, &c.leadingZero, 1);
        ok &= FM24C_read(disk1, 35, &c.indigloDimmed, 1);
        ok &= FM24C_read(disk1, 36, &c.indigloUndimmed, 1);
        ok &= FM24C_read(disk1, 200, &c.currentShow, 1);
        c.vssPpr = VSS_PPR_DEFAULT; // was hardcoded
        if (!ok)
                return false;
        validateConfig(c);
        return true;
}

void saveConfig()
{
        if (storageLoaded)
                saveRecord(CONFIG_SLOT0, CONFIG_SLOT1, CONFIG_MAGIC, cfg);
}

void saveCounters()
{
        if (storageLoaded && saveRecord(COUNTERS_SLOT0, COUNTERS_SLOT1, COUNTERS_MAGIC, cnt))
                countersDirty = false;
        lastSave = millis();
}

// Load counters and config. Counted distance/time before successful load
// (FRAM not answering) is added to the loaded values.
bool tryLoadStorage()
{
        Counters c;
        Config k;
        uint8_t rc = loadRecord(COUNTERS_SLOT0, COUNTERS_SLOT1, COUNTERS_MAGIC, c);
        if (rc == SLOT_IO_ERROR)
                return false;
        uint8_t rk = loadRecord(CONFIG_SLOT0, CONFIG_SLOT1, CONFIG_MAGIC, k);
        if (rk == SLOT_IO_ERROR)
                return false;
        if (rc == SLOT_INVALID && !migrateCounters(c))
                return false;
        if (rk == SLOT_INVALID && !migrateConfig(k))
                return false;
        validateConfig(k);

        c.total_m += cnt.total_m;
        c.tripA_m = (pendingResets & RESET_A) ? cnt.tripA_m : (c.tripA_m + cnt.tripA_m) % TRIP_WRAP_M;
        c.tripB_m = (pendingResets & RESET_B) ? cnt.tripB_m : (c.tripB_m + cnt.tripB_m) % TRIP_WRAP_M;
        c.motor_s = (pendingResets & RESET_M) ? cnt.motor_s : c.motor_s + cnt.motor_s;
        pendingResets = 0;

        cnt = c;
        cfg = k;
        storageLoaded = true;
        CalcTire();
        if (rk == SLOT_INVALID)
                saveConfig();
        saveCounters();
#ifdef DEBUG
        Serial.print("FRAM loaded, counters ");
        Serial.print(rc == SLOT_OK ? "OK" : "migrated");
        Serial.print(", config ");
        Serial.println(rk == SLOT_OK ? "OK" : "migrated");
#endif
        return true;
}

// ---------------------------------------------------------------------------
// Temperature (non blocking)

void tempStartConversion()
{
        if (!ds.reset())
        {
                sensorFound = false;
                tempValid = false;
                return;
        }
        ds.select(addr);
        ds.write(0x44, 1);
        tempConverting = true;
        tempTime = millis();
}

void tempSearch()
{
        tempSearchTime = millis();
        ds.reset_search();
        if (!ds.search(addr))
                return;
        if (OneWire::crc8(addr, 7) != addr[7])
                return;
        if (addr[0] != 0x10 && addr[0] != 0x28 && addr[0] != 0x22)
                return;
        type_s = (addr[0] == 0x10);
        sensorFound = true;
        tempFails = 0;
        tempFirstRead = true;
        tempStartConversion();
}

void tempFail()
{
        if (++tempFails >= TEMP_MAX_FAILS)
        {
                tempValid = false;
                sensorFound = false;
        }
}

void ReadTemp()
{
        bool ok = ds.reset();
        if (ok)
        {
                ds.select(addr);
                ds.write(0xBE);
                uint8_t orBytes = 0;
                for (uint8_t i = 0; i < 9; i++)
                {
                        data[i] = ds.read();
                        orBytes |= data[i];
                }
                ok = (orBytes != 0) && (OneWire::crc8(data, 8) == data[8]);
        }
        if (!ok)
        {
                tempFail();
                return;
        }

        int16_t raw = (data[1] << 8) | data[0];
        if (type_s)
        {
                raw = raw << 3;
                if (data[7] == 0x10)
                        raw = (raw & 0xFFF0) + 12 - data[6];
        }
        else
        {
                byte cfgReg = (data[4] & 0x60);
                if (cfgReg == 0x00)
                        raw = raw & ~7;
                else if (cfgReg == 0x20)
                        raw = raw & ~3;
                else if (cfgReg == 0x40)
                        raw = raw & ~1;
        }
        // 85.0C is the power-on value of the scratchpad
        if (tempFirstRead && raw == 85 * 16)
        {
                tempFirstRead = false;
                return;
        }
        tempFirstRead = false;
        tempFails = 0;
        tempTenths = (int16_t)(((int32_t)raw * 10 + (raw >= 0 ? 8 : -8)) / 16);
        tempValid = true;
}

void updateTemperature()
{
        if (!sensorFound)
        {
                if (millis() - tempSearchTime >= TEMP_SEARCH_TIME)
                        tempSearch();
                return;
        }
        if (!tempConverting)
        {
                tempStartConversion();
                return;
        }
        if (millis() - tempTime >= TEMP_CONVERSION_TIME)
        {
                tempConverting = false;
                ReadTemp();
                if (sensorFound)
                        tempStartConversion();
        }
}

// ---------------------------------------------------------------------------
// Counters

void addDistance(uint32_t m)
{
        cnt.total_m += m;
        cnt.tripA_m = (cnt.tripA_m + m) % TRIP_WRAP_M;
        cnt.tripB_m = (cnt.tripB_m + m) % TRIP_WRAP_M;
        countersDirty = true;
}

void updateCounters()
{
        uint16_t vss, rpm;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
                vss = VSS_COUNT;
                VSS_COUNT = 0;
                rpm = RPM_COUNT;
                RPM_COUNT = 0;
        }

        if (vss)
        {
                distRemainder += vss * LENPERPULSE;
                if (distRemainder >= 1)
                {
                        uint32_t m = (uint32_t)distRemainder;
                        distRemainder -= m;
                        addDistance(m);
                }
        }

        if (rpm)
        {
                // 1 hour at nominal RPM == 1 motor hour
                motorRemainder += rpm * (60.0 / RPM_PPR) / cfg.nominalRpm;
                if (motorRemainder >= 1)
                {
                        uint32_t s = (uint32_t)motorRemainder;
                        motorRemainder -= s;
                        cnt.motor_s += s;
                        countersDirty = true;
                }
        }

#ifdef DEBUG
        rpmWindowCount += rpm;
        if (millis() - rpmWindowStart >= 1000)
        {
                unsigned long dt = millis() - rpmWindowStart;
                RPMs = rpmWindowCount * 60000UL / RPM_PPR / dt;
                rpmWindowCount = 0;
                rpmWindowStart = millis();
        }
#endif

        if (countersDirty && (millis() - lastSave >= SAVE_INTERVAL))
                saveCounters();
}

// ---------------------------------------------------------------------------
// Buttons

uint8_t updateButton(Button &b)
{
        unsigned long now = millis();
        bool raw = (digitalRead(b.pin) == LOW);
        if (raw != b.lastRaw)
        {
                b.lastRaw = raw;
                b.rawChange = now;
        }
        if (raw != b.pressed && (now - b.rawChange) >= DEBOUNCE_TIME)
        {
                b.pressed = raw;
                if (raw)
                {
                        b.pressTime = now;
                        b.longFired = false;
                        return EV_NONE;
                }
                return b.longFired ? EV_NONE : EV_SHORT;
        }
        if (b.pressed && (!b.longFired || b.repeat) && (now - b.pressTime) >= LONGPRESS_TIME)
        {
                b.longFired = true;
                b.pressTime = now;
                return EV_LONG;
        }
        return EV_NONE;
}

uint8_t nextLevel(uint8_t v, uint8_t step)
{
        v += step; // wraps around 255
        if (v == 0)
                v = step;
        return v;
}

void setupIncrement()
{
        switch (SETUP_POS)
        {
        case 0:
                if (++cfg.tireWidth >= ARRAY_LEN(TIRE_WIDTH_ARRAY))
                        cfg.tireWidth = 0;
                break;
        case 1:
                if (++cfg.tireSide >= ARRAY_LEN(TIRE_SIDE_ARRAY))
                        cfg.tireSide = 0;
                break;
        case 2:
                if (++cfg.tireRim >= ARRAY_LEN(TIRE_RIM_ARRAY))
                        cfg.tireRim = 0;
                break;
        case 3:
                cfg.needleUndimmed = nextLevel(cfg.needleUndimmed, NEEDLE_STEP);
                break;
        case 4:
                cfg.needleDimmed = nextLevel(cfg.needleDimmed, NEEDLE_STEP);
                break;
        case 5:
                if (++cfg.displayUndimmed > MAX_DISPLAY)
                        cfg.displayUndimmed = MIN_DISPLAY;
                break;
        case 6:
                if (++cfg.displayDimmed > MAX_DISPLAY)
                        cfg.displayDimmed = MIN_DISPLAY;
                break;
        case 7:
                cfg.indigloUndimmed = nextLevel(cfg.indigloUndimmed, INDIGLO_STEP);
                break;
        case 8:
                cfg.indigloDimmed = nextLevel(cfg.indigloDimmed, INDIGLO_STEP);
                break;
        case 9:
                cfg.nominalRpm += NOMINAL_STEP;
                if (cfg.nominalRpm > MAX_NOMINAL)
                        cfg.nominalRpm = MIN_NOMINAL;
                break;
        case 10:
                cfg.motorHoursLimit += MOTOR_HOURS_STEP;
                if (cfg.motorHoursLimit > MAX_MOTOR_HOURS)
                        cfg.motorHoursLimit = MIN_MOTOR_HOURS;
                break;
        case 11:
                cfg.leadingZero = !cfg.leadingZero;
                break;
        case 12:
                if (++cfg.vssPpr > VSS_PPR_MAX)
                        cfg.vssPpr = 1;
                break;
        }
}

void nextSetupPos()
{
        if (++SETUP_POS > CONFIG_POS_MAX)
                SETUP_POS = 0;
}

void resetCurrent()
{
        switch (cfg.currentShow)
        {
        case TRIP_A:
                cnt.tripA_m = 0;
                pendingResets |= RESET_A;
                break;
        case TRIP_B:
                cnt.tripB_m = 0;
                pendingResets |= RESET_B;
                break;
        case MOTOR_HOUR:
                cnt.motor_s = 0;
                motorRemainder = 0;
                pendingResets |= RESET_M;
                break;
        default:
                return;
        }
        countersDirty = true;
        if (storageLoaded)
                pendingResets = 0;
}

void handleButtons()
{
        uint8_t se = updateButton(setupButton);
        uint8_t me = updateButton(modeButton);

        if (se == EV_LONG)
        {
                if (DISPLAY_MODE == DISPLAY_TRIP)
                {
                        DISPLAY_MODE = DISPLAY_SETUP;
                }
                else
                {
                        // BACK FROM SETUP
                        DISPLAY_MODE = DISPLAY_TRIP;
                        validateConfig(cfg);
                        saveConfig();
                        CalcTire(); // Recalc circumference size
                }
                return;
        }

        if (DISPLAY_MODE == DISPLAY_TRIP)
        {
                if (me == EV_SHORT)
                {
#ifdef DEBUG
                        Serial.println("MODE CHANGE");
#endif
                        if (++cfg.currentShow > MAX_SHOW)
                                cfg.currentShow = TRIP_A; // A/B/H/T
                        saveConfig();
                }
                else if (me == EV_LONG)
                        resetCurrent();
        }
        else
        {
                if (se == EV_SHORT || me == EV_LONG)
                        nextSetupPos();
                else if (me == EV_SHORT)
                        setupIncrement();
        }
}

// ---------------------------------------------------------------------------
// Output

void formatTenths(char *out, uint32_t tenths)
{
        // 7 chars: "nnnnn.n"
        if (tenths > 999999UL)
                tenths = 999999UL;
        sprintf(out, "%5lu.%u", tenths / 10, (unsigned)(tenths % 10));
}

void buildTripLine(bool alertPhase)
{
        char total[9];
        char value[8];
        char letter;

        if (!storageLoaded)
                strcpy(total, "FRAM ERR");
        else if (alertPhase)
                strcpy(total, "MOTORLMT");
        else
        {
                uint32_t km = (cnt.total_m / 1000) % TOTAL_DISPLAY_WRAP;
                sprintf(total, cfg.leadingZero ? "%08lu" : "%8lu", km);
        }

        switch (cfg.currentShow)
        {
        case TRIP_B:
                letter = 'B';
                formatTenths(value, cnt.tripB_m / 100);
                break;
        case MOTOR_HOUR:
                letter = 'M';
                formatTenths(value, cnt.motor_s / 360);
                break;
        case OUTSIDE_TEMP:
                letter = 'T';
                if (tempValid)
                {
                        char t[7];
                        int16_t a = tempTenths < 0 ? -tempTenths : tempTenths;
                        sprintf(t, "%s%d.%d", tempTenths < 0 ? "-" : "", a / 10, a % 10);
                        sprintf(value, "%5s", t);
                }
                else
                        strcpy(value, " --.-");
                value[5] = 127; // &deg;
                value[6] = 'C';
                value[7] = '\0';
                break;
        default:
                letter = 'A';
                formatTenths(value, cnt.tripA_m / 100);
                break;
        }
        snprintf(line, sizeof(line), "%s%c%s", total, letter, value);
}

void buildSetupLine()
{
        const char *label = "";
        char value[8];
        switch (SETUP_POS)
        {
        case 0:
                label = "Tires";
                sprintf(value, "%umm", TIRE_WIDTH_ARRAY[cfg.tireWidth]);
                break;
        case 1:
                label = "Tires";
                sprintf(value, "/%u%%", TIRE_SIDE_ARRAY[cfg.tireSide]);
                break;
        case 2:
                label = "Tires";
                sprintf(value, "R%u\"", TIRE_RIM_ARRAY[cfg.tireRim]);
                break;
        case 3:
                label = "NeedlDay";
                sprintf(value, "%u", cfg.needleUndimmed);
                break;
        case 4:
                label = "NeedlNht";
                sprintf(value, "%u", cfg.needleDimmed);
                break;
        case 5:
                label = "DsplyDay";
                sprintf(value, "%u", cfg.displayUndimmed);
                break;
        case 6:
                label = "DsplyNht";
                sprintf(value, "%u", cfg.displayDimmed);
                break;
        case 7:
                label = "IndglDay";
                sprintf(value, "%u", cfg.indigloUndimmed);
                break;
        case 8:
                label = "IndglNht";
                sprintf(value, "%u", cfg.indigloDimmed);
                break;
        case 9:
                label = "NrmalRPM";
                sprintf(value, "%u", cfg.nominalRpm);
                break;
        case 10:
                label = "HoursLmt";
                sprintf(value, "%u", cfg.motorHoursLimit);
                break;
        case 11:
                label = "LeadZero";
                strcpy(value, cfg.leadingZero ? "On" : "Off");
                break;
        case 12:
                label = "VSS PPR";
                sprintf(value, "%u", cfg.vssPpr);
                break;
        }
        // left 8 chars - tachometer display, right 8 chars - speedometer display
        snprintf(line, sizeof(line), "%-8s%8s", label, value);
}

void updateDisplay(bool alertPhase)
{
        if (DISPLAY_MODE == DISPLAY_TRIP)
                buildTripLine(alertPhase);
        else
                buildSetupLine();

        if (strcmp(line, lastLine) != 0)
        {
                strcpy(lastLine, line);
                myDisplay.home();
                myDisplay.print(line);
#ifdef DEBUG
                Serial.print("DISPLAY:  ");
                Serial.println(line);
#endif
        }
}

void updateLight(bool alertPhase)
{
        bool dimmed = (digitalRead(DIMPIN) == HIGH);
        uint8_t d = dimmed ? cfg.displayDimmed : cfg.displayUndimmed;
        uint8_t n = dimmed ? cfg.needleDimmed : cfg.needleUndimmed;
        uint8_t i = dimmed ? cfg.indigloDimmed : cfg.indigloUndimmed;

        if (DISPLAY_MODE == DISPLAY_SETUP)
        {
                // preview the value being adjusted
                switch (SETUP_POS)
                {
                case 3: n = cfg.needleUndimmed; break;
                case 4: n = cfg.needleDimmed; break;
                case 5: d = cfg.displayUndimmed; break;
                case 6: d = cfg.displayDimmed; break;
                case 7: i = cfg.indigloUndimmed; break;
                case 8: i = cfg.indigloDimmed; break;
                }
        }
        else if (alertPhase)
        {
                d = DISPLAY_UNDIMMED_DEFAULT;
                n = NEEDLE_UNDIMMED_DEFAULT;
                i = INDIGLO_UNDIMMED_DEFAULT;
        }
        applyLight(d, n, i);
}

// ---------------------------------------------------------------------------

void setup()
{
        Serial.begin(115200);
        Serial.print("\n\nAb0VE-TECH\nHonda Prelude Odometer\n\n");

        twi_start();
        myDisplay.begin();
        setBrightness(0);
        pinMode(DIMPIN, INPUT);
        pinMode(NEEDLE, OUTPUT);
        pinMode(INDIGLO, OUTPUT);
        pinMode(BUTTON, INPUT_PULLUP);
        pinMode(SETUP_PIN, INPUT_PULLUP);
        pinMode(VSS_PIN, INPUT_PULLUP);
        pinMode(RPM_PIN, INPUT_PULLUP);

        // config & counters
        memset(&cnt, 0, sizeof(cnt));
        memset(&cfg, 0, sizeof(cfg));
        setDefaultConfig(cfg);
        for (uint8_t i = 0; i < 3 && !storageLoaded; i++)
        {
                if (!tryLoadStorage())
                        delay(100);
        }
        lastStorageTry = millis();
        if (!storageLoaded)
                CalcTire();
#ifdef DEBUG
        Serial.print("TOTAL m: ");
        Serial.print(cnt.total_m);
        Serial.print(", A m: ");
        Serial.print(cnt.tripA_m);
        Serial.print(", B m: ");
        Serial.print(cnt.tripB_m);
        Serial.print(", MOTOR s: ");
        Serial.println(cnt.motor_s);
#endif

        // Start DS
        tempSearch();

        attachInterrupt(digitalPinToInterrupt(VSS_PIN), VSS, RISING);  // positive triggering
        attachInterrupt(digitalPinToInterrupt(RPM_PIN), RPM, FALLING); // negative triggering

        // logo with fade in to the current day/night levels
        bool dimmed = (digitalRead(DIMPIN) == HIGH);
        uint8_t d = dimmed ? cfg.displayDimmed : cfg.displayUndimmed;
        uint8_t n = dimmed ? cfg.needleDimmed : cfg.needleUndimmed;
        uint8_t i = dimmed ? cfg.indigloDimmed : cfg.indigloUndimmed;
        myDisplay.home();
        myDisplay.print("   HondaPrelude ");
        for (uint8_t a = 1; a <= 15; a++)
        {
                setBrightness((uint16_t)d * a / 15);
                analogWrite(NEEDLE, (uint16_t)n * a / 15);
                analogWrite(INDIGLO, (uint16_t)i * a / 15);
                delay(20);
        }
        applyLight(d, n, i);
        delay(LOGO_DELAY);
        lastLine[0] = '\0';
#ifdef DEBUG
        Serial.print("\nHere we go...\n");
        rpmWindowStart = millis();
#endif
}

void loop()
{
        if (!storageLoaded && (millis() - lastStorageTry >= STORAGE_RETRY_TIME))
        {
                lastStorageTry = millis();
                tryLoadStorage();
        }

        updateCounters();
        updateTemperature();
        handleButtons();

        bool alert = storageLoaded && cnt.motor_s >= (uint32_t)cfg.motorHoursLimit * 3600UL;
        bool alertPhase = alert && DISPLAY_MODE == DISPLAY_TRIP && ((millis() / BLINK_TIME) & 1);

        updateLight(alertPhase);
        updateDisplay(alertPhase);

#ifdef DEBUG
        static unsigned long lastDebug = 0;
        if (millis() - lastDebug >= 1000)
        {
                lastDebug = millis();
                Serial.print("RPM:");
                Serial.print(RPMs);
                Serial.print(" T:");
                Serial.print(cnt.total_m);
                Serial.print(" A:");
                Serial.print(cnt.tripA_m);
                Serial.print(" B:");
                Serial.print(cnt.tripB_m);
                Serial.print(" M:");
                Serial.print(cnt.motor_s);
                Serial.print(" TEMP:");
                Serial.println(tempTenths);
        }
#endif
}
