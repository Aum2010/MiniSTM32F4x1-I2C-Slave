/**
 * ESP32 I2C Master Mock — STM32 e-Compass Slave Tester
 * Platform: ESP32 + PlatformIO
 *
 * Wiring:
 *   ESP32 GPIO21 (SDA) → STM32 I2C2 SDA
 *   ESP32 GPIO22 (SCL) → STM32 I2C2 SCL
 *   ESP32 GPIO4        → STM32 DRDY (DATA_READY_INT PB1)
 *   GND                → GND (common ground required)
 *
 * Serial monitor: 115200 baud
 * Commands (send via Serial):
 *   's' → switch to STREAMING mode test
 *   'o' → switch to ON-REQUEST mode test
 *   'r' → read all registers (dump)
 *   'R' → software reset slave
 *   'e' → enable sensors via REG_CTRL
 *   'd' → disable sensors via REG_CTRL
 *   '1'..'4' → set streaming rate (50/25/10/1 Hz)
 */

#include <Arduino.h>
#include <Wire.h>

/* ── Slave config (must match sensorSlave.h) ─────────────────────── */
#define SLAVE_ADDR      0x48
#define REG_MAP_SIZE    32

/* Register map */
#define REG_WHO_AM_I    0x00
#define REG_STATUS      0x01
#define REG_CAL_QUALITY 0x02
#define REG_HEADING_H   0x03
#define REG_HEADING_L   0x04
#define REG_HI_X_H      0x05
#define REG_HI_X_L      0x06
#define REG_HI_Y_H      0x07
#define REG_HI_Y_L      0x08
#define REG_HI_Z_H      0x09
#define REG_HI_Z_L      0x0A
#define REG_B_H         0x0B
#define REG_B_L         0x0C
#define REG_RESET       0x0D
#define REG_CONFIG      0x0E
#define REG_FETCH       0x0F
#define REG_CTRL        0x10
#define REG_LED         0x1F

/* REG_CONFIG bits */
#define CONFIG_RATE_50HZ    0x00
#define CONFIG_RATE_25HZ    0x01
#define CONFIG_RATE_10HZ    0x02
#define CONFIG_RATE_1HZ     0x03
#define CONFIG_CAL_EN       0x04
#define CONFIG_MODE_STREAM  0x00
#define CONFIG_MODE_ONREQ   0x08

/* REG_STATUS bits */
#define STATUS_DATA_READY   0x01
#define STATUS_HDG_VALID    0x02
#define STATUS_SENS_ACTIVE  0x04

/* REG_CTRL bits */
#define CTRL_SENS_EN        0x01
#define CTRL_MAG_EN         0x02
#define CTRL_ACC_EN         0x04
#define CTRL_GYR_EN         0x08

/* WHO_AM_I expected value */
#define WHO_AM_I_EXPECTED   0xAB

/* ── Hardware pins ───────────────────────────────────────────────── */
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_DRDY    4    /* DRDY interrupt from STM32 */

/* ── Test mode ───────────────────────────────────────────────────── */
typedef enum {
    MODE_IDLE       = 0,
    MODE_STREAMING  = 1,
    MODE_ON_REQUEST = 2,
} TestMode_t;

/* ── Globals ─────────────────────────────────────────────────────── */
static volatile bool     g_drdy_flag = false;
static volatile uint32_t g_drdy_count = 0;
static TestMode_t        g_mode = MODE_IDLE;
static uint32_t          g_read_count = 0;
static uint32_t          g_err_count  = 0;

/* ── DRDY ISR ────────────────────────────────────────────────────── */
void IRAM_ATTR drdy_isr(void)
{
    g_drdy_flag = true;
    g_drdy_count++;
}

/* ════════════════════════════════════════════════════════════════════
 * Low-level I2C helpers
 * ════════════════════════════════════════════════════════════════════ */

/**
 * @brief Write one byte to a slave register.
 * @return true on success
 */
bool regWrite(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(SLAVE_ADDR);
    Wire.write(reg);
    Wire.write(val);
    uint8_t err = Wire.endTransmission(true);
    if (err != 0) {
        Serial.printf("[ERR] regWrite(0x%02X, 0x%02X) → Wire err %d\r\n", reg, val, err);
        g_err_count++;
        return false;
    }
    return true;
}

/**
 * @brief Read n bytes starting from reg.
 * @return number of bytes actually read
 */
uint8_t regRead(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(SLAVE_ADDR);
    Wire.write(reg);
    uint8_t err = Wire.endTransmission(false);   /* repeated start */
    if (err != 0) {
        Serial.printf("[ERR] regRead addr(0x%02X) → Wire err %d\r\n", reg, err);
        g_err_count++;
        return 0;
    }
    uint8_t n = Wire.requestFrom((uint8_t)SLAVE_ADDR, len, (uint8_t)true);
    for (uint8_t i = 0; i < n; i++) {
        buf[i] = Wire.read();
    }
    return n;
}

/** @brief Read single register. Returns 0xFF on error. */
uint8_t regRead1(uint8_t reg)
{
    uint8_t val = 0xFF;
    regRead(reg, &val, 1);
    return val;
}

/* ════════════════════════════════════════════════════════════════════
 * Higher-level slave control
 * ════════════════════════════════════════════════════════════════════ */

bool slaveCheckWhoAmI(void)
{
    uint8_t id = regRead1(REG_WHO_AM_I);
    bool ok = (id == WHO_AM_I_EXPECTED);
    Serial.printf("[WHO_AM_I] 0x%02X → %s\r\n", id, ok ? "OK" : "MISMATCH!");
    return ok;
}

void slaveSoftReset(void)
{
    Serial.println("[CMD] Software reset");
    regWrite(REG_RESET, 0x01);
    delay(10);
}

void slaveSetConfig(uint8_t rate_bits, bool cal_en, bool on_request_mode)
{
    uint8_t cfg = (rate_bits & 0x03)
                | (cal_en          ? CONFIG_CAL_EN    : 0)
                | (on_request_mode ? CONFIG_MODE_ONREQ : 0);
    regWrite(REG_CONFIG, cfg);
    Serial.printf("[CFG] REG_CONFIG = 0x%02X  rate=%s  cal=%s  mode=%s\r\n",
        cfg,
        rate_bits == CONFIG_RATE_50HZ ? "50Hz" :
        rate_bits == CONFIG_RATE_25HZ ? "25Hz" :
        rate_bits == CONFIG_RATE_10HZ ? "10Hz" : "1Hz",
        cal_en ? "ON" : "OFF",
        on_request_mode ? "ON_REQUEST" : "STREAMING");
}

void slaveEnableSensors(bool mag, bool acc, bool gyr)
{
    uint8_t ctrl = CTRL_SENS_EN
                 | (mag ? CTRL_MAG_EN : 0)
                 | (acc ? CTRL_ACC_EN : 0)
                 | (gyr ? CTRL_GYR_EN : 0);
    regWrite(REG_CTRL, ctrl);
    Serial.printf("[CMD] Enable sensors: MAG=%d ACC=%d GYR=%d (CTRL=0x%02X)\r\n",
                  mag, acc, gyr, ctrl);
}

void slaveDisableSensors(void)
{
    regWrite(REG_CTRL, 0x00);
    Serial.println("[CMD] Disable all sensors");
}

void slaveFetch(void)
{
    regWrite(REG_FETCH, 0x01);
}

/* ════════════════════════════════════════════════════════════════════
 * Data readout & pretty-print
 * ════════════════════════════════════════════════════════════════════ */

typedef struct {
    uint8_t  status;
    uint8_t  cal_quality;
    float    heading_deg;
    float    hi_x_uT;
    float    hi_y_uT;
    float    hi_z_uT;
    float    b_uT;
} CompassData_t;

bool readCompassData(CompassData_t *out)
{
    /* Burst-read from REG_STATUS (0x01) through REG_B_L (0x0C) = 12 bytes */
    uint8_t buf[12] = {0};
    uint8_t n = regRead(REG_STATUS, buf, 12);
    if (n < 12) {
        Serial.printf("[ERR] Short read: got %d bytes\n", n);
        return false;
    }

    out->status      = buf[0];
    out->cal_quality = buf[1];

    uint16_t hdg_raw = ((uint16_t)buf[2] << 8) | buf[3];
    out->heading_deg = (float)hdg_raw;

    int16_t hix = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    int16_t hiy = (int16_t)(((uint16_t)buf[6] << 8) | buf[7]);
    int16_t hiz = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
    out->hi_x_uT = hix / 100.0f;
    out->hi_y_uT = hiy / 100.0f;
    out->hi_z_uT = hiz / 100.0f;

    int16_t b = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    out->b_uT = b / 100.0f;

    return true;
}

void printCompassData(const CompassData_t *d, uint32_t seq)
{
    bool data_ready  = (d->status & STATUS_DATA_READY)  != 0;
    bool hdg_valid   = (d->status & STATUS_HDG_VALID)   != 0;
    bool sens_active = (d->status & STATUS_SENS_ACTIVE) != 0;

    Serial.printf(
        "[#%04lu] STATUS=0x%02X(DR=%d HV=%d SA=%d) | "
        "HDG=%6.1f° | CAL_Q=%d | "
        "HI=[%.2f,%.2f,%.2f]uT | B=%.2fuT\r\n",
        seq,
        d->status, data_ready, hdg_valid, sens_active,
        d->heading_deg,
        d->cal_quality,
        d->hi_x_uT, d->hi_y_uT, d->hi_z_uT,
        d->b_uT
    );
}

void dumpAllRegisters(void)
{
    uint8_t buf[REG_MAP_SIZE] = {0};
    Serial.println("\r\n──────── Register Dump ────────");
    regRead(0x00, buf, REG_MAP_SIZE);
    const char *names[] = {
        "WHO_AM_I   ", "STATUS     ", "CAL_QUALITY", "HEADING_H  ",
        "HEADING_L  ", "HI_X_H     ", "HI_X_L     ", "HI_Y_H     ",
        "HI_Y_L     ", "HI_Z_H     ", "HI_Z_L     ", "B_H        ",
        "B_L        ", "RESET      ", "CONFIG     ", "FETCH      ",
        "CTRL       ",
    };
    for (uint8_t i = 0; i < REG_MAP_SIZE; i++) {
        const char *name = (i < 17) ? names[i] : "           ";
        if (i == 0x1F) name = "LED        ";
        Serial.printf("  [0x%02X] %s = 0x%02X  (%3d)\r\n", i, name, buf[i], buf[i]);
    }
    Serial.println("───────────────────────────────\r\n");
}

/* ════════════════════════════════════════════════════════════════════
 * Test sequences
 * ════════════════════════════════════════════════════════════════════ */

void startStreamingTest(uint8_t rate_bits)
{
    Serial.println("\r\n╔══════════════════════════════════╗");
    Serial.println("║   TEST: STREAMING MODE           ║");
    Serial.println("╚══════════════════════════════════╝");

    g_drdy_count = 0;
    g_drdy_flag  = false;
    g_read_count = 0;
    g_err_count  = 0;

    slaveSoftReset();
    delay(50);

    if (!slaveCheckWhoAmI()) return;

    slaveSetConfig(rate_bits, true, false);   /* mode=STREAMING */
    slaveEnableSensors(true, true, false);    /* MAG + ACC */

    g_mode = MODE_STREAMING;
    Serial.println("[INFO] Waiting for DRDY pulses...\r\n");
}

void startOnRequestTest(void)
{
    Serial.println("\r\n╔══════════════════════════════════╗");
    Serial.println("║   TEST: ON-REQUEST MODE          ║");
    Serial.println("╚══════════════════════════════════╝");

    g_drdy_count = 0;
    g_drdy_flag  = false;
    g_read_count = 0;
    g_err_count  = 0;

    slaveSoftReset();
    delay(50);

    if (!slaveCheckWhoAmI()) return;

    slaveSetConfig(CONFIG_RATE_50HZ, true, true);   /* mode=ON_REQUEST */
    slaveEnableSensors(true, true, false);           /* MAG + ACC */

    g_mode = MODE_ON_REQUEST;
    Serial.println("[INFO] Will fetch every 500ms...\r\n");
}

/* ════════════════════════════════════════════════════════════════════
 * Arduino setup / loop
 * ════════════════════════════════════════════════════════════════════ */

void setup(void)
{
    Serial.begin(115200);
    delay(500);

    Serial.println("\n╔══════════════════════════════════════════╗");
    Serial.println("║  ESP32 I2C Master Mock — e-Compass STM32 ║");
    Serial.println("╠══════════════════════════════════════════╣");
    Serial.println("║  Commands:                               ║");
    Serial.println("║   s → STREAMING mode test               ║");
    Serial.println("║   o → ON-REQUEST mode test              ║");
    Serial.println("║   r → register dump                     ║");
    Serial.println("║   R → software reset slave              ║");
    Serial.println("║   e → enable sensors                    ║");
    Serial.println("║   d → disable sensors                   ║");
    Serial.println("║   1-4 → rate 50/25/10/1 Hz              ║");
    Serial.println("╚══════════════════════════════════════════╝\r\n");

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);   /* 100 kHz — safe starting point */

    /* DRDY: rising edge interrupt */
    pinMode(PIN_DRDY, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_DRDY), drdy_isr, RISING);

    /* Quick connection check */
    Wire.beginTransmission(SLAVE_ADDR);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
        Serial.printf("[INIT] Slave 0x%02X found on bus ✓\r\n", SLAVE_ADDR);
        slaveCheckWhoAmI();
    } else {
        Serial.printf("[INIT] Slave 0x%02X NOT found (err=%d) ✗\r\n", SLAVE_ADDR, err);
        Serial.println("[INIT] Check wiring and pull-ups!");
    }
}

void loop(void)
{
    /* ── Serial command handler ───────────────────────────────────── */
    if (Serial.available()) {
        char cmd = Serial.read();
        switch (cmd) {
            case 's': startStreamingTest(CONFIG_RATE_50HZ); break;
            case 'o': startOnRequestTest();                  break;
            case 'r': dumpAllRegisters();                    break;
            case 'R': slaveSoftReset();                      break;
            case 'e': slaveEnableSensors(true, true, false); break;
            case 'd': slaveDisableSensors(); g_mode = MODE_IDLE; break;
            case '1': slaveSetConfig(CONFIG_RATE_50HZ, true,
                          g_mode == MODE_ON_REQUEST); break;
            case '2': slaveSetConfig(CONFIG_RATE_25HZ, true,
                          g_mode == MODE_ON_REQUEST); break;
            case '3': slaveSetConfig(CONFIG_RATE_10HZ, true,
                          g_mode == MODE_ON_REQUEST); break;
            case '4': slaveSetConfig(CONFIG_RATE_1HZ,  true,
                          g_mode == MODE_ON_REQUEST); break;
            default: break;
        }
    }

    /* ── STREAMING: handle DRDY from ISR flag ────────────────────── */
    if (g_mode == MODE_STREAMING && g_drdy_flag)
    {
        g_drdy_flag = false;

        CompassData_t data;
        if (readCompassData(&data)) {
            g_read_count++;
            printCompassData(&data, g_read_count);

            /* Sanity checks */
            if (data.heading_deg > 360.0f) {
                Serial.println("[WARN] Heading > 360°!");
            }
            if ((data.status & STATUS_DATA_READY) == 0) {
                Serial.println("[WARN] DATA_READY bit not set in STATUS!");
            }
        }
    }

    /* ── ON_REQUEST: fetch every 500ms ──────────────────────────── */
    if (g_mode == MODE_ON_REQUEST)
    {
        static uint32_t last_fetch_ms = 0;
        uint32_t now = millis();

        if (now - last_fetch_ms >= 500UL)
        {
            last_fetch_ms = now;

            /* 1. Send fetch trigger */
            slaveFetch();
            Serial.printf("[FETCH] trigger sent @ %lums\r\n", now);

            /* 2. Wait for DRDY (max 100ms timeout) */
            uint32_t t0 = millis();
            bool got_drdy = false;
            while (millis() - t0 < 100UL) {
                if (g_drdy_flag) {
                    g_drdy_flag = false;
                    got_drdy = true;
                    break;
                }
            }

            if (!got_drdy) {
                Serial.println("[WARN] DRDY timeout after FETCH!");
                g_err_count++;
                return;
            }

            uint32_t drdy_latency_ms = millis() - t0;

            /* 3. Read data */
            CompassData_t data;
            if (readCompassData(&data)) {
                g_read_count++;
                Serial.printf("[DRDY] latency=%lums | ", drdy_latency_ms);
                printCompassData(&data, g_read_count);
            }
        }
    }

    /* ── Periodic stats (every 10s) ──────────────────────────────── */
    static uint32_t last_stats_ms = 0;
    if (millis() - last_stats_ms >= 10000UL && g_mode != MODE_IDLE)
    {
        last_stats_ms = millis();
        Serial.printf("\n[STATS] reads=%lu  DRDY_pulses=%lu  errors=%lu\r\n\n",
                      g_read_count, g_drdy_count, g_err_count);
    }
}