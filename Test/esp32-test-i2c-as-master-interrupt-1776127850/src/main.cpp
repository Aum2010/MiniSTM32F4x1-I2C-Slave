#include <Arduino.h>
#include <Wire.h>

#define SLAVE_ADDR      0x48
#define REG_WHO_AM_I    0x00
#define REG_STATUS      0x01
#define REG_DATA_H      0x02
#define REG_DATA_L      0x03
#define REG_CONFIG      0x04
#define REG_THRESHOLD_H 0x05
#define REG_THRESHOLD_L 0x06
#define REG_RESET       0x07

#define DRDY_PIN        4
#define WHO_AM_I_VAL    0xAB

volatile bool dataReady = false;

void IRAM_ATTR onDRDY() {
    dataReady = true;
}

// ── Helpers ──────────────────────────────────────────────

uint8_t readReg(uint8_t reg) {
    Wire.beginTransmission(SLAVE_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(SLAVE_ADDR, 1);
    return Wire.available() ? Wire.read() : 0xFF;
}

void writeReg(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(SLAVE_ADDR);
    Wire.write(reg);
    Wire.write(data);
    Wire.endTransmission();
}

void readBurst(uint8_t startReg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(SLAVE_ADDR);
    Wire.write(startReg);
    Wire.endTransmission(false);
    Wire.requestFrom(SLAVE_ADDR, (uint8_t)len);
    for (uint8_t i = 0; i < len && Wire.available(); i++)
        buf[i] = Wire.read();
}

// ── Test cases ───────────────────────────────────────────

bool test_WhoAmI() {
    uint8_t val = readReg(REG_WHO_AM_I);
    bool pass = (val == WHO_AM_I_VAL);
    Serial.printf("[WHO_AM_I]    read=0x%02X %s\r\n", val, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_ReadOnlyGuard() {
    // เขียนลง WHO_AM_I (R only) แล้ว verify ต้องไม่เปลี่ยน
    writeReg(REG_WHO_AM_I, 0x00);
    uint8_t val = readReg(REG_WHO_AM_I);
    bool pass = (val == WHO_AM_I_VAL);
    Serial.printf("[R Guard]     WHO_AM_I after write=0x%02X %s\r\n", val, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_WriteReadConfig() {
    writeReg(REG_CONFIG, 0xA5);
    uint8_t val = readReg(REG_CONFIG);
    bool pass = (val == 0xA5);
    Serial.printf("[CONFIG R/W]  read=0x%02X %s\r\n", val, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_Threshold() {
    writeReg(REG_THRESHOLD_H, 0x07);
    writeReg(REG_THRESHOLD_L, 0xD0);  // threshold = 0x07D0 = 2000
    uint8_t h = readReg(REG_THRESHOLD_H);
    uint8_t l = readReg(REG_THRESHOLD_L);
    bool pass = (h == 0x07 && l == 0xD0);
    Serial.printf("[THRESHOLD]   H=0x%02X L=0x%02X => %d %s\r\n",
                  h, l, (h << 8) | l, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_WriteOnlyReset() {
    // REG_RESET = W only → อ่านควรได้ 0x00 (slave return 0x00 เพราะไม่มี R perm)
    writeReg(REG_RESET, 0x01);
    delay(10);  // รอ slave reset เสร็จ
    uint8_t val = readReg(REG_RESET);
    bool pass = (val == 0x00);
    Serial.printf("[W Guard]     RESET read=0x%02X %s\r\n", val, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_WhoAmI_AfterReset() {
    // หลัง reset WHO_AM_I ต้องยังเป็น 0xAB
    uint8_t val = readReg(REG_WHO_AM_I);
    bool pass = (val == WHO_AM_I_VAL);
    Serial.printf("[Post-Reset]  WHO_AM_I=0x%02X %s\r\n", val, pass ? "PASS" : "FAIL");
    return pass;
}

bool test_BurstRead() {
    uint8_t buf[3];
    readBurst(REG_STATUS, buf, 3);  // STATUS, DATA_H, DATA_L
    Serial.printf("[Burst]       STATUS=0x%02X DATA=%d (0x%02X%02X)\r\n",
                  buf[0], (buf[1] << 8) | buf[2], buf[1], buf[2]);
    return true;  // แค่ดู log
}

// ── Setup / Loop ─────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);
    Wire.setClock(100000);

    pinMode(DRDY_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(DRDY_PIN), onDRDY, RISING);

    delay(500);
    Serial.println("========== I2C Slave Test ==========");

    uint8_t pass = 0, total = 0;
    auto run = [&](bool result) { total++; if (result) pass++; };

    run(test_WhoAmI());
    run(test_ReadOnlyGuard());
    run(test_WriteReadConfig());
    run(test_Threshold());
    run(test_WriteOnlyReset());
    run(test_WhoAmI_AfterReset());
    run(test_BurstRead());

    Serial.printf("====================================\n");
    Serial.printf("Result: %d/%d passed\r\n\n", pass, total);
}

void loop() {
    if (dataReady) {
        dataReady = false;

        uint8_t buf[3];
        readBurst(REG_STATUS, buf, 3);  // STATUS + DATA_H + DATA_L

        if (buf[0] & 0x01) {
            int16_t value = (buf[1] << 8) | buf[2];
            Serial.printf("DRDY! DATA = %d (0x%02X%02X)\r\n", value, buf[1], buf[2]);
        }
    }
}