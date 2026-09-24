#include "bmi160_gyro.h"

#include <Wire.h>

#include "config.h"

namespace {

// The BMI160 shares I2C1 with the optional OLED.
constexpr uint32_t I2C_CLOCK_HZ = 400000;

constexpr uint8_t BMI160_ADDRESS_LOW = 0x68;
constexpr uint8_t BMI160_ADDRESS_HIGH = 0x69;
constexpr uint8_t BMI160_CHIP_ID_REG = 0x00;
constexpr uint8_t BMI160_CHIP_ID = 0xD1;
constexpr uint8_t BMI160_GYRO_Z_LSB_REG = 0x10;
constexpr uint8_t BMI160_GYRO_CONFIG_REG = 0x42;
constexpr uint8_t BMI160_GYRO_RANGE_REG = 0x43;
constexpr uint8_t BMI160_COMMAND_REG = 0x7E;

constexpr uint8_t BMI160_SOFT_RESET = 0xB6;
constexpr uint8_t BMI160_GYRO_NORMAL_MODE = 0x15;
constexpr uint8_t BMI160_GYRO_CONFIG_100_HZ = 0x28;
constexpr uint8_t BMI160_GYRO_RANGE_1000_DPS = 0x01;

// At the configured +/-1000 dps range, the signed 16-bit output spans
// -1000 to almost +1000 dps.
constexpr float GYRO_DPS_PER_LSB = 1000.0f / 32768.0f;
constexpr uint16_t CALIBRATION_SAMPLES = 1000;
constexpr uint32_t SAMPLE_INTERVAL_US = 10000; // Matches the 100 Hz gyro ODR.

uint8_t bmi160Address = BMI160_ADDRESS_LOW;
uint32_t previousSampleMicros = 0;
uint32_t previousReadAttemptMicros = 0;
bool lastReadSucceeded = true;

bool i2cDevicePresent(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

bool writeBmi160Register(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(bmi160Address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readBmi160Registers(uint8_t startRegister, uint8_t *data, uint8_t length) {
    Wire.beginTransmission(bmi160Address);
    Wire.write(startRegister);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    const uint8_t received =
        Wire.requestFrom(bmi160Address, length, static_cast<uint8_t>(true));
    if (received != length) {
        while (Wire.available()) {
            Wire.read();
        }
        return false;
    }

    for (uint8_t i = 0; i < length; ++i) {
        data[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

bool readBmi160Register(uint8_t reg, uint8_t &value) {
    return readBmi160Registers(reg, &value, 1);
}

bool findBmi160() {
    const uint8_t addresses[] = {BMI160_ADDRESS_LOW, BMI160_ADDRESS_HIGH};
    for (uint8_t address : addresses) {
        bmi160Address = address;
        uint8_t chipId = 0;
        if (i2cDevicePresent(address) &&
            readBmi160Register(BMI160_CHIP_ID_REG, chipId) &&
            chipId == BMI160_CHIP_ID) {
            return true;
        }
    }
    return false;
}

bool initializeBmi160() {
    if (!findBmi160()) {
        return false;
    }

    if (!writeBmi160Register(BMI160_COMMAND_REG, BMI160_SOFT_RESET)) {
        return false;
    }
    delay(100);

    uint8_t chipId = 0;
    if (!readBmi160Register(BMI160_CHIP_ID_REG, chipId) ||
        chipId != BMI160_CHIP_ID) {
        return false;
    }

    // A reset leaves the gyro suspended. Put it in normal mode before use.
    if (!writeBmi160Register(BMI160_COMMAND_REG, BMI160_GYRO_NORMAL_MODE)) {
        return false;
    }
    delay(100);

    return writeBmi160Register(BMI160_GYRO_CONFIG_REG,
                               BMI160_GYRO_CONFIG_100_HZ) &&
           writeBmi160Register(BMI160_GYRO_RANGE_REG,
                               BMI160_GYRO_RANGE_1000_DPS);
}

bool readGyroZDps(float &gyroZDps) {
    uint8_t bytes[2] = {};
    if (!readBmi160Registers(BMI160_GYRO_Z_LSB_REG, bytes, sizeof(bytes))) {
        return false;
    }

    const int16_t rawGyroZ = static_cast<int16_t>(
        (static_cast<uint16_t>(bytes[1]) << 8) | bytes[0]);
    gyroZDps = static_cast<float>(rawGyroZ) * GYRO_DPS_PER_LSB;
    return true;
}

bool calibrateGyroZ(float &biasZ) {
    double sumOfGyroZSamples = 0.0;
    uint16_t samplesCollected = 0;

    while (samplesCollected < CALIBRATION_SAMPLES) {
        const uint32_t sampleStartedAt = micros();
        float gyroZDps = 0.0f;
        if (readGyroZDps(gyroZDps)) {
            sumOfGyroZSamples += gyroZDps;
            ++samplesCollected;
        }

        const uint32_t elapsedUs = micros() - sampleStartedAt;
        if (elapsedUs < SAMPLE_INTERVAL_US) {
            delay((SAMPLE_INTERVAL_US - elapsedUs + 999U) / 1000U);
        }
    }

    biasZ = static_cast<float>(sumOfGyroZSamples /
                               static_cast<double>(samplesCollected));
    return true;
}

} // namespace

float gyroBiasZ = 0.13f;
float correctedGyroZ = 0.0f;
float currentHeading = 0.0f;

bool BMI160Gyro_Init() {
    // setSDA/setSCL must be called before Wire.begin() in STM32duino.
    Wire.setSDA(OLED_SDA);
    Wire.setSCL(OLED_SCL);
    Wire.begin();
    Wire.setClock(I2C_CLOCK_HZ);
    delay(100);

    if (!initializeBmi160() || !calibrateGyroZ(gyroBiasZ)) {
        return false;
    }

    correctedGyroZ = 0.0f;
    currentHeading = 0.0f;
    previousSampleMicros = micros();
    previousReadAttemptMicros = previousSampleMicros;
    lastReadSucceeded = true;
    return true;
}

bool BMI160Gyro_Update() {
    const uint32_t currentSampleMicros = micros();
    const uint32_t elapsedAttemptMicros =
        currentSampleMicros - previousReadAttemptMicros;
    // Multiple callers may service the gyro in the same loop pass. Do not read
    // or integrate again until the configured 100 Hz sample interval has elapsed.
    if (elapsedAttemptMicros < SAMPLE_INTERVAL_US) {
        return lastReadSucceeded;
    }
    previousReadAttemptMicros = currentSampleMicros;

    float gyroZDps = 0.0f;
    if (!readGyroZDps(gyroZDps)) {
        lastReadSucceeded = false;
        return false;
    }

    // Only a successful reading commits the integration timestamp. If an I2C
    // read fails, the next successful sample retains all elapsed real time.
    const uint32_t elapsedSampleMicros =
        currentSampleMicros - previousSampleMicros;
    const float dt = static_cast<float>(elapsedSampleMicros) / 1000000.0f;
    previousSampleMicros = currentSampleMicros;

    correctedGyroZ = gyroZDps - gyroBiasZ;
    currentHeading += correctedGyroZ * dt;
    lastReadSucceeded = true;
    return true;
}
