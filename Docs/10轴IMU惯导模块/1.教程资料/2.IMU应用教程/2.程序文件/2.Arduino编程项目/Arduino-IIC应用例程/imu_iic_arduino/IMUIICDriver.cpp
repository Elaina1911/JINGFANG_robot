/*
 * IMUIICDriver.cpp - 10轴IMU模块 I2C 驱动库实现
 */

#include "IMUIICDriver.h"
#include <string.h>

// 全局量程变量定义
float _acc_fsr = 4.0f;
float _gyro_fsr = 1024.0f;

// ==================== 寄存器定义 ====================
static const uint8_t REG_ATTITUDE     = 0x01;
static const uint8_t REG_QUATERNION   = 0x02;
static const uint8_t REG_ACC_GYRO     = 0x03;
static const uint8_t REG_MAG          = 0x04;
static const uint8_t REG_BARO         = 0x05;

static const uint8_t REG_SAVE         = 0x00;
static const uint8_t REG_SENCAL       = 0x01;
static const uint8_t REG_SENSTA       = 0x02;
static const uint8_t REG_GYROFSR      = 0x03;
static const uint8_t REG_ACCFSR       = 0x04;
static const uint8_t REG_GYROBW       = 0x05;
static const uint8_t REG_ACCBW        = 0x06;
static const uint8_t REG_BAUD         = 0x07;
static const uint8_t REG_RETURNSET    = 0x08;
static const uint8_t REG_RETURNSET2   = 0x09;
static const uint8_t REG_RETURNRATE   = 0x0A;
static const uint8_t REG_ALG          = 0x0B;
static const uint8_t REG_ASM          = 0x0C;
static const uint8_t REG_GAUCAL       = 0x0D;
static const uint8_t REG_BAUCAL       = 0x0E;
static const uint8_t REG_REPORT_ENABLE= 0x0F;
static const uint8_t REG_CONFIG_ALL   = 0x10;
static const uint8_t REG_RESET        = 0x7F;

static const uint8_t IIC_CONFIG_BASE  = 0x80;
static const uint8_t IIC_CONFIG_RESET = 0x91;

static const uint8_t LEN_ATTITUDE     = 6;
static const uint8_t LEN_QUATERNION   = 8;
static const uint8_t LEN_ACC_GYRO     = 12;
static const uint8_t LEN_MAG          = 6;
static const uint8_t LEN_BARO         = 10;

static const uint8_t CAL_BARO = 0x01;
static const uint8_t CAL_MAG  = 0x02;
static const uint8_t CAL_GYRO = 0x04;
static const uint8_t CAL_ACC  = 0x08;

static const uint8_t FLAG_ATTITUDE   = 0x01;
static const uint8_t FLAG_QUATERNION = 0x02;
static const uint8_t FLAG_ACC_GYRO   = 0x04;
static const uint8_t FLAG_MAG        = 0x08;
static const uint8_t FLAG_BARO       = 0x10;
static const uint8_t FLAG_PORT       = 0x20;
static const uint8_t FLAG_ALARM      = 0x40;

static const float DEFAULT_ACC_FSR = 4.0f;
static const float DEFAULT_GYRO_FSR = 1024.0f;
static const char* DEFAULT_ACC_RANGE   = "4G";
static const char* DEFAULT_ACC_BW      = "48.3Hz";
static const char* DEFAULT_GYRO_RANGE  = "1024dps";
static const char* DEFAULT_GYRO_BW     = "32.6Hz";
static const char* DEFAULT_BAUD        = "115200";
static const char* DEFAULT_RETURN_RATE = "100Hz";
static const uint8_t DEFAULT_REPORT_ENABLE_FLAGS = 0x1F;

// ==================== 构造函数 ====================
IMUIICDriver::IMUIICDriver(uint8_t address, uint32_t i2cFreq,
                           int sdaPin, int sclPin,
                           float accFsr, float gyroFsr,
                           uint32_t baudRate)
    : _address(address), _i2c_freq(i2cFreq),
      _sda_pin(sdaPin), _scl_pin(sclPin),
      _baud_rate_cache(baudRate)
{
    _acc_fsr = accFsr;
    _gyro_fsr = gyroFsr;
    strncpy(_return_rate_cache, DEFAULT_RETURN_RATE, sizeof(_return_rate_cache));
    _return_rate_cache[sizeof(_return_rate_cache) - 1] = '\0';
    strncpy(_device_type, "10axis", sizeof(_device_type));
    _device_type[sizeof(_device_type) - 1] = '\0';
}

void IMUIICDriver::begin(uint8_t address, uint32_t i2cFreq,
                         int sdaPin, int sclPin,
                         float accFsr, float gyroFsr,
                         uint32_t baudRate)
{
    _address = address;
    _i2c_freq = i2cFreq;
    _sda_pin = sdaPin;
    _scl_pin = sclPin;
    _baud_rate_cache = baudRate;
    _acc_fsr = accFsr;
    _gyro_fsr = gyroFsr;

    if (_sda_pin >= 0 && _scl_pin >= 0) {
        Wire.begin(_sda_pin, _scl_pin);
    } else {
        Wire.begin();
    }
    Wire.setClock(_i2c_freq);
}

// ==================== 设备类型 ====================
bool IMUIICDriver::setDeviceType(const char *deviceType)
{
    if (strcmp(deviceType, "6axis") == 0 ||
        strcmp(deviceType, "9axis") == 0 ||
        strcmp(deviceType, "10axis") == 0) {
        strncpy(_device_type, deviceType, sizeof(_device_type));
        _device_type[sizeof(_device_type) - 1] = '\0';
        return true;
    }
    return false;
}

const char* IMUIICDriver::getDeviceType() const
{
    return _device_type;
}

bool IMUIICDriver::supportsMag() const
{
    return strcmp(_device_type, "9axis") == 0 || strcmp(_device_type, "10axis") == 0;
}

bool IMUIICDriver::supportsBaro() const
{
    return strcmp(_device_type, "10axis") == 0;
}

// ==================== 小端转换工具函数 ====================
int16_t IMUIICDriver::le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int32_t IMUIICDriver::le32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

float IMUIICDriver::angleFromRaw(int16_t raw)
{
    return raw * 180.0f / 32768.0f;
}

float IMUIICDriver::quatFromRaw(int16_t raw)
{
    return raw / 32768.0f;
}

// ==================== 配置寄存器映射 ====================
uint8_t IMUIICDriver::configRegister(uint8_t reg)
{
    reg = reg & 0xFF;
    if (reg == REG_RESET) {
        return IIC_CONFIG_RESET;
    }
    return reg | IIC_CONFIG_BASE;
}

// ==================== 底层I2C读写 ====================
bool IMUIICDriver::readRegister(uint8_t reg, uint8_t *out, uint8_t len)
{
    Wire.beginTransmission(_address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    uint8_t received = Wire.requestFrom((int)_address, (int)len);
    if (received != len) {
        return false;
    }

    for (uint8_t i = 0; i < len; i++) {
        if (Wire.available()) {
            out[i] = (uint8_t)Wire.read();
        } else {
            return false;
        }
    }
    return true;
}

bool IMUIICDriver::writeRegister(uint8_t reg, const uint8_t *data, uint8_t len)
{
    Wire.beginTransmission(_address);
    Wire.write(reg);
    for (uint8_t i = 0; i < len; i++) {
        Wire.write(data[i]);
    }
    return (Wire.endTransmission() == 0);
}

bool IMUIICDriver::readConfigRegister(uint8_t reg, uint8_t *out, uint8_t len)
{
    return readRegister(configRegister(reg), out, len);
}

bool IMUIICDriver::readConfigU8(uint8_t reg, uint8_t &out)
{
    return readConfigRegister(reg, &out, 1);
}

bool IMUIICDriver::writeConfigRegister(uint8_t reg, const uint8_t *data, uint8_t len, bool verify, uint16_t verifyDelayMs)
{
    bool ok = writeRegister(configRegister(reg), data, len);
    if (verify && ok) {
        delay(verifyDelayMs);
        uint8_t *buf = new uint8_t[len];
        ok = readConfigRegister(reg, buf, len);
        if (ok) {
            for (uint8_t i = 0; i < len; i++) {
                if (buf[i] != data[i]) {
                    ok = false;
                    break;
                }
            }
        }
        delete[] buf;
    }
    return ok;
}

bool IMUIICDriver::writeConfigU8(uint8_t reg, uint8_t value, bool verify, uint16_t verifyDelayMs)
{
    return writeConfigRegister(reg, &value, 1, verify, verifyDelayMs);
}

// ==================== 波特率/频率编码转换 ====================
uint32_t IMUIICDriver::baudCodeToRate(uint8_t code)
{
    switch (code) {
        case 0x00: return 921600;
        case 0x01: return 460800;
        case 0x02: return 256000;
        case 0x03: return 230400;
        case 0x04: return 115200;
        case 0x05: return 57600;
        case 0x06: return 38400;
        case 0x07: return 19200;
        case 0x08: return 9600;
        case 0x09: return 4800;
        case 0x0A: return 2400;
        default:   return 115200;
    }
}

uint8_t IMUIICDriver::baudRateToCode(uint32_t rate)
{
    switch (rate) {
        case 921600: return 0x00;
        case 460800: return 0x01;
        case 256000: return 0x02;
        case 230400: return 0x03;
        case 115200: return 0x04;
        case 57600:  return 0x05;
        case 38400:  return 0x06;
        case 19200:  return 0x07;
        case 9600:   return 0x08;
        case 4800:   return 0x09;
        case 2400:   return 0x0A;
        default:     return 0x04;
    }
}

void IMUIICDriver::rateCodeToString(uint8_t code, char *out, size_t len)
{
    const char *str;
    switch (code) {
        case 0x00: str = "250Hz"; break;
        case 0x01: str = "200Hz"; break;
        case 0x02: str = "125Hz"; break;
        case 0x03: str = "100Hz"; break;
        case 0x04: str = "50Hz";  break;
        case 0x05: str = "20Hz";  break;
        case 0x06: str = "10Hz";  break;
        case 0x07: str = "5Hz";   break;
        case 0x08: str = "2Hz";   break;
        case 0x09: str = "1Hz";   break;
        default:   str = "Unknown"; break;
    }
    strncpy(out, str, len);
    out[len - 1] = '\0';
}

uint8_t IMUIICDriver::rateStringToCode(const char *str)
{
    if (strcmp(str, "250Hz") == 0) return 0x00;
    if (strcmp(str, "200Hz") == 0) return 0x01;
    if (strcmp(str, "125Hz") == 0) return 0x02;
    if (strcmp(str, "100Hz") == 0) return 0x03;
    if (strcmp(str, "50Hz")  == 0) return 0x04;
    if (strcmp(str, "20Hz")  == 0) return 0x05;
    if (strcmp(str, "10Hz")  == 0) return 0x06;
    if (strcmp(str, "5Hz")   == 0) return 0x07;
    if (strcmp(str, "2Hz")   == 0) return 0x08;
    if (strcmp(str, "1Hz")   == 0) return 0x09;
    return 0x02;
}

// ==================== 量程/带宽编码转换 ====================
bool IMUIICDriver::accRangeToCode(const char *range, uint8_t &code)
{
    if (strcmp(range, "2G")  == 0) { code = 0x00; return true; }
    if (strcmp(range, "4G")  == 0) { code = 0x01; return true; }
    if (strcmp(range, "8G")  == 0) { code = 0x02; return true; }
    if (strcmp(range, "16G") == 0) { code = 0x03; return true; }
    return false;
}

void IMUIICDriver::accCodeToRange(uint8_t code, char *out, size_t len)
{
    switch (code) {
        case 0x00: strncpy(out, "2G", len); break;
        case 0x01: strncpy(out, "4G", len); break;
        case 0x02: strncpy(out, "8G", len); break;
        case 0x03: strncpy(out, "16G", len); break;
        default:   snprintf(out, len, "0x%02X", code); break;
    }
    out[len - 1] = '\0';
}

float IMUIICDriver::accCodeToFsr(uint8_t code)
{
    switch (code) {
        case 0x00: return 2.0f;
        case 0x01: return 4.0f;
        case 0x02: return 8.0f;
        case 0x03: return 16.0f;
        default:   return 4.0f;
    }
}

bool IMUIICDriver::gyroRangeToCode(const char *range, uint8_t &code)
{
    if (strcmp(range, "256dps")  == 0) { code = 0x00; return true; }
    if (strcmp(range, "512dps")  == 0) { code = 0x01; return true; }
    if (strcmp(range, "1024dps") == 0) { code = 0x02; return true; }
    if (strcmp(range, "2048dps") == 0) { code = 0x03; return true; }
    return false;
}

void IMUIICDriver::gyroCodeToRange(uint8_t code, char *out, size_t len)
{
    switch (code) {
        case 0x00: strncpy(out, "256dps", len); break;
        case 0x01: strncpy(out, "512dps", len); break;
        case 0x02: strncpy(out, "1024dps", len); break;
        case 0x03: strncpy(out, "2048dps", len); break;
        default:   snprintf(out, len, "0x%02X", code); break;
    }
    out[len - 1] = '\0';
}

float IMUIICDriver::gyroCodeToFsr(uint8_t code)
{
    switch (code) {
        case 0x00: return 256.0f;
        case 0x01: return 512.0f;
        case 0x02: return 1024.0f;
        case 0x03: return 2048.0f;
        default:   return 1024.0f;
    }
}

bool IMUIICDriver::accBwToCode(const char *bw, uint8_t &code)
{
    if (strcmp(bw, "23.9Hz") == 0 || strcmp(bw, "218Hz") == 0) { code = 0x00; return true; }
    if (strcmp(bw, "32.6Hz") == 0 || strcmp(bw, "99Hz")  == 0) { code = 0x01; return true; }
    if (strcmp(bw, "48.3Hz") == 0 || strcmp(bw, "45Hz")  == 0) { code = 0x02; return true; }
    if (strcmp(bw, "119.9Hz")== 0 || strcmp(bw, "22Hz")  == 0) { code = 0x03; return true; }
    return false;
}

void IMUIICDriver::accBwCodeToString(uint8_t code, char *out, size_t len)
{
    switch (code) {
        case 0x00: strncpy(out, "23.9Hz", len); break;
        case 0x01: strncpy(out, "32.6Hz", len); break;
        case 0x02: strncpy(out, "48.3Hz", len); break;
        case 0x03: strncpy(out, "119.9Hz", len); break;
        default:   snprintf(out, len, "0x%02X", code); break;
    }
    out[len - 1] = '\0';
}

bool IMUIICDriver::gyroBwToCode(const char *bw, uint8_t &code)
{
    if (strcmp(bw, "23.9Hz") == 0 || strcmp(bw, "176Hz") == 0) { code = 0x00; return true; }
    if (strcmp(bw, "32.6Hz") == 0 || strcmp(bw, "92Hz")  == 0) { code = 0x01; return true; }
    if (strcmp(bw, "48.3Hz") == 0 || strcmp(bw, "41Hz")  == 0) { code = 0x02; return true; }
    if (strcmp(bw, "119.9Hz")== 0 || strcmp(bw, "20Hz")  == 0) { code = 0x03; return true; }
    return false;
}

void IMUIICDriver::gyroBwCodeToString(uint8_t code, char *out, size_t len)
{
    switch (code) {
        case 0x00: strncpy(out, "23.9Hz", len); break;
        case 0x01: strncpy(out, "32.6Hz", len); break;
        case 0x02: strncpy(out, "48.3Hz", len); break;
        case 0x03: strncpy(out, "119.9Hz", len); break;
        default:   snprintf(out, len, "0x%02X", code); break;
    }
    out[len - 1] = '\0';
}

// ==================== 波特率与回传速率自动调整 ====================
void IMUIICDriver::autoAdjustComm(uint8_t &baudCode, uint8_t &rateCode)
{
    static const uint8_t maxRateByBaud[] = {
        0x00, 0x00, 0x00, 0x00,  // 0x00..0x03 -> 250Hz
        0x02,                    // 0x04 -> 125Hz
        0x04, 0x04,              // 0x05, 0x06 -> 50Hz
        0x05, 0x06, 0x07, 0x08  // 0x07..0x0A
    };
    static const uint8_t minBaudByRate[] = {
        0x03, 0x03, 0x04, 0x04,  // 0x00..0x03
        0x06, 0x07, 0x08, 0x09,  // 0x04..0x07
        0x0A, 0x0A               // 0x08, 0x09
    };

    uint8_t maxRate = (baudCode <= 0x0A) ? maxRateByBaud[baudCode] : 0x00;
    if (rateCode < maxRate) {
        rateCode = maxRate;
    }
    uint8_t minBaud = (rateCode <= 0x09) ? minBaudByRate[rateCode] : 0x00;
    if (baudCode > minBaud) {
        baudCode = minBaud;
    }
}

// ==================== 配置写入接口 ====================
bool IMUIICDriver::saveConfig(bool verify)
{
    return writeConfigU8(REG_SAVE, 0x00, verify);
}

bool IMUIICDriver::restoreDefaultConfig(bool verify)
{
    bool ok = writeConfigU8(REG_RESET, 0x00, verify);
    _acc_fsr = accCodeToFsr(0x01);
    _gyro_fsr = gyroCodeToFsr(0x02);
    _baud_rate_cache = 115200;
    strncpy(_return_rate_cache, "100Hz", sizeof(_return_rate_cache));
    _return_rate_cache[sizeof(_return_rate_cache) - 1] = '\0';
    return ok;
}

bool IMUIICDriver::resetConfig(bool verify)
{
    return restoreDefaultConfig(verify);
}

bool IMUIICDriver::startGyroCalibration(bool verify)
{
    return writeConfigU8(REG_SENCAL, 0x00, verify);
}

bool IMUIICDriver::startMagCalibration(bool verify)
{
    return writeConfigU8(REG_SENCAL, 0x01, verify);
}

bool IMUIICDriver::startBaroZeroCalibration(bool verify)
{
    return writeConfigU8(REG_SENCAL, 0x02, verify);
}

bool IMUIICDriver::setAccRange(const char *range, bool verify)
{
    uint8_t code;
    if (!accRangeToCode(range, code)) return false;
    return setAccRange(code, verify);
}

bool IMUIICDriver::setAccRange(uint8_t code, bool verify)
{
    bool ok = writeConfigU8(REG_ACCFSR, code, verify);
    if (ok) _acc_fsr = accCodeToFsr(code);
    return ok;
}

bool IMUIICDriver::setAccBandwidth(const char *bw, bool verify)
{
    uint8_t code;
    if (!accBwToCode(bw, code)) return false;
    return setAccBandwidth(code, verify);
}

bool IMUIICDriver::setAccBandwidth(uint8_t code, bool verify)
{
    return writeConfigU8(REG_ACCBW, code, verify);
}

bool IMUIICDriver::setGyroRange(const char *range, bool verify)
{
    uint8_t code;
    if (!gyroRangeToCode(range, code)) return false;
    return setGyroRange(code, verify);
}

bool IMUIICDriver::setGyroRange(uint8_t code, bool verify)
{
    bool ok = writeConfigU8(REG_GYROFSR, code, verify);
    if (ok) _gyro_fsr = gyroCodeToFsr(code);
    return ok;
}

bool IMUIICDriver::setGyroBandwidth(const char *bw, bool verify)
{
    uint8_t code;
    if (!gyroBwToCode(bw, code)) return false;
    return setGyroBandwidth(code, verify);
}

bool IMUIICDriver::setGyroBandwidth(uint8_t code, bool verify)
{
    return writeConfigU8(REG_GYROBW, code, verify);
}

bool IMUIICDriver::setBaudRate(const char *rate, bool verify)
{
    uint32_t r = (uint32_t)atoi(rate);
    return setBaudRate(r, verify);
}

bool IMUIICDriver::setBaudRate(uint32_t rate, bool verify)
{
    uint8_t code = baudRateToCode(rate);
    bool ok = writeConfigU8(REG_BAUD, code, verify);
    if (ok) _baud_rate_cache = baudCodeToRate(code);
    return ok;
}

bool IMUIICDriver::setReturnRate(const char *rate, bool verify)
{
    uint8_t code = rateStringToCode(rate);
    return setReturnRate(code, verify);
}

bool IMUIICDriver::setReturnRate(uint8_t code, bool verify)
{
    bool ok = writeConfigU8(REG_RETURNRATE, code, verify);
    if (ok) rateCodeToString(code, _return_rate_cache, sizeof(_return_rate_cache));
    return ok;
}

CommConfig IMUIICDriver::setCommConfig(const char *baudRate, const char *returnRate, bool autoAdjust, bool verify)
{
    uint32_t r = (uint32_t)atoi(baudRate);
    return setCommConfig(r, returnRate, autoAdjust, verify);
}

CommConfig IMUIICDriver::setCommConfig(uint32_t baudRate, const char *returnRate, bool autoAdjust, bool verify)
{
    uint8_t baudCode = baudRateToCode(baudRate);
    uint8_t rateCode = rateStringToCode(returnRate);
    if (autoAdjust) {
        autoAdjustComm(baudCode, rateCode);
    }
    setBaudRate(baudCode, verify);
    setReturnRate(rateCode, verify);
    CommConfig cfg;
    cfg.baud_rate = _baud_rate_cache;
    strncpy(cfg.return_rate, _return_rate_cache, sizeof(cfg.return_rate));
    cfg.return_rate[sizeof(cfg.return_rate) - 1] = '\0';
    return cfg;
}

bool IMUIICDriver::setReportFlags(uint8_t flags, bool verify)
{
    return writeConfigU8(REG_RETURNSET, flags, verify);
}

bool IMUIICDriver::setReportFlags2(uint8_t flags, bool verify)
{
    return writeConfigU8(REG_RETURNSET2, flags, verify);
}

bool IMUIICDriver::setReportContent(bool attitude, bool quaternion, bool acc_gyro, bool mag, bool baro, bool port, bool alarm, bool verify)
{
    uint8_t flags = 0;
    if (attitude)   flags |= FLAG_ATTITUDE;
    if (quaternion) flags |= FLAG_QUATERNION;
    if (acc_gyro)   flags |= FLAG_ACC_GYRO;
    if (mag)        flags |= FLAG_MAG;
    if (baro)       flags |= FLAG_BARO;
    if (port)       flags |= FLAG_PORT;
    if (alarm)      flags |= FLAG_ALARM;
    return setReportFlags(flags, verify);
}

bool IMUIICDriver::setAutoReport(bool enabled, bool verify)
{
    return writeConfigU8(REG_REPORT_ENABLE, enabled ? 0x01 : 0x00, verify);
}

bool IMUIICDriver::setAlgorithm(const char *alg, bool verify)
{
    uint8_t code;
    if (strcmp(alg, "6axis") == 0) code = 0x00;
    else if (strcmp(alg, "9axis") == 0) code = 0x01;
    else return false;
    return setAlgorithm(code, verify);
}

bool IMUIICDriver::setAlgorithm(uint8_t code, bool verify)
{
    return writeConfigU8(REG_ALG, code, verify);
}

bool IMUIICDriver::setGyroAutoCalibration(bool enabled, bool verify)
{
    return writeConfigU8(REG_GAUCAL, enabled ? 0x01 : 0x00, verify);
}

bool IMUIICDriver::setBaroAutoCalibration(bool enabled, bool verify)
{
    return writeConfigU8(REG_BAUCAL, enabled ? 0x01 : 0x00, verify);
}

bool IMUIICDriver::setDefaultReportContent(bool verify)
{
    uint8_t flags = 0x07; // 6axis default: attitude, quaternion, acc_gyro
    if (supportsMag()) flags |= 0x08;
    if (supportsBaro()) flags |= 0x10;
    return setReportFlags(flags, verify);
}

// ==================== 配置读取接口 ====================
SensorCalStatus IMUIICDriver::readSensorCalStatus()
{
    SensorCalStatus s = {0, false, false, false, false};
    uint8_t raw;
    if (!readConfigU8(REG_SENSTA, raw)) return s;
    s.raw = raw;
    s.baro = (raw & CAL_BARO) != 0;
    s.mag  = (raw & CAL_MAG)  != 0;
    s.gyro = (raw & CAL_GYRO) != 0;
    s.acc  = (raw & CAL_ACC)  != 0;
    return s;
}

bool IMUIICDriver::getAccRange(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_ACCFSR, code)) return false;
    accCodeToRange(code, out, len);
    return true;
}

bool IMUIICDriver::getAccRange(uint8_t &code)
{
    return readConfigU8(REG_ACCFSR, code);
}

bool IMUIICDriver::getAccBandwidth(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_ACCBW, code)) return false;
    accBwCodeToString(code, out, len);
    return true;
}

bool IMUIICDriver::getAccBandwidth(uint8_t &code)
{
    return readConfigU8(REG_ACCBW, code);
}

bool IMUIICDriver::getGyroRange(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_GYROFSR, code)) return false;
    gyroCodeToRange(code, out, len);
    return true;
}

bool IMUIICDriver::getGyroRange(uint8_t &code)
{
    return readConfigU8(REG_GYROFSR, code);
}

bool IMUIICDriver::getGyroBandwidth(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_GYROBW, code)) return false;
    gyroBwCodeToString(code, out, len);
    return true;
}

bool IMUIICDriver::getGyroBandwidth(uint8_t &code)
{
    return readConfigU8(REG_GYROBW, code);
}

bool IMUIICDriver::getBaudRate(uint32_t &rate)
{
    uint8_t code;
    if (!readConfigU8(REG_BAUD, code)) return false;
    rate = baudCodeToRate(code);
    return true;
}

bool IMUIICDriver::getBaudRate(uint8_t &code)
{
    return readConfigU8(REG_BAUD, code);
}

bool IMUIICDriver::getReturnRate(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_RETURNRATE, code)) return false;
    rateCodeToString(code, out, len);
    return true;
}

bool IMUIICDriver::getReturnRate(uint8_t &code)
{
    return readConfigU8(REG_RETURNRATE, code);
}

ReportContent IMUIICDriver::getReportContent()
{
    uint8_t raw = 0;
    readConfigU8(REG_RETURNSET, raw);
    return decodeReportFlags(raw);
}

bool IMUIICDriver::getReportFlags(uint8_t &flags)
{
    return readConfigU8(REG_RETURNSET, flags);
}

bool IMUIICDriver::getReportFlags2(uint8_t &flags)
{
    return readConfigU8(REG_RETURNSET2, flags);
}

bool IMUIICDriver::getAutoReport(bool &enabled)
{
    uint8_t val;
    if (!readConfigU8(REG_REPORT_ENABLE, val)) return false;
    enabled = val != 0;
    return true;
}

bool IMUIICDriver::getAlgorithm(char *out, size_t len)
{
    uint8_t code;
    if (!readConfigU8(REG_ALG, code)) return false;
    if (code == 0x00) strncpy(out, "6axis", len);
    else if (code == 0x01) strncpy(out, "9axis", len);
    else snprintf(out, len, "0x%02X", code);
    out[len - 1] = '\0';
    return true;
}

bool IMUIICDriver::getAlgorithm(uint8_t &code)
{
    return readConfigU8(REG_ALG, code);
}

bool IMUIICDriver::getGyroAutoCalibration(bool &enabled)
{
    uint8_t val;
    if (!readConfigU8(REG_GAUCAL, val)) return false;
    enabled = val != 0;
    return true;
}

bool IMUIICDriver::getBaroAutoCalibration(bool &enabled)
{
    uint8_t val;
    if (!readConfigU8(REG_BAUCAL, val)) return false;
    enabled = val != 0;
    return true;
}

AllConfig IMUIICDriver::readAllConfig()
{
    AllConfig cfg;
    memset(&cfg, 0, sizeof(cfg));

    cfg.sensor_cal_status = readSensorCalStatus();

    getAccRange(cfg.acc_range, sizeof(cfg.acc_range));
    getAccBandwidth(cfg.acc_bandwidth, sizeof(cfg.acc_bandwidth));
    getGyroRange(cfg.gyro_range, sizeof(cfg.gyro_range));
    getGyroBandwidth(cfg.gyro_bandwidth, sizeof(cfg.gyro_bandwidth));
    getBaudRate(cfg.baud_rate);
    cfg.report_content = getReportContent();
    getReturnRate(cfg.return_rate, sizeof(cfg.return_rate));
    getAlgorithm(cfg.algorithm, sizeof(cfg.algorithm));
    getGyroAutoCalibration(cfg.gyro_auto_calibration);
    getBaroAutoCalibration(cfg.baro_auto_calibration);

    return cfg;
}

bool IMUIICDriver::readConfigAllRaw(uint8_t *out, uint8_t len)
{
    return readConfigRegister(REG_CONFIG_ALL, out, len);
}

// ==================== 数据读取接口 ====================
AttitudeData IMUIICDriver::readAttitude()
{
    AttitudeData d;
    memset(&d, 0, sizeof(d));
    uint8_t buf[6];
    if (!readRegister(REG_ATTITUDE, buf, 6)) return d;

    // 构建 raw_hex
    snprintf(d.raw_hex, sizeof(d.raw_hex),
             "%02X %02X %02X %02X %02X %02X",
             buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);

    d.roll  = angleFromRaw(le16(buf + 0));
    d.pitch = angleFromRaw(le16(buf + 2));
    d.yaw   = angleFromRaw(le16(buf + 4));
    return d;
}

QuaternionData IMUIICDriver::readQuaternion()
{
    QuaternionData d;
    memset(&d, 0, sizeof(d));
    uint8_t buf[8];
    if (!readRegister(REG_QUATERNION, buf, 8)) return d;
    d.q0 = quatFromRaw(le16(buf + 0));
    d.q1 = quatFromRaw(le16(buf + 2));
    d.q2 = quatFromRaw(le16(buf + 4));
    d.q3 = quatFromRaw(le16(buf + 6));
    return d;
}

AccGyroData IMUIICDriver::readAccGyro()
{
    AccGyroData d;
    memset(&d, 0, sizeof(d));
    uint8_t buf[14];
    if (!readRegister(REG_ACC_GYRO, buf, 14)) return d;

    snprintf(d.raw_hex, sizeof(d.raw_hex),
             "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X",
             buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6],
             buf[7], buf[8], buf[9], buf[10], buf[11], buf[12], buf[13]);

    int16_t ax_r = le16(buf + 0);
    int16_t ay_r = le16(buf + 2);
    int16_t az_r = le16(buf + 4);
    int16_t gx_r = le16(buf + 6);
    int16_t gy_r = le16(buf + 8);
    int16_t gz_r = le16(buf + 10);
    int16_t temp_r = le16(buf + 12);

    d.ax_lsb = ax_r;
    d.ay_lsb = ay_r;
    d.az_lsb = az_r;
    d.gx_lsb = gx_r;
    d.gy_lsb = gy_r;
    d.gz_lsb = gz_r;
    d.gyro_temperature_raw = temp_r;

    d.ax = ax_r / 32768.0f * _acc_fsr;
    d.ay = ay_r / 32768.0f * _acc_fsr;
    d.az = az_r / 32768.0f * _acc_fsr;
    d.gx = gx_r / 32768.0f * _gyro_fsr;
    d.gy = gy_r / 32768.0f * _gyro_fsr;
    d.gz = gz_r / 32768.0f * _gyro_fsr;

    d.ax_g = d.ax;
    d.ay_g = d.ay;
    d.az_g = d.az;
    d.gx_dps = d.gx;
    d.gy_dps = d.gy;
    d.gz_dps = d.gz;
    d.gyro_temperature_c = temp_r / 256.0f;

    return d;
}

MagData IMUIICDriver::readMag()
{
    MagData d;
    memset(&d, 0, sizeof(d));
    uint8_t buf[6];
    if (!readRegister(REG_MAG, buf, 6)) return d;
    d.mx = le16(buf + 0);
    d.my = le16(buf + 2);
    d.mz = le16(buf + 4);
    return d;
}

BaroData IMUIICDriver::readBaro()
{
    BaroData d;
    memset(&d, 0, sizeof(d));
    uint8_t buf[10];
    if (!readRegister(REG_BARO, buf, 10)) return d;
    d.pressure_pa       = le32(buf + 0);
    d.pressure_hpa      = d.pressure_pa / 100.0f;
    d.altitude_cm       = le32(buf + 4);
    d.altitude_m        = d.altitude_cm / 100.0f;
    d.temperature_centi = le16(buf + 8);
    d.temperature_c     = d.temperature_centi / 100.0f;
    return d;
}

AllData IMUIICDriver::readAll()
{
    AllData d;
    d.attitude    = readAttitude();
    d.quaternion  = readQuaternion();
    d.acc_gyro    = readAccGyro();
    d.mag         = readMag();
    d.baro        = readBaro();
    return d;
}

// ==================== 打印辅助 ====================
void IMUIICDriver::printAttitude(const AttitudeData &d)
{
    Serial.print(F("姿态角: roll="));
    Serial.print(d.roll, 2);
    Serial.print(F(" pitch="));
    Serial.print(d.pitch, 2);
    Serial.print(F(" yaw="));
    Serial.println(d.yaw, 2);
}

void IMUIICDriver::printQuaternion(const QuaternionData &d)
{
    Serial.print(F("四元数: q0="));
    Serial.print(d.q0, 4);
    Serial.print(F(" q1="));
    Serial.print(d.q1, 4);
    Serial.print(F(" q2="));
    Serial.print(d.q2, 4);
    Serial.print(F(" q3="));
    Serial.println(d.q3, 4);
}

void IMUIICDriver::printAccGyro(const AccGyroData &d)
{
    Serial.print(F("加速度(g): ax="));
    Serial.print(d.ax, 4);
    Serial.print(F(" ay="));
    Serial.print(d.ay, 4);
    Serial.print(F(" az="));
    Serial.println(d.az, 4);
    Serial.print(F("角速度(dps): gx="));
    Serial.print(d.gx, 2);
    Serial.print(F(" gy="));
    Serial.print(d.gy, 2);
    Serial.print(F(" gz="));
    Serial.println(d.gz, 2);
}

void IMUIICDriver::printMag(const MagData &d)
{
    Serial.print(F("磁力计: mx="));
    Serial.print(d.mx);
    Serial.print(F(" my="));
    Serial.print(d.my);
    Serial.print(F(" mz="));
    Serial.println(d.mz);
}

void IMUIICDriver::printBaro(const BaroData &d)
{
    Serial.print(F("气压计: pressure="));
    Serial.print(d.pressure_pa);
    Serial.print(F(" Pa altitude="));
    Serial.print(d.altitude_m, 2);
    Serial.print(F(" m temp="));
    Serial.print(d.temperature_c, 2);
    Serial.println(F(" C"));
}

void IMUIICDriver::printMagDict(const MagData &d)
{
    Serial.print(F("{'mx': "));
    Serial.print(d.mx);
    Serial.print(F(", 'my': "));
    Serial.print(d.my);
    Serial.print(F(", 'mz': "));
    Serial.print(d.mz);
    Serial.println(F("}"));
}

void IMUIICDriver::printBaroDict(const BaroData &d)
{
    Serial.print(F("{'pressure_pa': "));
    Serial.print(d.pressure_pa);
    Serial.print(F(", 'pressure_hpa': "));
    Serial.print(d.pressure_hpa, 2);
    Serial.print(F(", 'altitude_cm': "));
    Serial.print(d.altitude_cm);
    Serial.print(F(", 'altitude_m': "));
    Serial.print(d.altitude_m, 2);
    Serial.print(F(", 'temperature_centi': "));
    Serial.print(d.temperature_centi);
    Serial.print(F(", 'temperature_c': "));
    Serial.print(d.temperature_c, 2);
    Serial.println(F("}"));
}

void IMUIICDriver::printAll(const AllData &d)
{
    printAttitude(d.attitude);
    printQuaternion(d.quaternion);
    printAccGyro(d.acc_gyro);
    printMag(d.mag);
    printBaro(d.baro);
}

void IMUIICDriver::printSensorCalStatus(const SensorCalStatus &s)
{
    Serial.print(F("{'raw': "));
    Serial.print(s.raw);
    Serial.print(F(", 'gyro': "));
    Serial.print(s.gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(s.mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(s.baro ? F("True") : F("False"));
    Serial.print(F(", 'acc': "));
    Serial.print(s.acc ? F("True") : F("False"));
    Serial.println(F("}"));
}

void IMUIICDriver::printReportContent(const ReportContent &r)
{
    Serial.print(F("{'raw': "));
    Serial.print(r.raw);
    Serial.print(F(", 'attitude': "));
    Serial.print(r.attitude ? F("True") : F("False"));
    Serial.print(F(", 'quaternion': "));
    Serial.print(r.quaternion ? F("True") : F("False"));
    Serial.print(F(", 'acc_gyro': "));
    Serial.print(r.acc_gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(r.mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(r.baro ? F("True") : F("False"));
    Serial.print(F(", 'port': "));
    Serial.print(r.port ? F("True") : F("False"));
    Serial.print(F(", 'alarm': "));
    Serial.print(r.alarm ? F("True") : F("False"));
    Serial.println(F("}"));
}

void IMUIICDriver::printAllConfig(const AllConfig &c)
{
    Serial.println(F("{"));
    Serial.print(F("    'sensor_cal_status': {'raw': "));
    Serial.print(c.sensor_cal_status.raw);
    Serial.print(F(", 'gyro': "));
    Serial.print(c.sensor_cal_status.gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(c.sensor_cal_status.mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(c.sensor_cal_status.baro ? F("True") : F("False"));
    Serial.println(F("},"));

    Serial.print(F("    'acc_range': '"));
    Serial.print(c.acc_range);
    Serial.println(F("',"));

    Serial.print(F("    'acc_bandwidth': '"));
    Serial.print(c.acc_bandwidth);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_range': '"));
    Serial.print(c.gyro_range);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_bandwidth': '"));
    Serial.print(c.gyro_bandwidth);
    Serial.println(F("',"));

    Serial.print(F("    'baud_rate': "));
    Serial.println(c.baud_rate);

    Serial.print(F("    'report_content': {'raw': "));
    Serial.print(c.report_content.raw);
    Serial.print(F(", 'attitude': "));
    Serial.print(c.report_content.attitude ? F("True") : F("False"));
    Serial.print(F(", 'quaternion': "));
    Serial.print(c.report_content.quaternion ? F("True") : F("False"));
    Serial.print(F(", 'acc_gyro': "));
    Serial.print(c.report_content.acc_gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(c.report_content.mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(c.report_content.baro ? F("True") : F("False"));
    Serial.print(F(", 'port': "));
    Serial.print(c.report_content.port ? F("True") : F("False"));
    Serial.print(F(", 'alarm': "));
    Serial.print(c.report_content.alarm ? F("True") : F("False"));
    Serial.println(F("},"));

    Serial.print(F("    'return_rate': '"));
    Serial.print(c.return_rate);
    Serial.println(F("',"));

    Serial.print(F("    'algorithm': '"));
    Serial.print(c.algorithm);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_auto_calibration': "));
    Serial.println(c.gyro_auto_calibration ? F("True") : F("False"));

    Serial.print(F("    'baro_auto_calibration': "));
    Serial.println(c.baro_auto_calibration ? F("True") : F("False"));

    Serial.println(F("}"));
}

void IMUIICDriver::printAllConfigDict(void)
{
    AllConfig c = readAllConfig();
    printAllConfig(c);
}

// ==================== 缓存读取 ====================
CommConfig IMUIICDriver::getCachedCommConfig() const
{
    CommConfig cfg;
    cfg.baud_rate = _baud_rate_cache;
    strncpy(cfg.return_rate, _return_rate_cache, sizeof(cfg.return_rate));
    cfg.return_rate[sizeof(cfg.return_rate) - 1] = '\0';
    return cfg;
}

uint32_t IMUIICDriver::getCachedBaudRate() const
{
    return _baud_rate_cache;
}

void IMUIICDriver::getCachedReturnRate(char *out, size_t len) const
{
    strncpy(out, _return_rate_cache, len);
    out[len - 1] = '\0';
}

// ==================== 接口 ====================
extern IMUIICDriver g_imu;

void IIC_Init(void)
{
    g_imu.begin();
}

void setDeviceType(const char *value)
{
    g_imu.setDeviceType(value);
}

const char *getDeviceType(void)
{
    return g_imu.getDeviceType();
}

bool supportsMag(void)
{
    return g_imu.supportsMag();
}

bool supportsBaro(void)
{
    return g_imu.supportsBaro();
}

bool setAccRange(const char *value)
{
    return g_imu.setAccRange(value);
}

bool setAccBandwidth(const char *value)
{
    return g_imu.setAccBandwidth(value);
}

bool setGyroRange(const char *value)
{
    return g_imu.setGyroRange(value);
}

bool setGyroBandwidth(const char *value)
{
    return g_imu.setGyroBandwidth(value);
}

CommConfig setCommConfig(const char *baudRate, const char *returnRate, bool autoAdjust)
{
    return g_imu.setCommConfig(baudRate, returnRate, autoAdjust, false);
}

bool setDefaultReportContentCurrent(void)
{
    return g_imu.setDefaultReportContent(false);
}

bool setAutoReport(bool enabled)
{
    return g_imu.setAutoReport(enabled, false);
}

bool setAlgorithm(const char *value)
{
    return g_imu.setAlgorithm(value, false);
}

bool setGyroAutoCalibration(bool enabled)
{
    return g_imu.setGyroAutoCalibration(enabled, false);
}

bool setBaroAutoCalibration(bool enabled)
{
    return g_imu.setBaroAutoCalibration(enabled, false);
}

bool startGyroCalibration(void)
{
    return g_imu.startGyroCalibration(false);
}

bool startMagCalibration(void)
{
    return g_imu.startMagCalibration(false);
}

bool startBaroZeroCalibration(void)
{
    return g_imu.startBaroZeroCalibration(false);
}

bool saveConfig(void)
{
    return g_imu.saveConfig(false);
}

SensorCalStatus readSensorCalStatus(void)
{
    return g_imu.readSensorCalStatus();
}

AttitudeData readAttitudeData(void)
{
    return g_imu.readAttitude();
}

QuaternionData readQuaternionData(void)
{
    return g_imu.readQuaternion();
}

AccGyroData readAccGyroData(float acc_fsr, float gyro_fsr)
{
    (void)acc_fsr;
    (void)gyro_fsr;
    return g_imu.readAccGyro();
}

MagData readMagData(void)
{
    return g_imu.readMag();
}

BaroData readBaroData(void)
{
    return g_imu.readBaro();
}

AllData readAllData(float acc_fsr, float gyro_fsr)
{
    (void)acc_fsr;
    (void)gyro_fsr;
    return g_imu.readAll();
}

AllConfig readAllConfig(void)
{
    return g_imu.readAllConfig();
}

void printAttitude(const AttitudeData *d)
{
    g_imu.printAttitude(*d);
}

void printQuaternion(const QuaternionData *d)
{
    g_imu.printQuaternion(*d);
}

void printAccGyro(const AccGyroData *d)
{
    g_imu.printAccGyro(*d);
}

void printMag(const MagData *d)
{
    g_imu.printMag(*d);
}

void printBaro(const BaroData *d)
{
    g_imu.printBaro(*d);
}

void printAll(const AllData *d)
{
    g_imu.printAll(*d);
}

void printSensorCalStatus(const SensorCalStatus *s)
{
    g_imu.printSensorCalStatus(*s);
}

void printReportContent(const ReportContent *r)
{
    g_imu.printReportContent(*r);
}

void printAllConfigStruct(const AllConfig *c)
{
    g_imu.printAllConfig(*c);
}

void printAllConfigDict(void)
{
    g_imu.printAllConfigDict();
}

void printAllConfig(void)
{
    printAllConfigDict();
}

// ==================== 静态解码 ====================
ReportContent IMUIICDriver::decodeReportFlags(uint8_t flags)
{
    ReportContent r;
    r.raw = flags;
    r.attitude   = (flags & FLAG_ATTITUDE)   != 0;
    r.quaternion = (flags & FLAG_QUATERNION) != 0;
    r.acc_gyro   = (flags & FLAG_ACC_GYRO)   != 0;
    r.mag        = (flags & FLAG_MAG)        != 0;
    r.baro       = (flags & FLAG_BARO)       != 0;
    r.port       = (flags & FLAG_PORT)       != 0;
    r.alarm      = (flags & FLAG_ALARM)      != 0;
    return r;
}
