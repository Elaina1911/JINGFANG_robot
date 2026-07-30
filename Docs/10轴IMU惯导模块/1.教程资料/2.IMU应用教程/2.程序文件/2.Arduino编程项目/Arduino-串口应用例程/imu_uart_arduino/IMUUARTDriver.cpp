/*
 * IMUUARTDriver.cpp - 10轴IMU模块 UART 驱动库实现
 */

#include "IMUUARTDriver.h"
#include <stdlib.h>
#include <string.h>

// ---------- 字符串映射表 ----------
const char* IMUUARTDriver::ACC_RANGE_MAP[][2] = {
    {"2G", "0"}, {"4G", "1"}, {"8G", "2"}, {"16G", "3"}
};
const char* IMUUARTDriver::GYRO_RANGE_MAP[][2] = {
    {"256dps", "0"}, {"512dps", "1"}, {"1024dps", "2"}, {"2048dps", "3"}
};
const char* IMUUARTDriver::ACC_BW_MAP[][2] = {
    {"23.9Hz", "0"}, {"32.6Hz", "1"}, {"48.3Hz", "2"}, {"119.9Hz", "3"}
};
const char* IMUUARTDriver::GYRO_BW_MAP[][2] = {
    {"23.9Hz", "0"}, {"32.6Hz", "1"}, {"48.3Hz", "2"}, {"119.9Hz", "3"}
};
const char* IMUUARTDriver::BAUD_MAP[][2] = {
    {"921600", "0"}, {"460800", "1"}, {"256000", "2"}, {"230400", "3"},
    {"115200", "4"}, {"57600", "5"}, {"38400", "6"}, {"19200", "7"},
    {"9600", "8"}, {"4800", "9"}, {"2400", "10"}
};
const char* IMUUARTDriver::RETURN_RATE_MAP[][2] = {
    {"250Hz", "0"}, {"200Hz", "1"}, {"125Hz", "2"}, {"100Hz", "3"},
    {"50Hz", "4"}, {"20Hz", "5"}, {"10Hz", "6"}, {"5Hz", "7"},
    {"2Hz", "8"}, {"1Hz", "9"}
};
const char* IMUUARTDriver::ALG_MAP[][2] = {
    {"6axis", "0"}, {"9axis", "1"}
};
const char* IMUUARTDriver::REPORT_FLAGS_BY_DEVICE[][2] = {
    {"6axis", "7"}, {"9axis", "15"}, {"10axis", "31"}
};
const char* IMUUARTDriver::REPORT_FLAG_MAP[][2] = {
    {"attitude", "1"}, {"quaternion", "2"}, {"acc_gyro", "4"},
    {"mag", "8"}, {"baro", "16"}, {"port", "32"}, {"alarm", "64"}
};

// ---------- 构造与初始化 ----------
IMUUARTDriver::IMUUARTDriver() {
    _uart = &Serial1;
    _uart_id = 1;
    _rx_pin = 17;
    _tx_pin = 16;
    _baudrate = 115200;
    _device_type_flags = 0x1F;  // 10axis
    _acc_code = 0x01;           // 4G
    _gyro_code = 0x02;          // 1024dps
    _auto_report_enabled = true;

    memset(_rx_buffer, 0, sizeof(_rx_buffer));
    _rx_buffer_len = 0;

    _config_session_depth = 0;
    _config_session_restore_report = false;

    memset(&_cache, 0, sizeof(_cache));
    memset(_cache_valid, 0, sizeof(_cache_valid));
    memset(_latest_valid, 0, sizeof(_latest_valid));

    _cache.q0 = 1.0f;
}

void IMUUARTDriver::begin(
    uint32_t baudrate,
    int rx_pin,
    int tx_pin,
    const char* device_type,
    const char* acc_range,
    const char* gyro_range
) {
    _baudrate = baudrate;
    _rx_pin = rx_pin;
    _tx_pin = tx_pin;

    char dt[10];
    if (_normalizeDeviceType(device_type, dt, sizeof(dt))) {
        setDeviceType(dt);
    }

    uint8_t acc_code, gyro_code;
    if (_optionCode(acc_range, acc_code, ACC_RANGE_MAP, 4)) _acc_code = acc_code;
    if (_optionCode(gyro_range, gyro_code, GYRO_RANGE_MAP, 4)) _gyro_code = gyro_code;

#if defined(ESP32)
    _uart->begin(baudrate, SERIAL_8N1, rx_pin, tx_pin);
#else
    _uart->begin(baudrate);
#endif

    delay(100);
    clearRxBuffer();
}

// ---------- 工具函数 ----------
uint8_t IMUUARTDriver::_checksum(const uint8_t *data, uint8_t len) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < len; i++) sum += data[i];
    return sum & 0xFF;
}

int16_t IMUUARTDriver::_le16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int32_t IMUUARTDriver::_le32(const uint8_t *p) {
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

float IMUUARTDriver::_angle(int16_t raw) {
    return raw * 180.0f / 32768.0f;
}

float IMUUARTDriver::_quat(int16_t raw) {
    return raw / 32768.0f;
}

uint16_t IMUUARTDriver::_accLsbPerG(uint8_t code) {
    switch (code & 0x03) {
        case 0: return 16384;
        case 1: return 8192;
        case 2: return 4096;
        default: return 2048;
    }
}

uint16_t IMUUARTDriver::_gyroLsbPerDps(uint8_t code) {
    switch (code & 0x03) {
        case 0: return 128;
        case 1: return 64;
        case 2: return 32;
        default: return 16;
    }
}

void IMUUARTDriver::_normalizeKey(const char* src, char* dst, size_t len) {
    size_t i = 0, j = 0;
    while (src[i] && j + 1 < len) {
        char c = src[i++];
        if (c >= 'A' && c <= 'Z') c = c - 'A' + 'a';
        if (c == '_' || c == '-') continue;
        dst[j++] = c;
    }
    dst[j] = '\0';
}

bool IMUUARTDriver::_normalizeDeviceType(const char* value, char* out, size_t len) {
    char key[16];
    _normalizeKey(value, key, sizeof(key));
    if (strcmp(key, "6") == 0 || strcmp(key, "6axis") == 0) {
        strncpy(out, "6axis", len);
        return true;
    }
    if (strcmp(key, "9") == 0 || strcmp(key, "9axis") == 0) {
        strncpy(out, "9axis", len);
        return true;
    }
    if (strcmp(key, "10") == 0 || strcmp(key, "10axis") == 0) {
        strncpy(out, "10axis", len);
        return true;
    }
    return false;
}

bool IMUUARTDriver::_optionCode(const char* value, uint8_t &code, const char* mapping[][2], uint8_t mapping_len) {
    char key[16];
    _normalizeKey(value, key, sizeof(key));
    for (uint8_t i = 0; i < mapping_len; i++) {
        char mk[16];
        _normalizeKey(mapping[i][0], mk, sizeof(mk));
        if (strcmp(key, mk) == 0) {
            code = (uint8_t)atoi(mapping[i][1]);
            return true;
        }
    }
    // 尝试直接解析数字
    int v = atoi(value);
    for (uint8_t i = 0; i < mapping_len; i++) {
        if (atoi(mapping[i][1]) == v) {
            code = (uint8_t)v;
            return true;
        }
    }
    return false;
}

// ---------- 设备类型与能力 ----------
bool IMUUARTDriver::supportsMag() {
    return _device_type_flags == 0x0F || _device_type_flags == 0x1F;
}

bool IMUUARTDriver::supportsBaro() {
    return _device_type_flags == 0x1F;
}

const char* IMUUARTDriver::getDeviceType() {
    if (_device_type_flags == 0x07) return "6axis";
    if (_device_type_flags == 0x0F) return "9axis";
    return "10axis";
}

bool IMUUARTDriver::setDeviceType(const char* device_type) {
    char dt[10];
    if (!_normalizeDeviceType(device_type, dt, sizeof(dt))) return false;
    if (strcmp(dt, "6axis") == 0) _device_type_flags = 0x07;
    else if (strcmp(dt, "9axis") == 0) _device_type_flags = 0x0F;
    else _device_type_flags = 0x1F;
    return true;
}

uint8_t IMUUARTDriver::defaultReportFlags() {
    return _device_type_flags;
}

// ---------- 串口流与缓存管理 ----------
void IMUUARTDriver::_feedUart() {
    int n = _uart->available();
    if (n <= 0) return;
    if (n > UART_READ_CHUNK) n = UART_READ_CHUNK;

    while (n-- > 0) {
        if (_rx_buffer_len >= RX_BUFFER_LIMIT) {
            // 满了，丢弃最旧的一个字节
            memmove(_rx_buffer, _rx_buffer + 1, RX_BUFFER_LIMIT - 1);
            _rx_buffer_len = RX_BUFFER_LIMIT - 1;
        }
        int b = _uart->read();
        if (b >= 0) _rx_buffer[_rx_buffer_len++] = (uint8_t)b;
    }
}

void IMUUARTDriver::_dropBufferBytes(uint16_t count) {
    if (count == 0) return;
    if (count >= _rx_buffer_len) {
        _rx_buffer_len = 0;
        return;
    }
    memmove(_rx_buffer, _rx_buffer + count, _rx_buffer_len - count);
    _rx_buffer_len -= count;
}

void IMUUARTDriver::clearRxBuffer(uint16_t quiet_ms, uint32_t timeout_ms) {
    _rx_buffer_len = 0;
    while (_uart->available()) _uart->read();

    uint32_t start = millis();
    uint32_t last_rx = start;
    while (millis() - start < timeout_ms) {
        int n = _uart->available();
        if (n > 0) {
            while (n-- > 0) { _uart->read(); }
            last_rx = millis();
            continue;
        }
        if (millis() - last_rx >= quiet_ms) break;
        delay(1);
    }
}

bool IMUUARTDriver::_popFrameFromBuffer(uint8_t &frame_id, uint8_t *data, uint8_t &data_len, uint8_t expected_kind) {
    data_len = 0;
    while (_rx_buffer_len >= 2) {
        if (_rx_buffer_len > RX_BUFFER_LIMIT) {
            _dropBufferBytes(_rx_buffer_len - RX_BUFFER_LIMIT);
        }

        if (_rx_buffer[0] != REPORT_HEAD_1) {
            _dropBufferBytes(1);
            continue;
        }

        uint8_t second = _rx_buffer[1];
        uint8_t kind = 0;
        if (second == REPORT_HEAD_2) kind = 1;        // report
        else if (second == CONFIG_HEAD_2) kind = 2;   // config
        else {
            _dropBufferBytes(1);
            continue;
        }

        if (_rx_buffer_len < 4) return false;

        uint8_t d_len = _rx_buffer[3];
        uint16_t frame_len = 5 + d_len;
        if (frame_len > RX_BUFFER_LIMIT) {
            _dropBufferBytes(1);
            continue;
        }
        if (_rx_buffer_len < frame_len) {
            if (_rx_buffer_len >= RX_BUFFER_LIMIT) {
                _dropBufferBytes(1);
                continue;
            }
            return false;
        }

        uint8_t raw[RX_BUFFER_LIMIT];
        memcpy(raw, _rx_buffer, frame_len);
        _dropBufferBytes(frame_len);

        if (_checksum(raw, frame_len - 1) != raw[frame_len - 1]) continue;
        if (expected_kind != 0 && kind != expected_kind) continue;

        frame_id = raw[2];
        data_len = d_len;
        if (data != NULL && d_len > 0) memcpy(data, raw + 4, d_len);
        return true;
    }
    return false;
}

bool IMUUARTDriver::_readFrame(uint8_t &frame_id, uint8_t *data, uint8_t &data_len,
                               uint8_t expected_kind, uint32_t timeout_ms) {
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        _feedUart();
        if (_popFrameFromBuffer(frame_id, data, data_len, expected_kind)) return true;
        delay(1);
    }
    return false;
}

// ---------- 配置帧 ----------
void IMUUARTDriver::_buildConfigFrame(uint8_t cmd, const uint8_t *data, uint8_t data_len, bool read, uint8_t *out, uint8_t &out_len) {
    uint8_t c = cmd & 0xFF;
    if (read) c |= 0x80;
    out_len = 0;
    out[out_len++] = CONFIG_HEAD_1;
    out[out_len++] = CONFIG_HEAD_2;
    out[out_len++] = c;
    out[out_len++] = read ? 0 : data_len;
    if (!read && data_len > 0) {
        memcpy(out + out_len, data, data_len);
        out_len += data_len;
    }
    out[out_len++] = _checksum(out, out_len);
}

// ---------- 配置会话 ----------
void IMUUARTDriver::_beginConfigSession() {
    if (_config_session_depth == 0) {
        _config_session_restore_report = _auto_report_enabled;
    }
    _config_session_depth++;
    if (_config_session_depth == 1 && _config_session_restore_report) {
        _setAutoReportRaw(false, false, 300);
        delay(20);
    }
    clearRxBuffer();
}

void IMUUARTDriver::_endConfigSession() {
    if (_config_session_depth == 0) return;
    _config_session_depth--;
    if (_config_session_depth != 0) return;
    clearRxBuffer();
    if (_config_session_restore_report) {
        _setAutoReportRaw(true, false, 300);
        delay(20);
        clearRxBuffer();
    }
    _config_session_restore_report = false;
}

bool IMUUARTDriver::_setAutoReportRaw(bool enabled, bool wait_response, uint32_t timeout_ms) {
    if (wait_response) clearRxBuffer();
    uint8_t v = enabled ? 0x01 : 0x00;
    uint8_t frame[32], flen;
    _buildConfigFrame(CMD_REPORTCTRL, &v, 1, false, frame, flen);
    _uart->write(frame, flen);
    _auto_report_enabled = enabled;
    if (!wait_response) return true;
    return _readConfigResponse(CMD_REPORTCTRL, NULL, flen, timeout_ms);
}

bool IMUUARTDriver::_readConfigResponse(uint8_t expected_id, uint8_t *data, uint8_t &data_len, uint32_t timeout_ms) {
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        uint8_t fid, d[RX_BUFFER_LIMIT], dl;
        if (_readFrame(fid, d, dl, 2, 20)) {
            if (fid == (expected_id & 0xFF)) {
                data_len = dl;
                if (data != NULL && dl > 0) memcpy(data, d, dl);
                return true;
            }
        }
    }
    return false;
}

// ---------- 高层配置写/读 ----------
bool IMUUARTDriver::writeConfig(uint8_t reg, uint8_t value, bool wait_response, uint32_t timeout_ms) {
    uint8_t frame[32], flen;
    _buildConfigFrame(reg, &value, 1, false, frame, flen);
    _uart->write(frame, flen);
    if (!wait_response) return true;
    return _readConfigResponse(reg, NULL, flen, timeout_ms);
}

bool IMUUARTDriver::readConfig(uint8_t reg, uint8_t &out, uint32_t timeout_ms) {
    uint8_t cmd = reg & 0xFF;
    bool own_session = (_config_session_depth == 0);
    if (own_session) _beginConfigSession();

    uint8_t frame[32], flen;
    _buildConfigFrame(cmd, NULL, 0, true, frame, flen);
    _uart->write(frame, flen);

    uint8_t data[8], dl;
    bool ok = _readConfigResponse(cmd | 0x80, data, dl, timeout_ms);
    if (ok && dl >= 1) out = data[0];

    if (own_session) _endConfigSession();
    return ok;
}

bool IMUUARTDriver::readConfigU8(uint8_t reg, uint8_t &out) {
    return readConfig(reg, out, 300);
}

// ---------- 配置设置/获取接口 ----------
bool IMUUARTDriver::setAccRange(const char* range_str) {
    uint8_t code;
    if (!_optionCode(range_str, code, ACC_RANGE_MAP, 4)) return false;
    _acc_code = code;
    return writeConfig(CMD_ACCFSR, code);
}

bool IMUUARTDriver::getAccRange(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_ACCFSR, value)) return false;
    _acc_code = value;
    switch (value) {
        case 0: snprintf(out, len, "2G"); break;
        case 1: snprintf(out, len, "4G"); break;
        case 2: snprintf(out, len, "8G"); break;
        case 3: snprintf(out, len, "16G"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setAccBandwidth(const char* bw_str) {
    uint8_t code;
    if (!_optionCode(bw_str, code, ACC_BW_MAP, 4)) return false;
    return writeConfig(CMD_ACCBW, code);
}

bool IMUUARTDriver::getAccBandwidth(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_ACCBW, value)) return false;
    switch (value) {
        case 0: snprintf(out, len, "23.9Hz"); break;
        case 1: snprintf(out, len, "32.6Hz"); break;
        case 2: snprintf(out, len, "48.3Hz"); break;
        case 3: snprintf(out, len, "119.9Hz"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setGyroRange(const char* range_str) {
    uint8_t code;
    if (!_optionCode(range_str, code, GYRO_RANGE_MAP, 4)) return false;
    _gyro_code = code;
    return writeConfig(CMD_GYROFSR, code);
}

bool IMUUARTDriver::getGyroRange(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_GYROFSR, value)) return false;
    _gyro_code = value;
    switch (value) {
        case 0: snprintf(out, len, "256dps"); break;
        case 1: snprintf(out, len, "512dps"); break;
        case 2: snprintf(out, len, "1024dps"); break;
        case 3: snprintf(out, len, "2048dps"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setGyroBandwidth(const char* bw_str) {
    uint8_t code;
    if (!_optionCode(bw_str, code, GYRO_BW_MAP, 4)) return false;
    return writeConfig(CMD_GYROBW, code);
}

bool IMUUARTDriver::getGyroBandwidth(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_GYROBW, value)) return false;
    switch (value) {
        case 0: snprintf(out, len, "23.9Hz"); break;
        case 1: snprintf(out, len, "32.6Hz"); break;
        case 2: snprintf(out, len, "48.3Hz"); break;
        case 3: snprintf(out, len, "119.9Hz"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setReturnRate(const char* rate_str) {
    uint8_t code;
    if (!_optionCode(rate_str, code, RETURN_RATE_MAP, 10)) return false;
    return writeConfig(CMD_RETURNRATE, code);
}

bool IMUUARTDriver::getReturnRate(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_RETURNRATE, value)) return false;
    switch (value) {
        case 0: snprintf(out, len, "250Hz"); break;
        case 1: snprintf(out, len, "200Hz"); break;
        case 2: snprintf(out, len, "125Hz"); break;
        case 3: snprintf(out, len, "100Hz"); break;
        case 4: snprintf(out, len, "50Hz"); break;
        case 5: snprintf(out, len, "20Hz"); break;
        case 6: snprintf(out, len, "10Hz"); break;
        case 7: snprintf(out, len, "5Hz"); break;
        case 8: snprintf(out, len, "2Hz"); break;
        case 9: snprintf(out, len, "1Hz"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setBaudRate(uint32_t baud) {
    char bstr[16];
    snprintf(bstr, sizeof(bstr), "%lu", (unsigned long)baud);
    uint8_t code;
    if (!_optionCode(bstr, code, BAUD_MAP, 11)) return false;
    return writeConfig(CMD_BAUD, code);
}

bool IMUUARTDriver::getBaudRate(uint32_t &baud) {
    uint8_t value;
    if (!readConfigU8(CMD_BAUD, value)) return false;
    switch (value) {
        case 0: baud = 921600; break;
        case 1: baud = 460800; break;
        case 2: baud = 256000; break;
        case 3: baud = 230400; break;
        case 4: baud = 115200; break;
        case 5: baud = 57600; break;
        case 6: baud = 38400; break;
        case 7: baud = 19200; break;
        case 8: baud = 9600; break;
        case 9: baud = 4800; break;
        case 10: baud = 2400; break;
        default: baud = 0; break;
    }
    return true;
}

bool IMUUARTDriver::setReportFlags(uint8_t flags) {
    return writeConfig(CMD_RETURNSET, flags & 0xFF);
}

bool IMUUARTDriver::getReportFlags(uint8_t &flags) {
    return readConfigU8(CMD_RETURNSET, flags);
}

bool IMUUARTDriver::setAutoReport(bool enabled, bool wait_response, uint32_t timeout_ms) {
    return _setAutoReportRaw(enabled, wait_response, timeout_ms);
}

bool IMUUARTDriver::setAlgorithm(const char* alg_str) {
    uint8_t code;
    if (!_optionCode(alg_str, code, ALG_MAP, 2)) return false;
    return writeConfig(CMD_ALG, code);
}

bool IMUUARTDriver::getAlgorithm(char* out, size_t len) {
    uint8_t value;
    if (!readConfigU8(CMD_ALG, value)) return false;
    switch (value) {
        case 0: snprintf(out, len, "6axis"); break;
        case 1: snprintf(out, len, "9axis"); break;
        default: snprintf(out, len, "未知"); break;
    }
    return true;
}

bool IMUUARTDriver::setGyroAutoCalibration(bool enabled) {
    return writeConfig(CMD_GAUCAL, enabled ? 0x01 : 0x00);
}

bool IMUUARTDriver::getGyroAutoCalibration(bool &enabled) {
    uint8_t value;
    if (!readConfigU8(CMD_GAUCAL, value)) return false;
    enabled = (value == 0x01);
    return true;
}

bool IMUUARTDriver::setBaroAutoCalibration(bool enabled) {
    return writeConfig(CMD_BAUCAL, enabled ? 0x01 : 0x00);
}

bool IMUUARTDriver::getBaroAutoCalibration(bool &enabled) {
    uint8_t value;
    if (!readConfigU8(CMD_BAUCAL, value)) return false;
    enabled = (value == 0x01);
    return true;
}

bool IMUUARTDriver::saveConfig() {
    return writeConfig(CMD_SAVE, 0x00, true, 1000);
}

bool IMUUARTDriver::restoreDefaultConfig() {
    return writeConfig(CMD_RESET, 0x00, true, 1000);
}

bool IMUUARTDriver::startGyroCalibration() {
    return writeConfig(CMD_SENCAL, 0x00, true, 1200);
}

bool IMUUARTDriver::startMagCalibration() {
    return writeConfig(CMD_SENCAL, 0x01, true, 1200);
}

bool IMUUARTDriver::startBaroZeroCalibration() {
    return writeConfig(CMD_SENCAL, 0x02, true, 1200);
}

bool IMUUARTDriver::readSensorCalStatus(uint8_t &raw, bool &cal_baro, bool &cal_mag, bool &cal_gyro, bool &cal_acc) {
    uint8_t value;
    if (!readConfigU8(CMD_SENSTA, value)) return false;
    raw = value;
    cal_baro = (value & 0x01) != 0;
    cal_mag  = (value & 0x02) != 0;
    cal_gyro = (value & 0x04) != 0;
    cal_acc  = (value & 0x08) != 0;
    return true;
}

bool IMUUARTDriver::configureDefaults(bool do_save) {
    setAccRange("4G");
    setAccBandwidth("48.3Hz");
    setGyroRange("1024dps");
    setGyroBandwidth("32.6Hz");
    setReturnRate("100Hz");
    setReportFlags(defaultReportFlags());
    setAutoReport(true);
    if (do_save) saveConfig();
    return true;
}

bool IMUUARTDriver::readAllConfig(String &out) {
    _beginConfigSession();
    uint8_t raw, flags = 0;
    bool cb, cm, cg, ca;
    char buf[16];
    uint32_t baud;

    out = "";
    out += "sensor_cal_status: ";
    if (readSensorCalStatus(raw, cb, cm, cg, ca)) {
        out += "raw=0x" + String(raw, HEX) + ", baro=" + (cb ? "1" : "0") +
               ", mag=" + (cm ? "1" : "0") + ", gyro=" + (cg ? "1" : "0") +
               ", acc=" + (ca ? "1" : "0") + "\n";
    } else {
        out += "读取失败\n";
    }
    out += "acc_range: " + String(getAccRange(buf, sizeof(buf)) ? buf : "?") + "\n";
    out += "acc_bandwidth: " + String(getAccBandwidth(buf, sizeof(buf)) ? buf : "?") + "\n";
    out += "gyro_range: " + String(getGyroRange(buf, sizeof(buf)) ? buf : "?") + "\n";
    out += "gyro_bandwidth: " + String(getGyroBandwidth(buf, sizeof(buf)) ? buf : "?") + "\n";
    out += "baud_rate: " + String(getBaudRate(baud) ? String(baud) : "?") + "\n";
    if (getReportFlags(flags)) {
        out += "report_content: raw=" + String(flags) + "\n";
    } else {
        out += "report_content: raw=?\n";
    }
    out += "return_rate: " + String(getReturnRate(buf, sizeof(buf)) ? buf : "?") + "\n";
    out += "algorithm: " + String(getAlgorithm(buf, sizeof(buf)) ? buf : "?") + "\n";
    bool en;
    out += "gyro_auto_calibration: " + String(getGyroAutoCalibration(en) ? (en ? "on" : "off") : "?") + "\n";
    out += "baro_auto_calibration: " + String(getBaroAutoCalibration(en) ? (en ? "on" : "off") : "?") + "\n";

    _endConfigSession();
    return true;
}

// ---------- 上报帧解析 ----------
bool IMUUARTDriver::parseReport(uint8_t frame_id, const uint8_t *data, uint8_t data_len) {
    if (frame_id == FRAME_ATTITUDE && data_len == 6) {
        int16_t roll_raw = _le16(data + 0);
        int16_t pitch_raw = _le16(data + 2);
        int16_t yaw_raw = _le16(data + 4);
        _cache.roll = _angle(roll_raw);
        _cache.pitch = _angle(pitch_raw);
        _cache.yaw = _angle(yaw_raw);
        _cache_valid[FRAME_ATTITUDE] = true;
        return true;
    }
    if (frame_id == FRAME_QUATERNION && data_len == 8) {
        int16_t q0 = _le16(data + 0);
        int16_t q1 = _le16(data + 2);
        int16_t q2 = _le16(data + 4);
        int16_t q3 = _le16(data + 6);
        _cache.q0 = _quat(q0);
        _cache.q1 = _quat(q1);
        _cache.q2 = _quat(q2);
        _cache.q3 = _quat(q3);
        _cache_valid[FRAME_QUATERNION] = true;
        return true;
    }
    if (frame_id == FRAME_ACC_GYRO && data_len == 14) {
        int16_t ax = _le16(data + 0);
        int16_t ay = _le16(data + 2);
        int16_t az = _le16(data + 4);
        int16_t gx = _le16(data + 6);
        int16_t gy = _le16(data + 8);
        int16_t gz = _le16(data + 10);
        int16_t temp = _le16(data + 12);
        float acc_lsb = (float)_accLsbPerG(_acc_code);
        float gyro_lsb = (float)_gyroLsbPerDps(_gyro_code);
        _cache.ax = ax / acc_lsb;
        _cache.ay = ay / acc_lsb;
        _cache.az = az / acc_lsb;
        _cache.gx = gx / gyro_lsb;
        _cache.gy = gy / gyro_lsb;
        _cache.gz = gz / gyro_lsb;
        _cache.gyro_temperature_c = temp / 256.0f;
        _cache_valid[FRAME_ACC_GYRO] = true;
        return true;
    }
    if (frame_id == FRAME_MAG && data_len == 6) {
        _cache.mx = _le16(data + 0);
        _cache.my = _le16(data + 2);
        _cache.mz = _le16(data + 4);
        _cache_valid[FRAME_MAG] = true;
        return true;
    }
    if (frame_id == FRAME_BARO && data_len == 10) {
        int32_t pressure_pa = _le32(data + 0);
        int32_t altitude_cm = _le32(data + 4);
        int16_t temperature = _le16(data + 8);
        _cache.pressure_pa = pressure_pa;
        _cache.pressure_hpa = pressure_pa / 100.0f;
        _cache.altitude_cm = altitude_cm;
        _cache.altitude_m = altitude_cm / 100.0f;
        _cache.baro_temperature_c = temperature / 100.0f;
        _cache_valid[FRAME_BARO] = true;
        return true;
    }
    return false;
}

bool IMUUARTDriver::readReport(uint8_t &frame_id, uint8_t *data, uint8_t &data_len, uint32_t timeout_ms) {
    uint8_t d[RX_BUFFER_LIMIT];
    uint8_t dl;
    if (!_readFrame(frame_id, d, dl, 1, timeout_ms)) return false;
    data_len = dl;
    if (data != NULL && dl > 0) memcpy(data, d, dl);
    return parseReport(frame_id, d, dl);
}

bool IMUUARTDriver::waitForReportTypes(const char** types, uint8_t count, uint32_t timeout_ms) {
    uint32_t start = millis();
    while (millis() - start < timeout_ms) {
        uint8_t fid, d[RX_BUFFER_LIMIT], dl;
        if (_readFrame(fid, d, dl, 1, 50)) {
            parseReport(fid, d, dl);
        }
        bool all = true;
        for (uint8_t i = 0; i < count; i++) {
            if (strcmp(types[i], "attitude") == 0 && !_cache_valid[FRAME_ATTITUDE]) all = false;
            else if (strcmp(types[i], "quaternion") == 0 && !_cache_valid[FRAME_QUATERNION]) all = false;
            else if (strcmp(types[i], "acc_gyro") == 0 && !_cache_valid[FRAME_ACC_GYRO]) all = false;
            else if (strcmp(types[i], "mag") == 0 && !_cache_valid[FRAME_MAG]) all = false;
            else if (strcmp(types[i], "baro") == 0 && !_cache_valid[FRAME_BARO]) all = false;
        }
        if (all) return true;
    }
    return false;
}

// ---------- 缓存读取接口 ----------
void IMUUARTDriver::_processRxFrames() {
    _feedUart();
    uint8_t fid, d[RX_BUFFER_LIMIT], dl;
    while (_popFrameFromBuffer(fid, d, dl, 0)) {
        parseReport(fid, d, dl);
    }
}

bool IMUUARTDriver::readAttitude(float &roll, float &pitch, float &yaw) {
    _processRxFrames();
    if (!_cache_valid[FRAME_ATTITUDE]) return false;
    roll = _cache.roll;
    pitch = _cache.pitch;
    yaw = _cache.yaw;
    return true;
}

bool IMUUARTDriver::readQuaternion(float &q0, float &q1, float &q2, float &q3) {
    _processRxFrames();
    if (!_cache_valid[FRAME_QUATERNION]) return false;
    q0 = _cache.q0; q1 = _cache.q1; q2 = _cache.q2; q3 = _cache.q3;
    return true;
}

bool IMUUARTDriver::readAccGyro(float &ax, float &ay, float &az,
                                float &gx, float &gy, float &gz,
                                float &gyro_temperature_c) {
    _processRxFrames();
    if (!_cache_valid[FRAME_ACC_GYRO]) return false;
    ax = _cache.ax; ay = _cache.ay; az = _cache.az;
    gx = _cache.gx; gy = _cache.gy; gz = _cache.gz;
    gyro_temperature_c = _cache.gyro_temperature_c;
    return true;
}

bool IMUUARTDriver::readMag(int16_t &mx, int16_t &my, int16_t &mz) {
    if (!supportsMag()) return false;
    _processRxFrames();
    if (!_cache_valid[FRAME_MAG]) return false;
    mx = _cache.mx; my = _cache.my; mz = _cache.mz;
    return true;
}

bool IMUUARTDriver::readBaro(int32_t &pressure_pa, float &pressure_hpa,
                             int32_t &altitude_cm, float &altitude_m,
                             float &baro_temperature_c) {
    if (!supportsBaro()) return false;
    _processRxFrames();
    if (!_cache_valid[FRAME_BARO]) return false;
    pressure_pa = _cache.pressure_pa;
    pressure_hpa = _cache.pressure_hpa;
    altitude_cm = _cache.altitude_cm;
    altitude_m = _cache.altitude_m;
    baro_temperature_c = _cache.baro_temperature_c;
    return true;
}

bool IMUUARTDriver::readAll(float &roll, float &pitch, float &yaw,
                            float &q0, float &q1, float &q2, float &q3,
                            float &ax, float &ay, float &az,
                            float &gx, float &gy, float &gz, float &gyro_temperature_c,
                            int16_t &mx, int16_t &my, int16_t &mz,
                            float &pressure_hpa, float &altitude_m, float &baro_temperature_c) {
    _processRxFrames();
    if (!_cache_valid[FRAME_ATTITUDE]) return false;
    roll = _cache.roll; pitch = _cache.pitch; yaw = _cache.yaw;
    q0 = _cache.q0; q1 = _cache.q1; q2 = _cache.q2; q3 = _cache.q3;
    ax = _cache.ax; ay = _cache.ay; az = _cache.az;
    gx = _cache.gx; gy = _cache.gy; gz = _cache.gz;
    gyro_temperature_c = _cache.gyro_temperature_c;
    if (supportsMag() && _cache_valid[FRAME_MAG]) {
        mx = _cache.mx; my = _cache.my; mz = _cache.mz;
    } else {
        mx = my = mz = 0;
    }
    if (supportsBaro() && _cache_valid[FRAME_BARO]) {
        pressure_hpa = _cache.pressure_hpa;
        altitude_m = _cache.altitude_m;
        baro_temperature_c = _cache.baro_temperature_c;
    } else {
        pressure_hpa = altitude_m = baro_temperature_c = 0;
    }
    return true;
}

// ==================== 全局包装函数 ====================

// ---------- 全局配置函数 ----------
void setDeviceType(const char* device_type) {
    g_imu.setDeviceType(device_type);
}

const char* getDeviceType() {
    return g_imu.getDeviceType();
}

bool supportsMag() {
    return g_imu.supportsMag();
}

bool supportsBaro() {
    return g_imu.supportsBaro();
}

void setAccRange(const char* range) {
    g_imu.setAccRange(range);
}

void setAccBandwidth(const char* bw) {
    g_imu.setAccBandwidth(bw);
}

void setGyroRange(const char* range) {
    g_imu.setGyroRange(range);
}

void setGyroBandwidth(const char* bw) {
    g_imu.setGyroBandwidth(bw);
}

void setCommConfig(const char* baud, const char* rate, bool auto_adjust) {
    (void)auto_adjust;
    g_imu.setBaudRate((uint32_t)atol(baud));
    g_imu.setReturnRate(rate);
}

void setDefaultReportContentCurrent() {
    g_imu.setReportFlags(g_imu.defaultReportFlags());
}

void setAutoReport(bool enabled) {
    g_imu.setAutoReport(enabled);
}

void setAlgorithm(const char* alg) {
    g_imu.setAlgorithm(alg);
}

void setGyroAutoCalibration(bool enabled) {
    g_imu.setGyroAutoCalibration(enabled);
}

void setBaroAutoCalibration(bool enabled) {
    g_imu.setBaroAutoCalibration(enabled);
}

void startGyroCalibration() {
    g_imu.startGyroCalibration();
}

void startMagCalibration() {
    g_imu.startMagCalibration();
}

void startBaroZeroCalibration() {
    g_imu.startBaroZeroCalibration();
}

void saveConfig() {
    g_imu.saveConfig();
}

// ---------- 读取接口 ----------
SensorCalStatus readSensorCalStatus() {
    SensorCalStatus s = {0};
    uint8_t raw;
    bool calBaro, calMag, calGyro, calAcc;
    if (g_imu.readSensorCalStatus(raw, calBaro, calMag, calGyro, calAcc)) {
        s.raw = raw;
        s.gyro = calGyro;
        s.mag = calMag;
        s.baro = calBaro;
        s.acc = calAcc;
    }
    return s;
}

AttitudeData readAttitudeData() {
    AttitudeData d = {0.0f, 0.0f, 0.0f};
    g_imu.readAttitude(d.roll, d.pitch, d.yaw);
    return d;
}

QuaternionData readQuaternionData() {
    QuaternionData d = {0.0f, 0.0f, 0.0f, 0.0f};
    g_imu.readQuaternion(d.q0, d.q1, d.q2, d.q3);
    return d;
}

AccGyroData readAccGyroData(float acc_fsr, float gyro_fsr) {
    (void)acc_fsr;
    (void)gyro_fsr;
    AccGyroData d = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float gyroTemp;
    g_imu.readAccGyro(d.ax, d.ay, d.az, d.gx, d.gy, d.gz, gyroTemp);
    return d;
}

MagData readMagData() {
    MagData d = {0, 0, 0};
    g_imu.readMag(d.mx, d.my, d.mz);
    return d;
}

BaroData readBaroData() {
    BaroData d = {0, 0.0f, 0, 0.0f, 0, 0.0f};
    g_imu.readBaro(d.pressure_pa, d.pressure_hpa, d.altitude_cm, d.altitude_m, d.temperature_c);
    d.temperature_centi = (int16_t)(d.temperature_c * 100.0f);
    return d;
}

// ---------- 打印辅助函数 ----------
void printAttitude(const AttitudeData *d)
{
    Serial.print(F("姿态角: roll="));
    Serial.print(d->roll, 2);
    Serial.print(F(" pitch="));
    Serial.print(d->pitch, 2);
    Serial.print(F(" yaw="));
    Serial.println(d->yaw, 2);
}

void printQuaternion(const QuaternionData *d)
{
    Serial.print(F("四元数: q0="));
    Serial.print(d->q0, 4);
    Serial.print(F(" q1="));
    Serial.print(d->q1, 4);
    Serial.print(F(" q2="));
    Serial.print(d->q2, 4);
    Serial.print(F(" q3="));
    Serial.println(d->q3, 4);
}

void printAccGyro(const AccGyroData *d)
{
    Serial.print(F("加速度(g): ax="));
    Serial.print(d->ax, 4);
    Serial.print(F(" ay="));
    Serial.print(d->ay, 4);
    Serial.print(F(" az="));
    Serial.println(d->az, 4);
    Serial.print(F("角速度(dps): gx="));
    Serial.print(d->gx, 2);
    Serial.print(F(" gy="));
    Serial.print(d->gy, 2);
    Serial.print(F(" gz="));
    Serial.println(d->gz, 2);
}

void printMag(const MagData *d)
{
    Serial.print(F("磁力计: mx="));
    Serial.print(d->mx);
    Serial.print(F(" my="));
    Serial.print(d->my);
    Serial.print(F(" mz="));
    Serial.println(d->mz);
}

void printBaro(const BaroData *d)
{
    Serial.print(F("气压计: pressure="));
    Serial.print(d->pressure_pa);
    Serial.print(F(" Pa altitude="));
    Serial.print(d->altitude_m, 2);
    Serial.print(F(" m temp="));
    Serial.print(d->temperature_c, 2);
    Serial.println(F(" C"));
}

void printSensorCalStatus(const SensorCalStatus *s)
{
    Serial.print(F("{'raw': "));
    Serial.print(s->raw);
    Serial.print(F(", 'gyro': "));
    Serial.print(s->gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(s->mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(s->baro ? F("True") : F("False"));
    Serial.print(F(", 'acc': "));
    Serial.print(s->acc ? F("True") : F("False"));
    Serial.println(F("}"));
}

void printAllConfigDict(void)
{
    char accRange[8] = {0};
    char accBw[12] = {0};
    char gyroRange[12] = {0};
    char gyroBw[12] = {0};
    char returnRate[12] = {0};
    char algorithm[8] = {0};
    uint32_t baudRate = 0;
    uint8_t reportFlags = 0;
    bool gyroAutoCal = false;
    bool baroAutoCal = false;

    g_imu.getAccRange(accRange, sizeof(accRange));
    g_imu.getAccBandwidth(accBw, sizeof(accBw));
    g_imu.getGyroRange(gyroRange, sizeof(gyroRange));
    g_imu.getGyroBandwidth(gyroBw, sizeof(gyroBw));
    g_imu.getBaudRate(baudRate);
    g_imu.getReportFlags(reportFlags);
    g_imu.getReturnRate(returnRate, sizeof(returnRate));
    g_imu.getAlgorithm(algorithm, sizeof(algorithm));
    g_imu.getGyroAutoCalibration(gyroAutoCal);
    g_imu.getBaroAutoCalibration(baroAutoCal);

    SensorCalStatus cal = readSensorCalStatus();

    Serial.println(F("{"));
    Serial.print(F("    'sensor_cal_status': {'raw': "));
    Serial.print(cal.raw);
    Serial.print(F(", 'gyro': "));
    Serial.print(cal.gyro ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print(cal.mag ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print(cal.baro ? F("True") : F("False"));
    Serial.println(F("},"));

    Serial.print(F("    'acc_range': '"));
    Serial.print(accRange);
    Serial.println(F("',"));

    Serial.print(F("    'acc_bandwidth': '"));
    Serial.print(accBw);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_range': '"));
    Serial.print(gyroRange);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_bandwidth': '"));
    Serial.print(gyroBw);
    Serial.println(F("',"));

    Serial.print(F("    'baud_rate': "));
    Serial.println(baudRate);

    Serial.print(F("    'report_content': {'raw': "));
    Serial.print(reportFlags);
    Serial.print(F(", 'attitude': "));
    Serial.print((reportFlags & 0x01) ? F("True") : F("False"));
    Serial.print(F(", 'quaternion': "));
    Serial.print((reportFlags & 0x02) ? F("True") : F("False"));
    Serial.print(F(", 'acc_gyro': "));
    Serial.print((reportFlags & 0x04) ? F("True") : F("False"));
    Serial.print(F(", 'mag': "));
    Serial.print((reportFlags & 0x08) ? F("True") : F("False"));
    Serial.print(F(", 'baro': "));
    Serial.print((reportFlags & 0x10) ? F("True") : F("False"));
    Serial.print(F(", 'port': "));
    Serial.print((reportFlags & 0x20) ? F("True") : F("False"));
    Serial.print(F(", 'alarm': "));
    Serial.print((reportFlags & 0x40) ? F("True") : F("False"));
    Serial.println(F("},"));

    Serial.print(F("    'return_rate': '"));
    Serial.print(returnRate);
    Serial.println(F("',"));

    Serial.print(F("    'algorithm': '"));
    Serial.print(algorithm);
    Serial.println(F("',"));

    Serial.print(F("    'gyro_auto_calibration': "));
    Serial.println(gyroAutoCal ? F("True") : F("False"));

    Serial.print(F("    'baro_auto_calibration': "));
    Serial.println(baroAutoCal ? F("True") : F("False"));

    Serial.println(F("}"));
}
