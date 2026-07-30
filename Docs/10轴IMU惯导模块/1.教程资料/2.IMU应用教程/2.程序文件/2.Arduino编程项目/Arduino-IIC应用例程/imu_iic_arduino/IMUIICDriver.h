/*
 * IMUIICDriver.h - 10轴IMU模块 I2C 驱动库
 * 适用于 Arduino 平台，通过 Wire 库进行 I2C 通信。
 */

#ifndef IMU_IIC_DRIVER_H
#define IMU_IIC_DRIVER_H

#include <Arduino.h>
#include <Wire.h>

// 全局量程变量
extern float _acc_fsr;
extern float _gyro_fsr;

// ==================== 数据返回结构体 ====================
struct AttitudeData {
    char raw_hex[24];   // "XX XX XX XX XX XX"
    float roll;
    float pitch;
    float yaw;
};

struct QuaternionData {
    float q0;
    float q1;
    float q2;
    float q3;
};

struct AccGyroData {
    char raw_hex[48];
    int16_t ax_lsb;
    int16_t ay_lsb;
    int16_t az_lsb;
    int16_t gx_lsb;
    int16_t gy_lsb;
    int16_t gz_lsb;
    int16_t gyro_temperature_raw;
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
    float gyro_temperature_c;
};

struct MagData {
    int16_t mx;
    int16_t my;
    int16_t mz;
};

struct BaroData {
    int32_t pressure_pa;
    float pressure_hpa;
    int32_t altitude_cm;
    float altitude_m;
    int16_t temperature_centi;
    float temperature_c;
};

struct SensorCalStatus {
    uint8_t raw;
    bool gyro;
    bool mag;
    bool baro;
    bool acc;
};

struct ReportContent {
    uint8_t raw;
    bool attitude;
    bool quaternion;
    bool acc_gyro;
    bool mag;
    bool baro;
    bool port;
    bool alarm;
};

struct AllConfig {
    SensorCalStatus sensor_cal_status;
    char acc_range[8];
    char acc_bandwidth[12];
    char gyro_range[12];
    char gyro_bandwidth[12];
    uint32_t baud_rate;
    ReportContent report_content;
    char return_rate[12];
    char algorithm[8];
    bool gyro_auto_calibration;
    bool baro_auto_calibration;
};

struct AllData {
    AttitudeData attitude;
    QuaternionData quaternion;
    AccGyroData acc_gyro;
    MagData mag;
    BaroData baro;
};

struct CommConfig {
    uint32_t baud_rate;
    char return_rate[12];
};

// ==================== C++ 类 ====================
class IMUIICDriver {
public:
    IMUIICDriver(uint8_t address = 0x50, uint32_t i2cFreq = 100000,
                 int sdaPin = 17, int sclPin = 16,
                 float accFsr = 4.0f, float gyroFsr = 1024.0f,
                 uint32_t baudRate = 115200);

    void begin(uint8_t address = 0x50, uint32_t i2cFreq = 100000,
               int sdaPin = 17, int sclPin = 16,
               float accFsr = 4.0f, float gyroFsr = 1024.0f,
               uint32_t baudRate = 115200);

    // 设备类型
    bool setDeviceType(const char *deviceType);
    const char* getDeviceType() const;
    bool supportsMag() const;
    bool supportsBaro() const;

    // 底层 I2C
    bool readRegister(uint8_t reg, uint8_t *out, uint8_t len);
    bool writeRegister(uint8_t reg, const uint8_t *data, uint8_t len);
    bool readConfigRegister(uint8_t reg, uint8_t *out, uint8_t len);
    bool readConfigU8(uint8_t reg, uint8_t &out);
    bool writeConfigRegister(uint8_t reg, const uint8_t *data, uint8_t len, bool verify = false, uint16_t verifyDelayMs = 10);
    bool writeConfigU8(uint8_t reg, uint8_t value, bool verify = false, uint16_t verifyDelayMs = 10);

    // 配置写入
    bool saveConfig(bool verify = false);
    bool restoreDefaultConfig(bool verify = false);
    bool resetConfig(bool verify = false);
    bool startGyroCalibration(bool verify = false);
    bool startMagCalibration(bool verify = false);
    bool startBaroZeroCalibration(bool verify = false);

    bool setAccRange(const char *range, bool verify = false);
    bool setAccRange(uint8_t code, bool verify = false);
    bool setAccBandwidth(const char *bw, bool verify = false);
    bool setAccBandwidth(uint8_t code, bool verify = false);
    bool setGyroRange(const char *range, bool verify = false);
    bool setGyroRange(uint8_t code, bool verify = false);
    bool setGyroBandwidth(const char *bw, bool verify = false);
    bool setGyroBandwidth(uint8_t code, bool verify = false);
    bool setBaudRate(const char *rate, bool verify = false);
    bool setBaudRate(uint32_t rate, bool verify = false);
    bool setReturnRate(const char *rate, bool verify = false);
    bool setReturnRate(uint8_t code, bool verify = false);
    CommConfig setCommConfig(const char *baudRate, const char *returnRate, bool autoAdjust = true, bool verify = false);
    CommConfig setCommConfig(uint32_t baudRate, const char *returnRate, bool autoAdjust = true, bool verify = false);
    bool setReportFlags(uint8_t flags, bool verify = false);
    bool setReportFlags2(uint8_t flags, bool verify = false);
    bool setReportContent(bool attitude, bool quaternion, bool acc_gyro, bool mag, bool baro, bool port = false, bool alarm = false, bool verify = false);
    bool setAutoReport(bool enabled, bool verify = false);
    bool setAlgorithm(const char *alg, bool verify = false);
    bool setAlgorithm(uint8_t code, bool verify = false);
    bool setGyroAutoCalibration(bool enabled, bool verify = false);
    bool setBaroAutoCalibration(bool enabled, bool verify = false);

    bool setDefaultReportContent(bool verify = false);

    // 配置读取
    SensorCalStatus readSensorCalStatus();
    bool getAccRange(char *out, size_t len);
    bool getAccRange(uint8_t &code);
    bool getAccBandwidth(char *out, size_t len);
    bool getAccBandwidth(uint8_t &code);
    bool getGyroRange(char *out, size_t len);
    bool getGyroRange(uint8_t &code);
    bool getGyroBandwidth(char *out, size_t len);
    bool getGyroBandwidth(uint8_t &code);
    bool getBaudRate(uint32_t &rate);
    bool getBaudRate(uint8_t &code);
    bool getReturnRate(char *out, size_t len);
    bool getReturnRate(uint8_t &code);
    ReportContent getReportContent();
    bool getReportFlags(uint8_t &flags);
    bool getReportFlags2(uint8_t &flags);
    bool getAutoReport(bool &enabled);
    bool getAlgorithm(char *out, size_t len);
    bool getAlgorithm(uint8_t &code);
    bool getGyroAutoCalibration(bool &enabled);
    bool getBaroAutoCalibration(bool &enabled);

    AllConfig readAllConfig();
    bool readConfigAllRaw(uint8_t *out, uint8_t len = 36);

    // 数据读取
    AttitudeData readAttitude();
    QuaternionData readQuaternion();
    AccGyroData readAccGyro();
    MagData readMag();
    BaroData readBaro();
    AllData readAll();

    // 打印辅助
    void printAttitude(const AttitudeData &d);
    void printQuaternion(const QuaternionData &d);
    void printAccGyro(const AccGyroData &d);
    void printMag(const MagData &d);
    void printBaro(const BaroData &d);
    void printMagDict(const MagData &d);
    void printBaroDict(const BaroData &d);
    void printAll(const AllData &d);
    void printSensorCalStatus(const SensorCalStatus &s);
    void printReportContent(const ReportContent &r);
    void printAllConfig(const AllConfig &c);
    void printAllConfigDict(void);

    // 缓存读取
    CommConfig getCachedCommConfig() const;
    uint32_t getCachedBaudRate() const;
    void getCachedReturnRate(char *out, size_t len) const;

private:
    uint8_t _address;
    uint32_t _i2c_freq;
    int _sda_pin;
    int _scl_pin;
    uint32_t _baud_rate_cache;
    char _return_rate_cache[12];
    char _device_type[8];

    // 静态常量表
    static uint8_t configRegister(uint8_t reg);
    static float angleFromRaw(int16_t raw);
    static float quatFromRaw(int16_t raw);
    static int16_t le16(const uint8_t *p);
    static int32_t le32(const uint8_t *p);

    static bool accRangeToCode(const char *range, uint8_t &code);
    static void accCodeToRange(uint8_t code, char *out, size_t len);
    static float accCodeToFsr(uint8_t code);
    static bool gyroRangeToCode(const char *range, uint8_t &code);
    static void gyroCodeToRange(uint8_t code, char *out, size_t len);
    static float gyroCodeToFsr(uint8_t code);
    static bool accBwToCode(const char *bw, uint8_t &code);
    static void accBwCodeToString(uint8_t code, char *out, size_t len);
    static bool gyroBwToCode(const char *bw, uint8_t &code);
    static void gyroBwCodeToString(uint8_t code, char *out, size_t len);

    static uint32_t baudCodeToRate(uint8_t code);
    static uint8_t baudRateToCode(uint32_t rate);
    static void rateCodeToString(uint8_t code, char *out, size_t len);
    static uint8_t rateStringToCode(const char *str);

    static void autoAdjustComm(uint8_t &baudCode, uint8_t &rateCode);

    static ReportContent decodeReportFlags(uint8_t flags);
};

// 全局实例（在 .ino 中定义）
extern IMUIICDriver g_imu;

#ifdef __cplusplus
extern "C" {
#endif

// ==================== C 兼容接口 ====================
void IIC_Init(void);
void setDeviceType(const char *value);
const char *getDeviceType(void);
bool supportsMag(void);
bool supportsBaro(void);

bool setAccRange(const char *value);
bool setAccBandwidth(const char *value);
bool setGyroRange(const char *value);
bool setGyroBandwidth(const char *value);
CommConfig setCommConfig(const char *baudRate, const char *returnRate, bool autoAdjust);
bool setDefaultReportContentCurrent(void);
bool setAutoReport(bool enabled);
bool setAlgorithm(const char *value);
bool setGyroAutoCalibration(bool enabled);
bool setBaroAutoCalibration(bool enabled);
bool startGyroCalibration(void);
bool startMagCalibration(void);
bool startBaroZeroCalibration(void);
bool saveConfig(void);

SensorCalStatus readSensorCalStatus(void);
AttitudeData  readAttitudeData(void);
QuaternionData readQuaternionData(void);
AccGyroData   readAccGyroData(float acc_fsr, float gyro_fsr);
MagData       readMagData(void);
BaroData      readBaroData(void);
AllData       readAllData(float acc_fsr, float gyro_fsr);
AllConfig     readAllConfig(void);

void printAttitude(const AttitudeData *d);
void printQuaternion(const QuaternionData *d);
void printAccGyro(const AccGyroData *d);
void printMag(const MagData *d);
void printBaro(const BaroData *d);
void printAll(const AllData *d);
void printSensorCalStatus(const SensorCalStatus *s);
void printReportContent(const ReportContent *r);
void printAllConfigStruct(const AllConfig *c);
void printAllConfigDict(void);
void printAllConfig(void);

#ifdef __cplusplus
}
#endif

#endif
