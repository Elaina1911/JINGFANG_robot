/*
 * IMUUARTDriver.h - 10轴IMU模块 UART 驱动库
 * 适用于 Arduino 平台，通过 Serial 进行 UART 通信。
 */

#ifndef IMU_UART_DRIVER_H
#define IMU_UART_DRIVER_H

#include <Arduino.h>

/*
 * 数据结构
 */
struct AttitudeData {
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
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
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

class IMUUARTDriver {
public:
    // ---------- 协议常量 ----------
    static const uint8_t REPORT_HEAD_1 = 0x55;
    static const uint8_t REPORT_HEAD_2 = 0x55;
    static const uint8_t CONFIG_HEAD_1 = 0x55;
    static const uint8_t CONFIG_HEAD_2 = 0xAF;
    static const uint16_t RX_BUFFER_LIMIT = 512;
    static const uint8_t UART_READ_CHUNK = 64;

    static const uint8_t FRAME_ATTITUDE   = 0x01;
    static const uint8_t FRAME_QUATERNION = 0x02;
    static const uint8_t FRAME_ACC_GYRO  = 0x03;
    static const uint8_t FRAME_MAG       = 0x04;
    static const uint8_t FRAME_BARO      = 0x05;

    static const uint8_t CMD_SAVE        = 0x00;
    static const uint8_t CMD_SENCAL      = 0x01;
    static const uint8_t CMD_SENSTA      = 0x02;
    static const uint8_t CMD_GYROFSR     = 0x03;
    static const uint8_t CMD_ACCFSR      = 0x04;
    static const uint8_t CMD_GYROBW      = 0x05;
    static const uint8_t CMD_ACCBW       = 0x06;
    static const uint8_t CMD_BAUD        = 0x07;
    static const uint8_t CMD_RETURNSET   = 0x08;
    static const uint8_t CMD_RETURNSET2  = 0x09;
    static const uint8_t CMD_RETURNRATE  = 0x0A;
    static const uint8_t CMD_ALG         = 0x0B;
    static const uint8_t CMD_ASM         = 0x0C;
    static const uint8_t CMD_GAUCAL      = 0x0D;
    static const uint8_t CMD_BAUCAL      = 0x0E;
    static const uint8_t CMD_REPORTCTRL  = 0x0F;
    static const uint8_t CMD_RESET       = 0x7F;

    // 加速度量程与 LSB 映射
    static const uint8_t ACC_RANGE_2G  = 0x00;
    static const uint8_t ACC_RANGE_4G  = 0x01;
    static const uint8_t ACC_RANGE_8G  = 0x02;
    static const uint8_t ACC_RANGE_16G = 0x03;

    // 陀螺仪量程与 LSB 映射
    static const uint8_t GYRO_RANGE_256DPS  = 0x00;
    static const uint8_t GYRO_RANGE_512DPS  = 0x01;
    static const uint8_t GYRO_RANGE_1024DPS = 0x02;
    static const uint8_t GYRO_RANGE_2048DPS = 0x03;

    // ---------- 构造与初始化 ----------
    IMUUARTDriver();
    void begin(
        uint32_t baudrate = 115200,
        int rx_pin = 17,
        int tx_pin = 16,
        const char* device_type = "10axis",
        const char* acc_range = "4G",
        const char* gyro_range = "1024dps"
    );

    // ---------- 运动数据读取接口（缓存） ----------
    bool readAttitude(float &roll, float &pitch, float &yaw);
    bool readQuaternion(float &q0, float &q1, float &q2, float &q3);
    bool readAccGyro(float &ax, float &ay, float &az,
                     float &gx, float &gy, float &gz,
                     float &gyro_temperature_c);
    bool readMag(int16_t &mx, int16_t &my, int16_t &mz);
    bool readBaro(int32_t &pressure_pa, float &pressure_hpa,
                  int32_t &altitude_cm, float &altitude_m,
                  float &baro_temperature_c);
    bool readAll(float &roll, float &pitch, float &yaw,
                 float &q0, float &q1, float &q2, float &q3,
                 float &ax, float &ay, float &az,
                 float &gx, float &gy, float &gz, float &gyro_temperature_c,
                 int16_t &mx, int16_t &my, int16_t &mz,
                 float &pressure_hpa, float &altitude_m, float &baro_temperature_c);

    // ---------- 配置项读写接口 ----------
    bool readConfigU8(uint8_t reg, uint8_t &out);
    bool writeConfig(uint8_t reg, uint8_t value, bool wait_response = true, uint32_t timeout_ms = 300);
    bool readConfig(uint8_t reg, uint8_t &out, uint32_t timeout_ms = 300);

    bool setAccRange(const char* range_str);
    bool getAccRange(char* out, size_t len);
    bool setAccBandwidth(const char* bw_str);
    bool getAccBandwidth(char* out, size_t len);
    bool setGyroRange(const char* range_str);
    bool getGyroRange(char* out, size_t len);
    bool setGyroBandwidth(const char* bw_str);
    bool getGyroBandwidth(char* out, size_t len);
    bool setReturnRate(const char* rate_str);
    bool getReturnRate(char* out, size_t len);
    bool setBaudRate(uint32_t baud);
    bool getBaudRate(uint32_t &baud);
    bool setReportFlags(uint8_t flags);
    bool getReportFlags(uint8_t &flags);
    bool setAutoReport(bool enabled, bool wait_response = true, uint32_t timeout_ms = 300);
    bool setAlgorithm(const char* alg_str);
    bool getAlgorithm(char* out, size_t len);
    bool setGyroAutoCalibration(bool enabled);
    bool getGyroAutoCalibration(bool &enabled);
    bool setBaroAutoCalibration(bool enabled);
    bool getBaroAutoCalibration(bool &enabled);

    bool saveConfig();
    bool restoreDefaultConfig();
    bool startGyroCalibration();
    bool startMagCalibration();
    bool startBaroZeroCalibration();
    bool readSensorCalStatus(uint8_t &raw, bool &cal_baro, bool &cal_mag, bool &cal_gyro, bool &cal_acc);

    bool configureDefaults(bool do_save = false);
    bool readAllConfig(String &out);

    // ---------- 帧级别读取 ----------
    bool readReport(uint8_t &frame_id, uint8_t *data, uint8_t &data_len, uint32_t timeout_ms = 1000);
    bool parseReport(uint8_t frame_id, const uint8_t *data, uint8_t data_len);
    bool waitForReportTypes(const char** types, uint8_t count, uint32_t timeout_ms = 2000);

    // 设备类型与能力
    bool supportsMag();
    bool supportsBaro();
    const char* getDeviceType();
    bool setDeviceType(const char* device_type);
    uint8_t defaultReportFlags();

private:
    HardwareSerial* _uart;
    uint8_t _uart_id;
    int _rx_pin;
    int _tx_pin;
    uint32_t _baudrate;
    uint8_t _device_type_flags;  // 0x07=6axis, 0x0F=9axis, 0x1F=10axis
    uint8_t _acc_code;
    uint8_t _gyro_code;
    bool _auto_report_enabled;

    uint8_t _rx_buffer[RX_BUFFER_LIMIT];
    uint16_t _rx_buffer_len;

    // 配置会话状态
    uint8_t _config_session_depth;
    bool _config_session_restore_report;

    // 缓存数据
    struct {
        float roll, pitch, yaw;
        float q0, q1, q2, q3;
        float ax, ay, az;
        float gx, gy, gz;
        float gyro_temperature_c;
        int16_t mx, my, mz;
        int32_t pressure_pa;
        int32_t altitude_cm;
        float pressure_hpa;
        float altitude_m;
        float baro_temperature_c;
    } _cache;
    bool _cache_valid[0x06];  // 按 frame_id 索引 1..5
    bool _latest_valid[0x06];

    // 私有协议与工具函数
    static uint8_t _checksum(const uint8_t *data, uint8_t len);
    static int16_t _le16(const uint8_t *p);
    static int32_t _le32(const uint8_t *p);
    static float _angle(int16_t raw);
    static float _quat(int16_t raw);
    static uint16_t _accLsbPerG(uint8_t code);
    static uint16_t _gyroLsbPerDps(uint8_t code);

    static void _normalizeKey(const char* src, char* dst, size_t len);
    static bool _normalizeDeviceType(const char* value, char* out, size_t len);
    static bool _optionCode(const char* value, uint8_t &code, const char* mapping[][2], uint8_t mapping_len);

    void _feedUart();
    void _dropBufferBytes(uint16_t count);
    void clearRxBuffer(uint16_t quiet_ms = 5, uint32_t timeout_ms = 80);
    bool _popFrameFromBuffer(uint8_t &frame_id, uint8_t *data, uint8_t &data_len,
                             uint8_t expected_kind = 0);
    bool _readFrame(uint8_t &frame_id, uint8_t *data, uint8_t &data_len,
                    uint8_t expected_kind, uint32_t timeout_ms = 1000);
    void _buildConfigFrame(uint8_t cmd, const uint8_t *data, uint8_t data_len,
                           bool read, uint8_t *out, uint8_t &out_len);
    bool _setAutoReportRaw(bool enabled, bool wait_response = true, uint32_t timeout_ms = 300);
    bool _readConfigResponse(uint8_t expected_id, uint8_t *data, uint8_t &data_len, uint32_t timeout_ms = 300);
    void _beginConfigSession();
    void _endConfigSession();
    void _processRxFrames();

    // 字符串映射表
    static const char* ACC_RANGE_MAP[][2];
    static const char* GYRO_RANGE_MAP[][2];
    static const char* ACC_BW_MAP[][2];
    static const char* GYRO_BW_MAP[][2];
    static const char* BAUD_MAP[][2];
    static const char* RETURN_RATE_MAP[][2];
    static const char* ALG_MAP[][2];
    static const char* REPORT_FLAGS_BY_DEVICE[][2];
    static const char* REPORT_FLAG_MAP[][2];
};

// 全局驱动实例，在 .ino 中定义
extern IMUUARTDriver g_imu;

// ---------- 全局配置函数 ----------
void setDeviceType(const char* device_type);
const char* getDeviceType();
bool supportsMag();
bool supportsBaro();
void setAccRange(const char* range);
void setAccBandwidth(const char* bw);
void setGyroRange(const char* range);
void setGyroBandwidth(const char* bw);
void setCommConfig(const char* baud, const char* rate, bool auto_adjust);
void setDefaultReportContentCurrent();
void setAutoReport(bool enabled);
void setAlgorithm(const char* alg);
void setGyroAutoCalibration(bool enabled);
void setBaroAutoCalibration(bool enabled);
void startGyroCalibration();
void startMagCalibration();
void startBaroZeroCalibration();
void saveConfig();

// ---------- 读取接口 ----------
SensorCalStatus readSensorCalStatus();
AttitudeData readAttitudeData();
QuaternionData readQuaternionData();
AccGyroData readAccGyroData(float acc_fsr, float gyro_fsr);
MagData readMagData();
BaroData readBaroData();

// ---------- 打印辅助函数 ----------
void printAttitude(const AttitudeData *d);
void printQuaternion(const QuaternionData *d);
void printAccGyro(const AccGyroData *d);
void printMag(const MagData *d);
void printBaro(const BaroData *d);
void printSensorCalStatus(const SensorCalStatus *s);
void printAllConfigDict(void);

#endif
