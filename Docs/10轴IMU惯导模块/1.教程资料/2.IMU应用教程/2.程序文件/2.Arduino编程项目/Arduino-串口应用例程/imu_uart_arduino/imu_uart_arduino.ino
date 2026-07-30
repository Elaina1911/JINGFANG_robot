/*
 * imu_uart_arduino.ino - 10轴IMU模块 UART 示例程序
 * 演示如何通过 UART 接口读取传感器数据并配置模块。
 */

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include "IMUUARTDriver.h"

// 接线：IMU TX 接 GPIO17(RX)，IMU RX 接 GPIO16(TX)，GND 共地。
// 设备规格可选："6axis"、"9axis"、"10axis"。
IMUUARTDriver g_imu;

// 将 printf 重定向到 Serial
static int arduino_printf(const char *format, ...)
{
    char buf[256];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    if (len > 0) {
        Serial.print(buf);
    }
    return len;
}
#define printf arduino_printf


void setup()
{
    Serial.begin(115200);
    delay(500);

    // 1. 初始化 UART 串口
    g_imu.begin(
        115200,          // 波特率
        17,              // RX 引脚
        16,              // TX 引脚
        "10axis",        // 设备规格，可选："6axis"、"9axis"、"10axis"
        "4G",            // 加速度计量程
        "1024dps"        // 陀螺仪量程
    );
    printf("----------------------------------------\r\n");
    printf("-- 设备规格 --\r\n");
    printf("%s\r\n", getDeviceType());



    printf("\n-- 设置传感器配置 --\r\n");
    // 2. 设置传感器量程和带宽。
    // 加速度量程可选："2G"、"4G"、"8G"、"16G"，也可用数值码 0x00..0x03。
    setAccRange("4G");
    // 加速度带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    setAccBandwidth("48.3Hz");
    // 陀螺仪量程可选："256dps"、"512dps"、"1024dps"、"2048dps"。
    setGyroRange("1024dps");
    // 陀螺仪带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    setGyroBandwidth("32.6Hz");

    // 3. 设置模块串口波特率和回传速率。
    // 波特率可选：921600、460800、256000、230400、115200、57600、38400、19200、9600、4800、2400。
    // 回传速率可选："250Hz"、"200Hz"、"125Hz"、"100Hz"、"50Hz"、"20Hz"、"10Hz"、"5Hz"、"2Hz"、"1Hz"。
    setCommConfig("115200", "100Hz", true);

    // 4. 设置自动上报内容。
    // True 表示上报，False 表示不上报。
    setDefaultReportContentCurrent();
    setAutoReport(true);
    delay(100);


    // 5. 设置算法和自动校准。
    // 算法可选："6axis"、"9axis"。
    setAlgorithm("9axis");
    // setGyroAutoCalibration(true);
    // setBaroAutoCalibration(true);

    // 6. 手动校准示例。按实际场景选择调用。
    // startGyroCalibration();
    // startMagCalibration();
    // startBaroZeroCalibration();
    SensorCalStatus cal = readSensorCalStatus();
    delay(1000);

    // 7. 保存配置。保存后，串口波特率需重新上电才生效。
    // 不需要掉电保存时，可以不调用 saveConfig()。

    saveConfig();
    printf("设置完成\r\n");


    // 8. 读取当前常用配置。
    printf("\r\n--- 读取传感器配置 ---\r\n");
    delay(2000);
    printf("当前配置: ");
    printAllConfigDict();
    delay(1000);
    printf("校准状态: ");
    printSensorCalStatus(&cal);
    delay(1000);

    // 9. 循环读取数据。
    printf("\r\n--- 读取实时数据 ---\r\n");
}

void loop()
{
    // 姿态角
    AttitudeData attitude = readAttitudeData();
    printAttitude(&attitude);
    delay(100);

    // 四元数
    QuaternionData quaternion = readQuaternionData();
    printQuaternion(&quaternion);
    delay(100);

    // 加速度/角速度
    AccGyroData acc_gyro = readAccGyroData(4.0f, 1024.0f);
    printAccGyro(&acc_gyro);
    delay(100);

    // 磁力计
    if (supportsMag()) {
        MagData mag = readMagData();
        printMag(&mag);
        delay(100);
    }

    // 气压计
    if (supportsBaro()) {
        BaroData baro = readBaroData();
        printBaro(&baro);
        delay(100);
    }

    printf("----------------------------------------\r\n");
    delay(500);
}
