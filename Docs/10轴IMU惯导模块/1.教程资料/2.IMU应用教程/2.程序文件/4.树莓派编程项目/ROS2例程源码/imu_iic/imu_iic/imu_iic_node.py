#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
ROS 2 I2C IMU driver and publisher.

ROS 2 I2C IMU 驱动与发布节点。

The module configures the sensor, acquires IMU samples, publishes sensor_msgs/Imu,
本模块负责配置传感器、采集 IMU 数据、发布 sensor_msgs/Imu，
and optionally broadcasts the matching TF transform.
并可选广播对应的 TF 变换。
"""
from __future__ import print_function

import math
import struct
import time
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
import tf2_ros
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu


_ROS2_TF_BROADCASTER = tf2_ros.TransformBroadcaster

try:
    STRING_TYPES = (basestring,)
except NameError:
    STRING_TYPES = (str,)

try:
    import smbus2
except ImportError:
    import smbus as smbus2


_ROS2_NODE = None


class _CompatDuration(object):
    """
    提供 ROS 1 风格接口的 ROS 2 时长适配器。
    ROS 2 duration adapter exposing the ROS 1 style interface.
    """
    def __init__(self, seconds):
        """
        处理 init 操作。
        Handle the init operation.
        
        Args:
                seconds: Input value for seconds. (seconds 的输入值。)
        """
        self._seconds = float(seconds)

    def to_sec(self):
        """
        转换sec。
        Convert sec.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._seconds


class _CompatTime(object):
    """
    提供 ROS 1 风格接口的 ROS 2 时间适配器。
    ROS 2 time adapter exposing the ROS 1 style interface.
    """
    def __init__(self, nanoseconds=0):
        """
        处理 init 操作。
        Handle the init operation.
        
        Args:
                nanoseconds: Input value for nanoseconds. (nanoseconds 的输入值。)
        """
        self._time = RclpyTime(nanoseconds=int(nanoseconds))

    @classmethod
    def now(cls):
        """
        处理 now 操作。
        Handle the now operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return cls(_ROS2_NODE.get_clock().now().nanoseconds)

    def to_msg(self):
        """
        转换msg。
        Convert msg.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._time.to_msg()

    def __sub__(self, other):
        """
        处理 sub 操作。
        Handle the sub operation.
        
        Args:
                other: Input value for other. (other 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return _CompatDuration((self._time - other._time).nanoseconds / 1000000000.0)

    def __eq__(self, other):
        """
        处理 eq 操作。
        Handle the eq operation.
        
        Args:
                other: Input value for other. (other 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return isinstance(other, _CompatTime) and self._time.nanoseconds == other._time.nanoseconds


class _CompatPublisher(object):
    """
    供共享节点实现使用的发布器适配器。
    Publisher adapter used by the shared node implementation.
    """
    def __init__(self, publisher):
        """
        处理 init 操作。
        Handle the init operation.
        
        Args:
                publisher: Input value for publisher. (publisher 的输入值。)
        """
        self._publisher = publisher

    def publish(self, message):
        """
        处理 publish 操作。
        Handle the publish operation.
        
        Args:
                message: Input value for message. (message 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self._publisher.publish(message)


class _CompatTransformBroadcaster(object):
    """
    供共享节点实现使用的 TF 广播适配器。
    TF broadcaster adapter used by the shared node implementation.
    """
    def __init__(self):
        """
        处理 init 操作。
        Handle the init operation.
        """
        self._broadcaster = _ROS2_TF_BROADCASTER(_ROS2_NODE)

    def sendTransform(self, transform):
        """
        发送Transform。
        Send Transform.
        
        Args:
                transform: Input value for transform. (transform 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self._broadcaster.sendTransform(transform)


class _RospyCompat(object):
    """
    基于 ROS 2 API 的精简 ROS 1 风格接口层。
    Minimal ROS 1 style facade backed by ROS 2 APIs.
    """
    ROSInterruptException = KeyboardInterrupt
    Time = _CompatTime

    @staticmethod
    def init_node(name):
        """
        初始化node。
        Initialize node.
        
        Args:
                name: Input value for name. (name 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        global _ROS2_NODE
        rclpy.init()
        _ROS2_NODE = Node(name)

    @staticmethod
    def get_param(name, default):
        """
        读取param。
        Read param.
        
        Args:
                name: Input value for name. (name 的输入值。)
                default: Input value for default. (default 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        name = name[1:] if name.startswith("~") else name
        if not _ROS2_NODE.has_parameter(name):
            _ROS2_NODE.declare_parameter(name, default)
        return _ROS2_NODE.get_parameter(name).value

    @staticmethod
    def Publisher(topic, message_type, queue_size=10):
        """
        处理 Publisher 操作。
        Handle the Publisher operation.
        
        Args:
                topic: Input value for topic. (topic 的输入值。)
                message_type: Input value for message_type. (message_type 的输入值。)
                queue_size: Input value for queue_size. (queue_size 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return _CompatPublisher(_ROS2_NODE.create_publisher(message_type, topic, queue_size))

    @staticmethod
    def sleep(seconds):
        """
        处理 sleep 操作。
        Handle the sleep operation.
        
        Args:
                seconds: Input value for seconds. (seconds 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        time.sleep(float(seconds))

    @staticmethod
    def is_shutdown():
        """
        处理 is shutdown 操作。
        Handle the is shutdown operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return not rclpy.ok()

    @staticmethod
    def _format_log(message, args):
        """
        处理 format log 操作。
        Handle the format log operation.
        
        Args:
                message: Input value for message. (message 的输入值。)
                args: Input value for args. (args 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        text = message % args if args else message
        if _ROS2_NODE is None or not rclpy.ok():
            return text
        return text

    @classmethod
    def loginfo(cls, message, *args):
        """
        记录info。
        Write info.
        
        Args:
                message: Input value for message. (message 的输入值。)
                *args: Input value for *args. (*args 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        text = cls._format_log(message, args)
        if _ROS2_NODE is None or not rclpy.ok():
            print(text, file=sys.stderr)
            return
        _ROS2_NODE.get_logger().info(text)

    @classmethod
    def logwarn(cls, message, *args):
        """
        记录warn。
        Write warn.
        
        Args:
                message: Input value for message. (message 的输入值。)
                *args: Input value for *args. (*args 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        text = cls._format_log(message, args)
        if _ROS2_NODE is None or not rclpy.ok():
            print(text, file=sys.stderr)
            return
        _ROS2_NODE.get_logger().warning(text)

    @classmethod
    def logerr(cls, message, *args):
        """
        记录err。
        Write err.
        
        Args:
                message: Input value for message. (message 的输入值。)
                *args: Input value for *args. (*args 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        text = cls._format_log(message, args)
        if _ROS2_NODE is None or not rclpy.ok():
            print(text, file=sys.stderr)
            return
        _ROS2_NODE.get_logger().error(text)

    @staticmethod
    def shutdown_node():
        """
        处理 shutdown node 操作。
        Handle the shutdown node operation.
        """
        if _ROS2_NODE is not None:
            _ROS2_NODE.destroy_node()


rospy = _RospyCompat()
tf2_ros.TransformBroadcaster = _CompatTransformBroadcaster


class IMUIICHost:
    """
    I2C protocol host for IMU configuration and sensor reads.
    
    IMU I2C 协议主机，负责设备配置和传感器数据读取。
    """
    _REG_SAVE = 0x00
    _REG_SENCAL = 0x01
    _REG_SENSTA = 0x02
    _REG_GYROFSR = 0x03
    _REG_ACCFSR = 0x04
    _REG_GYROBW = 0x05
    _REG_ACCBW = 0x06
    _REG_BAUD = 0x07
    _REG_RETURNSET = 0x08
    _REG_RETURNSET2 = 0x09
    _REG_RETURNRATE = 0x0A
    _REG_ALG = 0x0B
    _REG_ASM = 0x0C
    _REG_GAUCAL = 0x0D
    _REG_BAUCAL = 0x0E
    _REG_REPORT_ENABLE = 0x0F
    _REG_CONFIG_ALL = 0x10
    _REG_RESET = 0x7F

    _IIC_CONFIG_BASE = 0x80
    _IIC_CONFIG_RESET = 0x91

    _REG_ATTITUDE = 0x01
    _REG_QUATERNION = 0x02
    _REG_ACC_GYRO = 0x03
    _REG_MAG = 0x04
    _REG_BARO = 0x05

    _LEN_ATTITUDE = 6
    _LEN_QUATERNION = 8
    _LEN_ACC_GYRO = 14
    _LEN_MAG = 6
    _LEN_BARO = 10

    _ACC_RANGE_MAP = {"2G": 0x00, "4G": 0x01, "8G": 0x02, "16G": 0x03}
    _ACC_RANGE_REVERSE = {value: key for key, value in _ACC_RANGE_MAP.items()}
    _ACC_FSR_VALUES = {0x00: 2.0, 0x01: 4.0, 0x02: 8.0, 0x03: 16.0}

    _GYRO_RANGE_MAP = {"256dps": 0x00, "512dps": 0x01, "1024dps": 0x02, "2048dps": 0x03}
    _GYRO_RANGE_REVERSE = {value: key for key, value in _GYRO_RANGE_MAP.items()}
    _GYRO_FSR_VALUES = {0x00: 256.0, 0x01: 512.0, 0x02: 1024.0, 0x03: 2048.0}

    _GYRO_BW_MAP = {
        "23.9Hz": 0x00,
        "32.6Hz": 0x01,
        "48.3Hz": 0x02,
        "119.9Hz": 0x03,
        "176Hz": 0x00,
        "92Hz": 0x01,
        "41Hz": 0x02,
        "20Hz": 0x03,
    }
    _GYRO_BW_REVERSE = {0x00: "23.9Hz", 0x01: "32.6Hz", 0x02: "48.3Hz", 0x03: "119.9Hz"}

    _ACC_BW_MAP = {
        "23.9Hz": 0x00,
        "32.6Hz": 0x01,
        "48.3Hz": 0x02,
        "119.9Hz": 0x03,
        "218Hz": 0x00,
        "99Hz": 0x01,
        "45Hz": 0x02,
        "22Hz": 0x03,
    }
    _ACC_BW_REVERSE = {0x00: "23.9Hz", 0x01: "32.6Hz", 0x02: "48.3Hz", 0x03: "119.9Hz"}

    _BAUD_OPTIONS = {
        "921600": 0x00,
        "460800": 0x01,
        "256000": 0x02,
        "230400": 0x03,
        "115200": 0x04,
        "57600": 0x05,
        "38400": 0x06,
        "19200": 0x07,
        "9600": 0x08,
        "4800": 0x09,
        "2400": 0x0A,
    }
    _BAUD_REVERSE = {value: key for key, value in _BAUD_OPTIONS.items()}

    _RETURN_RATE_OPTIONS = {
        "250Hz": 0x00,
        "200Hz": 0x01,
        "125Hz": 0x02,
        "100Hz": 0x03,
        "50Hz": 0x04,
        "20Hz": 0x05,
        "10Hz": 0x06,
        "5Hz": 0x07,
        "2Hz": 0x08,
        "1Hz": 0x09,
    }
    _RETURN_RATE_REVERSE = {value: key for key, value in _RETURN_RATE_OPTIONS.items()}

    _REPORT_FLAGS = {
        "attitude": 0x01,
        "quaternion": 0x02,
        "acc_gyro": 0x04,
        "mag": 0x08,
        "baro": 0x10,
        "port": 0x20,
        "alarm": 0x40,
    }

    _SENSOR_CAL_STATUS_FLAGS = {
        "baro": 0x01,
        "mag": 0x02,
        "gyro": 0x04,
        "acc": 0x08,
    }

    _DEFAULT_ACC_RANGE = "4G"
    _DEFAULT_ACC_BW = "48.3Hz"
    _DEFAULT_GYRO_RANGE = "1024dps"
    _DEFAULT_GYRO_BW = "32.6Hz"
    _DEFAULT_BAUD = "115200"
    _DEFAULT_RETURN_RATE = "100Hz"
    _DEFAULT_REPORT_ENABLE_FLAGS_BY_DEVICE = {
        "6axis": 0x07,
        "9axis": 0x0F,
        "10axis": 0x1F,
    }
    _DEFAULT_REPORT_ENABLE_FLAGS = _DEFAULT_REPORT_ENABLE_FLAGS_BY_DEVICE["10axis"]

    _CONFIG_REGISTERS = (
        _REG_SENSTA,
        _REG_ACCFSR,
        _REG_ACCBW,
        _REG_GYROFSR,
        _REG_GYROBW,
        _REG_BAUD,
        _REG_RETURNSET,
        _REG_RETURNRATE,
        _REG_ALG,
        _REG_GAUCAL,
        _REG_BAUCAL,
    )

    _ALG_OPTIONS = {"6axis": 0x00, "9axis": 0x01}
    _ALG_REVERSE = {value: key for key, value in _ALG_OPTIONS.items()}

    def __init__(self, bus_id=1, address=0x50, device_type="10axis", acc_fsr=4.0, gyro_fsr=1024.0, baud_rate=115200):
        """
        处理 init 操作。
        Handle the init operation.
        
        Args:
                bus_id: Input value for bus_id. (bus_id 的输入值。)
                address: Input value for address. (address 的输入值。)
                device_type: Input value for device_type. (device_type 的输入值。)
                acc_fsr: Input value for acc_fsr. (acc_fsr 的输入值。)
                gyro_fsr: Input value for gyro_fsr. (gyro_fsr 的输入值。)
                baud_rate: Input value for baud_rate. (baud_rate 的输入值。)
        """
        self._bus_id = bus_id
        self._address = address
        self._device_type = self._normalize_device_type(device_type)
        self._acc_fsr = acc_fsr
        self._gyro_fsr = gyro_fsr
        self._baud_rate_cache = int(baud_rate)
        self._return_rate_cache = self._DEFAULT_RETURN_RATE
        self._iic = smbus2.SMBus(self._bus_id)

    def _read(self, reg, length):
        """
        处理 read 操作。
        Handle the read operation.
        
        Args:
                reg: Input value for reg. (reg 的输入值。)
                length: Input value for length. (length 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._iic.read_i2c_block_data(self._address, reg, length)
        return bytearray(data)

    def _write(self, reg, data):
        """
        处理 write 操作。
        Handle the write operation.
        
        Args:
                reg: Input value for reg. (reg 的输入值。)
                data: Input value for data. (data 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        payload = self._payload_bytes(data)
        return self._iic.write_i2c_block_data(self._address, reg, list(payload))

    def close(self):
        """
        关闭设备连接operation。
        Close the device connection operation.
        """
        close = getattr(self._iic, "close", None)
        if close is not None:
            close()

    def _read_stable(self, reg, length, retry_count=6, retry_delay_ms=2):
        """
        处理 read stable 操作。
        Handle the read stable operation.
        
        Args:
                reg: Input value for reg. (reg 的输入值。)
                length: Input value for length. (length 的输入值。)
                retry_count: Input value for retry_count. (retry_count 的输入值。)
                retry_delay_ms: Input value for retry_delay_ms. (retry_delay_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data_last = self._read(reg, length)
        # for _ in range(retry_count):
        #     data_now = self._read(reg, length)
        #     if data_now == data_last:
        #         return data_now
        #     data_last = data_now
        #     time.sleep_ms(retry_delay_ms)
        return data_last

    @staticmethod
    def _angle_from_raw(raw_value):
        """
        处理 angle from raw 操作。
        Handle the angle from raw operation.
        
        Args:
                raw_value: Input value for raw_value. (raw_value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return raw_value * 180.0 / 32768.0

    @staticmethod
    def _quat_from_raw(raw_value):
        """
        处理 quat from raw 操作。
        Handle the quat from raw operation.
        
        Args:
                raw_value: Input value for raw_value. (raw_value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return raw_value / 32768.0

    @staticmethod
    def _sleep_ms(delay_ms):
        """
        处理 sleep ms 操作。
        Handle the sleep ms operation.
        
        Args:
                delay_ms: Input value for delay_ms. (delay_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        time.sleep(delay_ms / 1000.0)

    @staticmethod
    def _u8(value, name="value"):
        """
        处理 u8 操作。
        Handle the u8 operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
                name: Input value for name. (name 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = int(value)
        if value < 0 or value > 0xFF:
            raise ValueError("{} must be in 0..255".format(name))
        return value

    @classmethod
    def _payload_bytes(cls, data):
        """
        处理 payload bytes 操作。
        Handle the payload bytes operation.
        
        Args:
                data: Input value for data. (data 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if isinstance(data, int):
            return bytearray([cls._u8(data)])
        return bytearray(cls._u8(value) for value in data)

    @classmethod
    def _config_register(cls, register):
        """
        处理 config register 操作。
        Handle the config register operation.
        
        Args:
                register: Input value for register. (register 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        register = int(register) & 0xFF
        if register == cls._REG_RESET:
            return cls._IIC_CONFIG_RESET
        return register | cls._IIC_CONFIG_BASE

    @staticmethod
    def _normalized_key(value):
        """
        处理 normalized key 操作。
        Handle the normalized key operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return str(value).strip().lower()

    @classmethod
    def _normalize_device_type(cls, value):
        """
        处理 normalize device type 操作。
        Handle the normalize device type operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        key = cls._normalized_key(value).replace("_", "").replace("-", "")
        aliases = {
            "6": "6axis",
            "6axis": "6axis",
            "9": "9axis",
            "9axis": "9axis",
            "10": "10axis",
            "10axis": "10axis",
        }
        if key not in aliases:
            raise ValueError("device_type must be one of: 6axis, 9axis, 10axis")
        return aliases[key]

    def set_device_type(self, device_type):
        """
        设置device type。
        Set device type.
        
        Args:
                device_type: Input value for device_type. (device_type 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self._device_type = self._normalize_device_type(device_type)

    def get_device_type(self):
        """
        读取device type。
        Read device type.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._device_type

    def supports_mag(self):
        """
        判断设备声明是否支持mag。
        Report whether the device declaration supports mag.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._device_type in ("9axis", "10axis")

    def supports_baro(self):
        """
        判断设备声明是否支持baro。
        Report whether the device declaration supports baro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._device_type == "10axis"

    def default_report_flags(self):
        """
        处理 default report flags 操作。
        Handle the default report flags operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._DEFAULT_REPORT_ENABLE_FLAGS_BY_DEVICE[self._device_type]

    @classmethod
    def _option_code(cls, value, mapping, reverse, name):
        """
        处理 option code 操作。
        Handle the option code operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
                mapping: Input value for mapping. (mapping 的输入值。)
                reverse: Input value for reverse. (reverse 的输入值。)
                name: Input value for name. (name 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if isinstance(value, STRING_TYPES):
            value_key = cls._normalized_key(value)
            for option_text, option_code in mapping.items():
                if cls._normalized_key(option_text) == value_key:
                    return option_code
        else:
            code = int(value)
            if code in reverse:
                return code
        options = ", ".join(mapping.keys())
        raise ValueError("{} must be one of: {} or a valid numeric code".format(name, options))

    @staticmethod
    def _option_text(code, reverse):
        """
        处理 option text 操作。
        Handle the option text operation.
        
        Args:
                code: Input value for code. (code 的输入值。)
                reverse: Input value for reverse. (reverse 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return reverse.get(code, code)

    @classmethod
    def _baud_code(cls, value):
        """
        处理 baud code 操作。
        Handle the baud code operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if isinstance(value, STRING_TYPES):
            return cls._option_code(value, cls._BAUD_OPTIONS, cls._BAUD_REVERSE, "baud rate")
        value = int(value)
        text = str(value)
        if text in cls._BAUD_OPTIONS:
            return cls._BAUD_OPTIONS[text]
        if value in cls._BAUD_REVERSE:
            return value
        options = ", ".join(cls._BAUD_OPTIONS.keys())
        raise ValueError("baud rate must be one of: {} or a valid numeric code".format(options))

    @classmethod
    def _report_flags_from_kwargs(cls, attitude, quaternion, acc_gyro, mag, baro, port, alarm):
        """
        处理 report flags from kwargs 操作。
        Handle the report flags from kwargs operation.
        
        Args:
                attitude: Input value for attitude. (attitude 的输入值。)
                quaternion: Input value for quaternion. (quaternion 的输入值。)
                acc_gyro: Input value for acc_gyro. (acc_gyro 的输入值。)
                mag: Input value for mag. (mag 的输入值。)
                baro: Input value for baro. (baro 的输入值。)
                port: Input value for port. (port 的输入值。)
                alarm: Input value for alarm. (alarm 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        flags = 0
        options = {
            "attitude": attitude,
            "quaternion": quaternion,
            "acc_gyro": acc_gyro,
            "mag": mag,
            "baro": baro,
            "port": port,
            "alarm": alarm,
        }
        for name, enabled in options.items():
            if enabled:
                flags |= cls._REPORT_FLAGS[name]
        return flags

    @staticmethod
    def _auto_adjust_comm(baud_code, return_rate_code):
        """
        处理 auto adjust comm 操作。
        Handle the auto adjust comm operation.
        
        Args:
                baud_code: Input value for baud_code. (baud_code 的输入值。)
                return_rate_code: Input value for return_rate_code. (return_rate_code 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        max_rate_by_baud = {
            0x0A: 0x08,  # Maximum at 2400 / 2400 波特率上限: 2Hz
            0x09: 0x07,  # Maximum at 4800 / 4800 波特率上限: 5Hz
            0x08: 0x06,  # Maximum at 9600 / 9600 波特率上限: 10Hz
            0x07: 0x05,  # Maximum at 19200 / 19200 波特率上限: 20Hz
            0x06: 0x04,  # Maximum at 38400 / 38400 波特率上限: 50Hz
            0x05: 0x04,  # Maximum at 57600 / 57600 波特率上限: 50Hz
            0x04: 0x02,  # Maximum at 115200 / 115200 波特率上限: 125Hz
            0x03: 0x00,  # Maximum at 230400 / 230400 波特率上限: 250Hz
            0x02: 0x00,  # Maximum at 256000 / 256000 波特率上限: 250Hz
            0x01: 0x00,  # Maximum at 460800 / 460800 波特率上限: 250Hz
            0x00: 0x00,  # Maximum at 921600 / 921600 波特率上限: 250Hz
        }
        min_baud_by_rate = {
            0x00: 0x03,  # Minimum for 250Hz / 250Hz 最低波特率: 230400
            0x01: 0x03,  # Minimum for 200Hz / 200Hz 最低波特率: 230400
            0x02: 0x04,  # Minimum for 125Hz / 125Hz 最低波特率: 115200
            0x03: 0x04,  # Minimum for 100Hz / 100Hz 最低波特率: 115200
            0x04: 0x06,  # Minimum for 50Hz / 50Hz 最低波特率: 38400
            0x05: 0x07,  # Minimum for 20Hz / 20Hz 最低波特率: 19200
            0x06: 0x08,  # Minimum for 10Hz / 10Hz 最低波特率: 9600
            0x07: 0x09,  # Minimum for 5Hz / 5Hz 最低波特率: 4800
            0x08: 0x0A,  # Minimum for 2Hz / 2Hz 最低波特率: 2400
            0x09: 0x0A,  # Minimum for 1Hz / 1Hz 最低波特率: 2400
        }

        baud_code = int(baud_code)
        return_rate_code = int(return_rate_code)
        max_rate = max_rate_by_baud.get(baud_code, 0x00)
        if return_rate_code < max_rate:
            return_rate_code = max_rate
        min_baud = min_baud_by_rate.get(return_rate_code, 0x00)
        if baud_code > min_baud:
            baud_code = min_baud
        return baud_code, return_rate_code

    def read_config_register(self, register, length=1):
        """
        读取config register。
        Read config register.
        
        Args:
                register: Input value for register. (register 的输入值。)
                length: Input value for length. (length 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._read(self._config_register(register), length)

    def read_config_u8(self, register):
        """
        读取config u8。
        Read config u8.
        
        Args:
                register: Input value for register. (register 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self.read_config_register(register, 1)
        if not data:
            raise IOError("empty I2C config response for register 0x{:02X}".format(int(register) & 0xFF))
        return data[0]

    def write_config_register(self, register, data, verify=False, verify_delay_ms=10):
        """
        处理 write config register 操作。
        Handle the write config register operation.
        
        Args:
                register: Input value for register. (register 的输入值。)
                data: Input value for data. (data 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
                verify_delay_ms: Input value for verify_delay_ms. (verify_delay_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self._write(self._config_register(register), data)
        if verify:
            self._sleep_ms(verify_delay_ms)
            return self.read_config_register(register, len(self._payload_bytes(data)))
        return None

    def write_config_u8(self, register, value, verify=False, verify_delay_ms=10):
        """
        处理 write config u8 操作。
        Handle the write config u8 operation.
        
        Args:
                register: Input value for register. (register 的输入值。)
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
                verify_delay_ms: Input value for verify_delay_ms. (verify_delay_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_register(register, [self._u8(value)], verify=verify, verify_delay_ms=verify_delay_ms)

    def save_config(self, verify=False):
        """
        保存config。
        Save config.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_SAVE, 0x00, verify=verify)

    def restore_default_config(self, verify=False):
        """
        恢复default config。
        Restore default config.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        response = self.write_config_u8(self._REG_RESET, 0x00, verify=verify)
        self._acc_fsr = self._ACC_FSR_VALUES[self._ACC_RANGE_MAP[self._DEFAULT_ACC_RANGE]]
        self._gyro_fsr = self._GYRO_FSR_VALUES[self._GYRO_RANGE_MAP[self._DEFAULT_GYRO_RANGE]]
        self._baud_rate_cache = int(self._DEFAULT_BAUD)
        self._return_rate_cache = self._DEFAULT_RETURN_RATE
        return response

    def reset_config(self, verify=False):
        """
        处理 reset config 操作。
        Handle the reset config operation.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.restore_default_config(verify=verify)

    def start_gyro_calibration(self, verify=False):
        """
        启动gyro calibration。
        Start gyro calibration.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_SENCAL, 0x00, verify=verify)

    def start_mag_calibration(self, verify=False):
        """
        启动mag calibration。
        Start mag calibration.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_SENCAL, 0x01, verify=verify)

    def start_baro_zero_calibration(self, verify=False):
        """
        启动baro zero calibration。
        Start baro zero calibration.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_SENCAL, 0x02, verify=verify)

    def read_sensor_cal_status(self):
        """
        读取sensor cal status。
        Read sensor cal status.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self._REG_SENSTA)
        return {
            "raw": value,
            "gyro": bool(value & self._SENSOR_CAL_STATUS_FLAGS["gyro"]),
            "mag": bool(value & self._SENSOR_CAL_STATUS_FLAGS["mag"]),
            "baro": bool(value & self._SENSOR_CAL_STATUS_FLAGS["baro"]),
            "acc": bool(value & self._SENSOR_CAL_STATUS_FLAGS["acc"]),
        }

    def set_acc_range(self, value, verify=False):
        """
        设置acc range。
        Set acc range.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._ACC_RANGE_MAP, self._ACC_RANGE_REVERSE, "acc range")
        response = self.write_config_u8(self._REG_ACCFSR, code, verify=verify)
        self._acc_fsr = self._ACC_FSR_VALUES[code]
        return response

    def set_acc_fsr(self, value, verify=False):
        """
        设置acc fsr。
        Set acc fsr.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.set_acc_range(value, verify=verify)

    def get_acc_range(self, raw=False):
        """
        读取acc range。
        Read acc range.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_ACCFSR)
        return code if raw else self._option_text(code, self._ACC_RANGE_REVERSE)

    def get_acc_fsr(self, raw=False):
        """
        读取acc fsr。
        Read acc fsr.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.get_acc_range(raw=raw)

    def set_acc_bandwidth(self, value, verify=False):
        """
        设置acc bandwidth。
        Set acc bandwidth.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._ACC_BW_MAP, self._ACC_BW_REVERSE, "acc bandwidth")
        return self.write_config_u8(self._REG_ACCBW, code, verify=verify)

    def set_acc_bw(self, value, verify=False):
        """
        设置acc bw。
        Set acc bw.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.set_acc_bandwidth(value, verify=verify)

    def get_acc_bandwidth(self, raw=False):
        """
        读取acc bandwidth。
        Read acc bandwidth.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_ACCBW)
        return code if raw else self._option_text(code, self._ACC_BW_REVERSE)

    def get_acc_bw(self, raw=False):
        """
        读取acc bw。
        Read acc bw.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.get_acc_bandwidth(raw=raw)

    def set_gyro_range(self, value, verify=False):
        """
        设置gyro range。
        Set gyro range.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._GYRO_RANGE_MAP, self._GYRO_RANGE_REVERSE, "gyro range")
        response = self.write_config_u8(self._REG_GYROFSR, code, verify=verify)
        self._gyro_fsr = self._GYRO_FSR_VALUES[code]
        return response

    def set_gyro_fsr(self, value, verify=False):
        """
        设置gyro fsr。
        Set gyro fsr.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.set_gyro_range(value, verify=verify)

    def get_gyro_range(self, raw=False):
        """
        读取gyro range。
        Read gyro range.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_GYROFSR)
        return code if raw else self._option_text(code, self._GYRO_RANGE_REVERSE)

    def get_gyro_fsr(self, raw=False):
        """
        读取gyro fsr。
        Read gyro fsr.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.get_gyro_range(raw=raw)

    def set_gyro_bandwidth(self, value, verify=False):
        """
        设置gyro bandwidth。
        Set gyro bandwidth.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._GYRO_BW_MAP, self._GYRO_BW_REVERSE, "gyro bandwidth")
        return self.write_config_u8(self._REG_GYROBW, code, verify=verify)

    def set_gyro_bw(self, value, verify=False):
        """
        设置gyro bw。
        Set gyro bw.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.set_gyro_bandwidth(value, verify=verify)

    def get_gyro_bandwidth(self, raw=False):
        """
        读取gyro bandwidth。
        Read gyro bandwidth.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_GYROBW)
        return code if raw else self._option_text(code, self._GYRO_BW_REVERSE)

    def get_gyro_bw(self, raw=False):
        """
        读取gyro bw。
        Read gyro bw.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.get_gyro_bandwidth(raw=raw)

    def set_baud_rate(self, value, verify=False):
        """
        设置baud rate。
        Set baud rate.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._baud_code(value)
        response = self.write_config_u8(self._REG_BAUD, code, verify=verify)
        self._baud_rate_cache = int(self._BAUD_REVERSE[code])
        return response

    def get_baud_rate(self, raw=False):
        """
        读取baud rate。
        Read baud rate.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_BAUD)
        return code if raw else int(self._option_text(code, self._BAUD_REVERSE))

    def set_return_rate(self, value, verify=False):
        """
        设置return rate。
        Set return rate.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._RETURN_RATE_OPTIONS, self._RETURN_RATE_REVERSE, "return rate")
        response = self.write_config_u8(self._REG_RETURNRATE, code, verify=verify)
        self._return_rate_cache = self._RETURN_RATE_REVERSE[code]
        return response

    def get_return_rate(self, raw=False):
        """
        读取return rate。
        Read return rate.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_RETURNRATE)
        return code if raw else self._option_text(code, self._RETURN_RATE_REVERSE)

    def set_comm_config(self, baud_rate, return_rate, auto_adjust=True, verify=False):
        """
        设置comm config。
        Set comm config.
        
        Args:
                baud_rate: Input value for baud_rate. (baud_rate 的输入值。)
                return_rate: Input value for return_rate. (return_rate 的输入值。)
                auto_adjust: Input value for auto_adjust. (auto_adjust 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        baud_code = self._baud_code(baud_rate)
        rate_code = self._option_code(return_rate, self._RETURN_RATE_OPTIONS, self._RETURN_RATE_REVERSE, "return rate")
        if auto_adjust:
            baud_code, rate_code = self._auto_adjust_comm(baud_code, rate_code)
        baud_response = self.write_config_u8(self._REG_BAUD, baud_code, verify=verify)
        rate_response = self.write_config_u8(self._REG_RETURNRATE, rate_code, verify=verify)
        self._baud_rate_cache = int(self._BAUD_REVERSE[baud_code])
        self._return_rate_cache = self._RETURN_RATE_REVERSE[rate_code]
        return {
            "baud_rate": self._baud_rate_cache,
            "return_rate": self._return_rate_cache,
            "baud_response": baud_response,
            "return_rate_response": rate_response,
        }

    def get_cached_comm_config(self):
        """
        读取cached comm config。
        Read cached comm config.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {
            "baud_rate": self._baud_rate_cache,
            "return_rate": self._return_rate_cache,
        }

    def set_report_flags(self, flags, verify=False):
        """
        设置report flags。
        Set report flags.
        
        Args:
                flags: Input value for flags. (flags 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_RETURNSET, flags, verify=verify)

    def get_report_flags(self):
        """
        读取report flags。
        Read report flags.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.read_config_u8(self._REG_RETURNSET)

    def set_report_flags2(self, flags, verify=False):
        """
        设置report flags2。
        Set report flags2.
        
        Args:
                flags: Input value for flags. (flags 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_RETURNSET2, flags, verify=verify)

    def get_report_flags2(self):
        """
        读取report flags2。
        Read report flags2.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.read_config_u8(self._REG_RETURNSET2)

    def set_report_content(
        self,
        attitude=True,
        quaternion=True,
        acc_gyro=True,
        mag=True,
        baro=True,
        port=False,
        alarm=False,
        verify=False,
    ):
        """
        设置report content。
        Set report content.
        
        Args:
                attitude: Input value for attitude. (attitude 的输入值。)
                quaternion: Input value for quaternion. (quaternion 的输入值。)
                acc_gyro: Input value for acc_gyro. (acc_gyro 的输入值。)
                mag: Input value for mag. (mag 的输入值。)
                baro: Input value for baro. (baro 的输入值。)
                port: Input value for port. (port 的输入值。)
                alarm: Input value for alarm. (alarm 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.supports_mag():
            mag = False
        if not self.supports_baro():
            baro = False
        flags = self._report_flags_from_kwargs(attitude, quaternion, acc_gyro, mag, baro, port, alarm)
        return self.set_report_flags(flags, verify=verify)

    def set_default_report_content(self, verify=False):
        """
        设置default report content。
        Set default report content.
        
        Args:
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.set_report_flags(self.default_report_flags(), verify=verify)

    def get_report_content(self):
        """
        读取report content。
        Read report content.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        flags = self.read_config_u8(self._REG_RETURNSET)
        return self._decode_report_flags(flags)

    def set_auto_report(self, enabled, verify=False):
        """
        设置auto report。
        Set auto report.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_REPORT_ENABLE, 0x01 if enabled else 0x00, verify=verify)

    def get_auto_report(self):
        """
        读取auto report。
        Read auto report.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return bool(self.read_config_u8(self._REG_REPORT_ENABLE))

    def set_algorithm(self, value, verify=False):
        """
        设置algorithm。
        Set algorithm.
        
        Args:
                value: Input value for value. (value 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self._option_code(value, self._ALG_OPTIONS, self._ALG_REVERSE, "algorithm")
        return self.write_config_u8(self._REG_ALG, code, verify=verify)

    def get_algorithm(self, raw=False):
        """
        读取algorithm。
        Read algorithm.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        code = self.read_config_u8(self._REG_ALG)
        return code if raw else self._option_text(code, self._ALG_REVERSE)

    def set_gyro_auto_calibration(self, enabled, verify=False):
        """
        设置gyro auto calibration。
        Set gyro auto calibration.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_GAUCAL, 0x01 if enabled else 0x00, verify=verify)

    def get_gyro_auto_calibration(self):
        """
        读取gyro auto calibration。
        Read gyro auto calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return bool(self.read_config_u8(self._REG_GAUCAL))

    def set_baro_auto_calibration(self, enabled, verify=False):
        """
        设置baro auto calibration。
        Set baro auto calibration.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
                verify: Input value for verify. (verify 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config_u8(self._REG_BAUCAL, 0x01 if enabled else 0x00, verify=verify)

    def get_baro_auto_calibration(self):
        """
        读取baro auto calibration。
        Read baro auto calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return bool(self.read_config_u8(self._REG_BAUCAL))

    @classmethod
    def _decode_report_flags(cls, flags):
        """
        处理 decode report flags 操作。
        Handle the decode report flags operation.
        
        Args:
                flags: Input value for flags. (flags 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        flags = cls._u8(flags, "flags")
        decoded = {"raw": flags}
        for name, mask in cls._REPORT_FLAGS.items():
            decoded[name] = bool(flags & mask)
        return decoded

    def read_all_config_raw(self):
        """
        读取all config raw。
        Read all config raw.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {register: self.read_config_register(register, 1) for register in self._CONFIG_REGISTERS}

    def read_config_all_raw(self):
        """
        读取config all raw。
        Read config all raw.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.read_config_register(self._REG_CONFIG_ALL, 36)

    def read_all_config(self):
        """
        读取all config。
        Read all config.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {
            "sensor_cal_status": self.read_sensor_cal_status(),
            "acc_range": self.get_acc_range(),
            "acc_bandwidth": self.get_acc_bandwidth(),
            "gyro_range": self.get_gyro_range(),
            "gyro_bandwidth": self.get_gyro_bandwidth(),
            "baud_rate": self.get_baud_rate(),
            "report_content": self.get_report_content(),
            "return_rate": self.get_return_rate(),
            "algorithm": self.get_algorithm(),
            "gyro_auto_calibration": self.get_gyro_auto_calibration(),
            "baro_auto_calibration": self.get_baro_auto_calibration(),
        }

    def read_attitude_raw(self):
        """
        读取attitude raw。
        Read attitude raw.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._read_stable(self._REG_ATTITUDE, self._LEN_ATTITUDE)
        return data, struct.unpack("<hhh", data)

    def read_attitude(self):
        """
        读取attitude。
        Read attitude.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        raw_bytes, values = self.read_attitude_raw()
        roll_raw, pitch_raw, yaw_raw = values
        return {
            "raw_hex": " ".join("{:02X}".format(v) for v in raw_bytes),
            # "roll_raw": roll_raw,
            # "pitch_raw": pitch_raw,
            # "yaw_raw": yaw_raw,
            "roll": self._angle_from_raw(roll_raw),
            "pitch": self._angle_from_raw(pitch_raw),
            "yaw": self._angle_from_raw(yaw_raw),
        }

    def read_quaternion_raw(self):
        """
        读取quaternion raw。
        Read quaternion raw.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._read(self._REG_QUATERNION, self._LEN_QUATERNION)
        return struct.unpack("<hhhh", data)

    def read_quaternion(self):
        """
        读取quaternion。
        Read quaternion.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        q0_raw, q1_raw, q2_raw, q3_raw = self.read_quaternion_raw()
        return {
            # "q0_raw": q0_raw,
            # "q1_raw": q1_raw,
            # "q2_raw": q2_raw,
            # "q3_raw": q3_raw,
            "q0": self._quat_from_raw(q0_raw),
            "q1": self._quat_from_raw(q1_raw),
            "q2": self._quat_from_raw(q2_raw),
            "q3": self._quat_from_raw(q3_raw),
        }

    def _read_acc_gyro_raw(self):
        """
        处理 read acc gyro raw 操作。
        Handle the read acc gyro raw operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._read(self._REG_ACC_GYRO, self._LEN_ACC_GYRO)
        return data, struct.unpack("<hhhhhhh", data)

    def read_acc_gyro(self):
        """
        读取acc gyro。
        Read acc gyro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        raw_bytes, values = self._read_acc_gyro_raw()
        ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, gyro_temp_raw = values
        return {
            "raw_hex": " ".join("{:02X}".format(v) for v in raw_bytes),
            "ax_lsb": ax_raw,
            "ay_lsb": ay_raw,
            "az_lsb": az_raw,
            "gx_lsb": gx_raw,
            "gy_lsb": gy_raw,
            "gz_lsb": gz_raw,
            "gyro_temperature_raw": gyro_temp_raw,
            "ax": ax_raw / 32768.0 * self._acc_fsr,
            "ay": ay_raw / 32768.0 * self._acc_fsr,
            "az": az_raw / 32768.0 * self._acc_fsr,
            "gx": gx_raw / 32768.0 * self._gyro_fsr,
            "gy": gy_raw / 32768.0 * self._gyro_fsr,
            "gz": gz_raw / 32768.0 * self._gyro_fsr,
            "ax_g": ax_raw / 32768.0 * self._acc_fsr,
            "ay_g": ay_raw / 32768.0 * self._acc_fsr,
            "az_g": az_raw / 32768.0 * self._acc_fsr,
            "gx_dps": gx_raw / 32768.0 * self._gyro_fsr,
            "gy_dps": gy_raw / 32768.0 * self._gyro_fsr,
            "gz_dps": gz_raw / 32768.0 * self._gyro_fsr,
            "gyro_temperature_c": gyro_temp_raw / 256.0,
        }

    def _read_mag_raw(self):
        """
        处理 read mag raw 操作。
        Handle the read mag raw operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._read(self._REG_MAG, self._LEN_MAG)
        return struct.unpack("<hhh", data)

    def read_mag(self):
        """
        读取mag。
        Read mag.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.supports_mag():
            raise RuntimeError("current device_type does not support magnetometer data")
        mx, my, mz = self._read_mag_raw()
        return {
            "mx": mx,
            "my": my,
            "mz": mz,
        }

    def _read_baro_raw(self):
        """
        处理 read baro raw 操作。
        Handle the read baro raw operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        data = self._read(self._REG_BARO, self._LEN_BARO)
        pressure_pa, altitude_cm, temperature_centi = struct.unpack("<iih", data)
        return pressure_pa, altitude_cm, temperature_centi

    def read_baro(self):
        """
        读取baro。
        Read baro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.supports_baro():
            raise RuntimeError("current device_type does not support barometer data")
        pressure_pa, altitude_cm, temperature_centi = self._read_baro_raw()
        return {
            "pressure_pa": pressure_pa,
            "pressure_hpa": pressure_pa / 100.0,
            "altitude_cm": altitude_cm,
            "altitude_m": altitude_cm / 100.0,
            "temperature_centi": temperature_centi,
            "temperature_c": temperature_centi / 100.0,
        }

    def read_all(self):
        """
        读取all。
        Read all.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        result = {
            "attitude": self.read_attitude(),
            "quaternion": self.read_quaternion(),
            "acc_gyro": self.read_acc_gyro(),
        }
        if self.supports_mag():
            result["mag"] = self.read_mag()
        if self.supports_baro():
            result["baro"] = self.read_baro()
        return result

def _get_param(name, default):
    """
    处理 get param 操作。
    Handle the get param operation.
    
    Args:
            name: Input value for name. (name 的输入值。)
            default: Input value for default. (default 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    return rospy.get_param("~" + name, default)


def _get_bool_param(name, default):
    """
    处理 get bool param 操作。
    Handle the get bool param operation.
    
    Args:
            name: Input value for name. (name 的输入值。)
            default: Input value for default. (default 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    value = _get_param(name, default)
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    value = str(value).strip().lower()
    if value in ("true", "1", "yes", "on"):
        return True
    if value in ("false", "0", "no", "off"):
        return False
    raise ValueError("parameter {} must be boolean".format(name))


def _get_int_param(name, default):
    """
    处理 get int param 操作。
    Handle the get int param operation.
    
    Args:
            name: Input value for name. (name 的输入值。)
            default: Input value for default. (default 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    value = _get_param(name, default)
    return int(value, 0) if isinstance(value, STRING_TYPES) else int(value)


def _parse_float_list(value, name, length):
    """
    处理 parse float list 操作。
    Handle the parse float list operation.
    
    Args:
            value: Input value for value. (value 的输入值。)
            name: Input value for name. (name 的输入值。)
            length: Input value for length. (length 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    if isinstance(value, STRING_TYPES):
        value = [item for item in value.replace(",", " ").split() if item]
    result = [float(item) for item in value]
    if len(result) != length:
        raise ValueError("parameter {} must contain {} values".format(name, length))
    return result


def _validate_option(value, mapping, reverse, name):
    """
    处理 validate option 操作。
    Handle the validate option operation.
    
    Args:
            value: Input value for value. (value 的输入值。)
            mapping: Input value for mapping. (mapping 的输入值。)
            reverse: Input value for reverse. (reverse 的输入值。)
            name: Input value for name. (name 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    IMUIICHost._option_code(value, mapping, reverse, name)
    return value


class IMUIICNode(object):
    """
    配置 I2C IMU 并发布运动数据的 ROS 节点。
    ROS node that configures an I2C IMU and publishes motion data.
    """
    def __init__(self):
        """
        处理 init 操作。
        Handle the init operation.
        """
        self.bus_id = _get_int_param("bus_id", 1)
        self.address = _get_int_param("address", 0x50)
        self.device_type = IMUIICHost._normalize_device_type(_get_param("device_type", "10axis"))
        self.acc_range = _validate_option(_get_param("acc_range", "4G"), IMUIICHost._ACC_RANGE_MAP, IMUIICHost._ACC_RANGE_REVERSE, "acc_range")
        self.acc_bandwidth = _validate_option(_get_param("acc_bandwidth", "48.3Hz"), IMUIICHost._ACC_BW_MAP, IMUIICHost._ACC_BW_REVERSE, "acc_bandwidth")
        self.gyro_range = _validate_option(_get_param("gyro_range", "1024dps"), IMUIICHost._GYRO_RANGE_MAP, IMUIICHost._GYRO_RANGE_REVERSE, "gyro_range")
        self.gyro_bandwidth = _validate_option(_get_param("gyro_bandwidth", "32.6Hz"), IMUIICHost._GYRO_BW_MAP, IMUIICHost._GYRO_BW_REVERSE, "gyro_bandwidth")
        self.baud_rate = _get_param("baud_rate", 115200)
        self.return_rate = _validate_option(_get_param("return_rate", "100Hz"), IMUIICHost._RETURN_RATE_OPTIONS, IMUIICHost._RETURN_RATE_REVERSE, "return_rate")
        self.comm_auto_adjust = _get_bool_param("comm_auto_adjust", True)
        self.verify_config = _get_bool_param("verify_config", False)
        self.restore_default_config = _get_bool_param("restore_default_config", False)
        self.report_flags_mode = str(_get_param("report_flags_mode", "default_by_device")).strip()
        report_flags_param = _get_param("report_flags", 0x1F)
        self.report_flags = int(report_flags_param, 0) if isinstance(report_flags_param, STRING_TYPES) else int(report_flags_param)
        self.report_flags2_mode = str(_get_param("report_flags2_mode", "disabled")).strip()
        report_flags2_param = _get_param("report_flags2", 0x00)
        self.report_flags2 = int(report_flags2_param, 0) if isinstance(report_flags2_param, STRING_TYPES) else int(report_flags2_param)
        self.auto_report = _get_bool_param("auto_report", True)
        self.algorithm = _validate_option(_get_param("algorithm", "9axis"), IMUIICHost._ALG_OPTIONS, IMUIICHost._ALG_REVERSE, "algorithm")
        self.gyro_auto_calibration = _get_bool_param("gyro_auto_calibration", True)
        self.baro_auto_calibration = _get_bool_param("baro_auto_calibration", True)
        self.start_gyro_calibration = _get_bool_param("start_gyro_calibration", False)
        self.start_mag_calibration = _get_bool_param("start_mag_calibration", False)
        self.start_baro_zero_calibration = _get_bool_param("start_baro_zero_calibration", False)
        self.save_config = _get_bool_param("save_config", False)

        self.publish_topic = _get_param("publish_topic", "/imu/data_raw")
        self.frame_id = _get_param("frame_id", "imu_link")
        self.publish_tf = _get_bool_param("publish_tf", True)
        self.tf_parent_frame = _get_param("tf_parent_frame", "world")
        self.device_info_settle_sec = float(_get_param("device_info_settle_sec", 1.0))
        self.config_settle_sec = float(_get_param("config_settle_sec", 1.0))
        self.readback_settle_sec = float(_get_param("readback_settle_sec", 1.0))
        self.inter_read_sleep_sec = float(_get_param("inter_read_sleep_sec", 0.0))
        self.loop_sleep_sec = float(_get_param("loop_sleep_sec", 0.0))
        self.publish_rate_limit = float(_get_param("publish_rate_limit", 0.0))
        self.print_data = _get_bool_param("print_data", True)
        self.print_interval_sec = float(_get_param("print_interval_sec", 0.5))
        self.gravity = float(_get_param("gravity", 9.80665))
        self.diagnostics = _get_bool_param("diagnostics", True)
        self.diagnostic_interval_sec = float(_get_param("diagnostic_interval_sec", 2.0))
        self.orientation_covariance = _parse_float_list(
            _get_param("orientation_covariance", [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]),
            "orientation_covariance", 9)
        self.angular_velocity_covariance = _parse_float_list(
            _get_param("angular_velocity_covariance", [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]),
            "angular_velocity_covariance", 9)
        self.linear_acceleration_covariance = _parse_float_list(
            _get_param("linear_acceleration_covariance", [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.004]),
            "linear_acceleration_covariance", 9)

        self.imu = None
        # Separate declared sensor expectations from capabilities confirmed by live reads.
        # 将设备类型声明的期望能力与实际读取确认的能力分离。
        # Separate the expected capabilities declared by the device type from the capabilities confirmed by actual reads.
        self.available_mag = False
        self.available_baro = False
        self.pub = rospy.Publisher(self.publish_topic, Imu, queue_size=20)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster() if self.publish_tf else None
        self.last_publish_time = rospy.Time(0)
        self.last_print_time = rospy.Time(0)
        self._diagnostic_started = time.monotonic()
        self._diagnostic_loops = 0
        self._diagnostic_publishes = 0
        self._diagnostic_read_sec = 0.0
        self._diagnostic_publish_sec = 0.0

    def configure_device(self):
        """
        配置 IMU，并验证参数声明的传感器能力。
        Configure the IMU and verify the requested sensor capabilities.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.imu = IMUIICHost(
            bus_id=self.bus_id,
            address=self.address,
            device_type=self.device_type,
            acc_fsr=IMUIICHost._ACC_FSR_VALUES[IMUIICHost._option_code(self.acc_range, IMUIICHost._ACC_RANGE_MAP, IMUIICHost._ACC_RANGE_REVERSE, "acc_range")],
            gyro_fsr=IMUIICHost._GYRO_FSR_VALUES[IMUIICHost._option_code(self.gyro_range, IMUIICHost._GYRO_RANGE_MAP, IMUIICHost._GYRO_RANGE_REVERSE, "gyro_range")],
            baud_rate=self.baud_rate,
        )

        print("-" * 40)
        print("-- 设备规格 / Device specification --")
        print(self.imu.get_device_type())
        rospy.loginfo("IMU IIC connected: bus_id=%s address=0x%02X device_type=%s",
                      self.bus_id, self.address, self.imu.get_device_type())
        if self.device_info_settle_sec > 0.0:
            rospy.sleep(self.device_info_settle_sec)

        print("\n-- 设置传感器配置 / Sensor configuration --")
        if self.restore_default_config:
            self.imu.restore_default_config(verify=self.verify_config)
        self.imu.set_acc_range(self.acc_range, verify=self.verify_config)
        self.imu.set_acc_bandwidth(self.acc_bandwidth, verify=self.verify_config)
        self.imu.set_gyro_range(self.gyro_range, verify=self.verify_config)
        self.imu.set_gyro_bandwidth(self.gyro_bandwidth, verify=self.verify_config)

        self.imu.set_comm_config(
            self.baud_rate,
            self.return_rate,
            auto_adjust=self.comm_auto_adjust,
            verify=self.verify_config,
        )

        if self.report_flags_mode == "default_by_device":
            self.imu.set_default_report_content(verify=self.verify_config)
        elif self.report_flags_mode == "explicit":
            self.imu.set_report_flags(self.report_flags & 0xFF, verify=self.verify_config)
        else:
            raise ValueError("report_flags_mode must be default_by_device or explicit")
        if self.report_flags2_mode == "explicit":
            self.imu.set_report_flags2(self.report_flags2 & 0xFF, verify=self.verify_config)
        elif self.report_flags2_mode != "disabled":
            raise ValueError("report_flags2_mode must be disabled or explicit")
        self.imu.set_auto_report(self.auto_report, verify=self.verify_config)
        self.detect_sensor_capabilities()

        self.imu.set_algorithm(self.algorithm, verify=self.verify_config)
        self.imu.set_gyro_auto_calibration(self.gyro_auto_calibration, verify=self.verify_config)
        if self.imu.supports_baro():
            self.imu.set_baro_auto_calibration(self.baro_auto_calibration, verify=self.verify_config)

        if self.start_gyro_calibration:
            self.imu.start_gyro_calibration(verify=self.verify_config)
        if self.start_mag_calibration:
            if self.available_mag:
                self.imu.start_mag_calibration(verify=self.verify_config)
        if self.start_baro_zero_calibration:
            if self.available_baro:
                self.imu.start_baro_zero_calibration(verify=self.verify_config)

        if self.save_config:
            self.imu.save_config(verify=self.verify_config)
        print("设置完成 / Setup complete")
        if self.config_settle_sec > 0.0:
            rospy.sleep(self.config_settle_sec)

        print("\n--- 读取配置 / Reading configuration ---")
        try:
            current_config = self.imu.read_all_config()
            cal_status = self.imu.read_sensor_cal_status()
            print("当前配置 / Current configuration:", current_config)
            print("校准状态 / Calibration status:", cal_status)
            rospy.loginfo("IMU current config: %s", current_config)
            rospy.loginfo("IMU calibration status: %s", cal_status)
        except Exception as exc:
            rospy.logwarn("Unable to read back IMU config: %s", exc)
        if self.readback_settle_sec > 0.0:
            rospy.sleep(self.readback_settle_sec)
        print("\n--- 读取实时数据 / Reading real-time data ---")

    def sleep_between_reads(self):
        """
        处理 sleep between reads 操作。
        Handle the sleep between reads operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if self.inter_read_sleep_sec > 0.0:
            rospy.sleep(self.inter_read_sleep_sec)

    def detect_sensor_capabilities(self):
        """
        探测所选设备类型应具备的可选传感器。
        Probe optional sensors that are expected for the selected device type.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.available_mag = False
        self.available_baro = False
        if self.imu.supports_mag():
            try:
                self.imu.read_mag()
                self.available_mag = True
            except Exception as exc:
                rospy.logwarn("device_type=%s expects magnetometer data, but it is unavailable: %s",
                              self.device_type, exc)
        if self.imu.supports_baro():
            try:
                self.imu.read_baro()
                self.available_baro = True
            except Exception as exc:
                rospy.logwarn("device_type=%s expects barometer data, but it is unavailable: %s",
                              self.device_type, exc)

    def read_snapshot(self):
        """
        从 I2C 设备读取一组完整传感器快照。
        Read one coherent sensor snapshot from the I2C device.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        result = {"attitude": self.imu.read_attitude()}
        self.sleep_between_reads()
        result["quaternion"] = self.imu.read_quaternion()
        self.sleep_between_reads()
        result["acc_gyro"] = self.imu.read_acc_gyro()
        self.sleep_between_reads()
        self.sleep_between_reads()
        if self.available_mag:
            result["mag"] = self.imu.read_mag()
            self.sleep_between_reads()
        if self.available_baro:
            result["baro"] = self.imu.read_baro()
            self.sleep_between_reads()
        return result

    def should_publish(self, stamp):
        """
        判断是否应当publish。
        Determine whether to publish.
        
        Args:
                stamp: Input value for stamp. (stamp 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if self.publish_rate_limit <= 0.0:
            return True
        if self.last_publish_time == rospy.Time(0):
            return True
        return (stamp - self.last_publish_time).to_sec() >= (1.0 / self.publish_rate_limit)

    def publish_imu(self, snapshot):
        """
        发布当前运动数据及可选 TF 变换。
        Publish the current motion sample and optional TF transform.
        
        Args:
                snapshot: Input value for snapshot. (snapshot 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not rclpy.ok():
            return
        stamp = rospy.Time.now()
        if not self.should_publish(stamp):
            return
        quaternion = snapshot["quaternion"]
        acc_gyro = snapshot["acc_gyro"]

        msg = Imu()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.w = quaternion["q0"]
        msg.orientation.x = quaternion["q1"]
        msg.orientation.y = quaternion["q2"]
        msg.orientation.z = quaternion["q3"]
        msg.angular_velocity.x = math.radians(acc_gyro["gx"])
        msg.angular_velocity.y = math.radians(acc_gyro["gy"])
        msg.angular_velocity.z = math.radians(acc_gyro["gz"])
        msg.linear_acceleration.x = acc_gyro["ax"] * self.gravity
        msg.linear_acceleration.y = acc_gyro["ay"] * self.gravity
        msg.linear_acceleration.z = acc_gyro["az"] * self.gravity
        msg.orientation_covariance = self.orientation_covariance
        msg.angular_velocity_covariance = self.angular_velocity_covariance
        msg.linear_acceleration_covariance = self.linear_acceleration_covariance
        if not rclpy.ok():
            return
        self.pub.publish(msg)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp.to_msg()
            transform.header.frame_id = self.tf_parent_frame
            transform.child_frame_id = self.frame_id
            transform.transform.translation.x = 0.0
            transform.transform.translation.y = 0.0
            transform.transform.translation.z = 0.0
            transform.transform.rotation = msg.orientation
            self.tf_broadcaster.sendTransform(transform)

        self.last_publish_time = stamp

    def should_print(self, stamp):
        """
        判断是否应当print。
        Determine whether to print.
        
        Args:
                stamp: Input value for stamp. (stamp 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.print_data:
            return False
        if self.print_interval_sec <= 0.0:
            return True
        if self.last_print_time == rospy.Time(0):
            return True
        return (stamp - self.last_print_time).to_sec() >= self.print_interval_sec

    def print_snapshot(self, snapshot):
        """
        按配置间隔输出 I2C 传感器快照。
        Print an I2C sensor snapshot at the configured interval.
        
        Args:
                snapshot: Input value for snapshot. (snapshot 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        stamp = rospy.Time.now()
        if not self.should_print(stamp):
            return
        attitude = snapshot["attitude"]
        quaternion = snapshot["quaternion"]
        acc_gyro = snapshot["acc_gyro"]

        print("姿态角 / Attitude: roll={:.2f} pitch={:.2f} yaw={:.2f}".format(
            attitude["roll"], attitude["pitch"], attitude["yaw"]))
        print("四元数 / Quaternion: q0={:.4f} q1={:.4f} q2={:.4f} q3={:.4f}".format(
            quaternion["q0"], quaternion["q1"], quaternion["q2"], quaternion["q3"]))
        print("加速度 / Acceleration: ax={:.3f} ay={:.3f} az={:.3f}".format(
            acc_gyro["ax"], acc_gyro["ay"], acc_gyro["az"]))
        print("角速度 / Angular velocity: gx={:.3f} gy={:.3f} gz={:.3f}".format(
            acc_gyro["gx"], acc_gyro["gy"], acc_gyro["gz"]))
        if "mag" in snapshot:
            mag = snapshot["mag"]
            print("磁力计 / Magnetometer: mx={} my={} mz={}".format(mag["mx"], mag["my"], mag["mz"]))
        if "baro" in snapshot:
            baro = snapshot["baro"]
            print("气压计 / Barometer: pressure={:.2f}hPa altitude={:.2f}m temperature={:.2f}C".format(
                baro["pressure_hpa"], baro["altitude_m"], baro["temperature_c"]))
        print("-" * 40)
        self.last_print_time = stamp

    def report_diagnostics(self, read_sec, publish_sec):
        """
        累计耗时指标并定期记录节点吞吐率。
        Accumulate timing metrics and periodically log node throughput.
        
        Args:
                read_sec: Input value for read_sec. (read_sec 的输入值。)
                publish_sec: Input value for publish_sec. (publish_sec 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.diagnostics:
            return
        self._diagnostic_loops += 1
        self._diagnostic_publishes += 1
        self._diagnostic_read_sec += read_sec
        self._diagnostic_publish_sec += publish_sec
        elapsed = time.monotonic() - self._diagnostic_started
        if elapsed < self.diagnostic_interval_sec:
            return
        rospy.loginfo(
            "IMU IIC diagnostics: loop=%.2fHz publish=%.2fHz "
            "avg_read=%.3fms avg_publish=%.3fms",
            self._diagnostic_loops / elapsed,
            self._diagnostic_publishes / elapsed,
            self._diagnostic_read_sec * 1000.0 / max(self._diagnostic_loops, 1),
            self._diagnostic_publish_sec * 1000.0 / max(self._diagnostic_publishes, 1),
        )
        self._diagnostic_started = time.monotonic()
        self._diagnostic_loops = 0
        self._diagnostic_publishes = 0
        self._diagnostic_read_sec = 0.0
        self._diagnostic_publish_sec = 0.0

    def spin(self):
        """
        持续执行采集与发布循环，直到 ROS 关闭。
        Run the acquisition and publishing loop until ROS shuts down.
        """
        self.configure_device()
        try:
            while not rospy.is_shutdown():
                read_started = time.monotonic()
                snapshot = self.read_snapshot()
                read_sec = time.monotonic() - read_started
                publish_started = time.monotonic()
                self.publish_imu(snapshot)
                publish_sec = time.monotonic() - publish_started
                self.print_snapshot(snapshot)
                self.report_diagnostics(read_sec, publish_sec)
                if self.loop_sleep_sec > 0.0:
                    rospy.sleep(self.loop_sleep_sec)
        finally:
            if self.imu is not None:
                self.imu.close()


def main():
    """
    初始化 ROS、运行 IMU 节点，并在退出时释放资源。
    Initialize ROS, run the IMU node, and release resources on exit.
    """
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass
    rospy.init_node("imu_iic_node")
    try:
        node = IMUIICNode()
        node.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logerr("imu_iic_node failed: %s", exc)
        raise
    finally:
        rospy.shutdown_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
