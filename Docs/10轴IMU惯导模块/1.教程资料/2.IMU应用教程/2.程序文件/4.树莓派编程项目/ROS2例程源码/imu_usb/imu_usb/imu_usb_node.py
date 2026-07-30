#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
ROS 2 USB IMU driver and publisher.

ROS 2 USB IMU 驱动与发布节点。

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

import serial  # Serial transport dependency (串口传输依赖)
import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
import tf2_ros
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu


_ROS2_TF_BROADCASTER = tf2_ros.TransformBroadcaster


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


class IMUSerialHost:
    """
    USB serial protocol host for IMU configuration and report decoding.
    
    IMU USB 串行协议主机，负责设备配置和上报数据解析。
    """
    REPORT_HEAD_1 = 0x55
    REPORT_HEAD_2 = 0x55
    CONFIG_HEAD_1 = 0x55
    CONFIG_HEAD_2 = 0xAF
    RX_BUFFER_LIMIT = 512
    UART_READ_CHUNK = 64

    FRAME_ATTITUDE = 0x01
    FRAME_QUATERNION = 0x02
    FRAME_ACC_GYRO = 0x03
    FRAME_MAG = 0x04
    FRAME_BARO = 0x05

    CMD_SAVE = 0x00
    CMD_SENCAL = 0x01
    CMD_SENSTA = 0x02
    CMD_GYROFSR = 0x03
    CMD_ACCFSR = 0x04
    CMD_GYROBW = 0x05
    CMD_ACCBW = 0x06
    CMD_BAUD = 0x07
    CMD_RETURNSET = 0x08
    CMD_RETURNSET2 = 0x09
    CMD_RETURNRATE = 0x0A
    CMD_ALG = 0x0B
    CMD_ASM = 0x0C
    CMD_GAUCAL = 0x0D
    CMD_BAUCAL = 0x0E
    CMD_REPORTCTRL = 0x0F
    CMD_RESET = 0x7F

    ACC_RANGE_MAP = {"2G": 0x00, "4G": 0x01, "8G": 0x02, "16G": 0x03}
    ACC_LSB_PER_G = {0x00: 16384.0, 0x01: 8192.0, 0x02: 4096.0, 0x03: 2048.0}

    GYRO_RANGE_MAP = {"256dps": 0x00, "512dps": 0x01, "1024dps": 0x02, "2048dps": 0x03}
    GYRO_LSB_PER_DPS = {0x00: 128.0, 0x01: 64.0, 0x02: 32.0, 0x03: 16.0}

    ACC_BW_MAP = {"23.9Hz": 0x00, "32.6Hz": 0x01, "48.3Hz": 0x02, "119.9Hz": 0x03}
    GYRO_BW_MAP = {"23.9Hz": 0x00, "32.6Hz": 0x01, "48.3Hz": 0x02, "119.9Hz": 0x03}

    BAUD_MAP = {
        921600: 0x00,
        460800: 0x01,
        256000: 0x02,
        230400: 0x03,
        115200: 0x04,
        57600: 0x05,
        38400: 0x06,
        19200: 0x07,
        9600: 0x08,
        4800: 0x09,
        2400: 0x0A,
    }

    RETURN_RATE_MAP = {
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

    REPORT_FLAGS_BY_DEVICE = {
        "6axis": 0x07,
        "9axis": 0x0F,
        "10axis": 0x1F,
    }

    REPORT_FLAG_MAP = {
        "attitude": 0x01,
        "quaternion": 0x02,
        "acc_gyro": 0x04,
        "mag": 0x08,
        "baro": 0x10,
        "port": 0x20,
        "alarm": 0x40,
    }

    ALG_MAP = {"6axis": 0x00, "9axis": 0x01}

    def __init__(
        self,
        port="/dev/ttyUSB0",
        baudrate=115200,
        device_type="10axis",
        acc_range="4G",
        gyro_range="1024dps",
    ):
        """
        处理 init 操作。
        Handle the init operation.
        
        Args:
                port: Input value for port. (port 的输入值。)
                baudrate: Input value for baudrate. (baudrate 的输入值。)
                device_type: Input value for device_type. (device_type 的输入值。)
                acc_range: Input value for acc_range. (acc_range 的输入值。)
                gyro_range: Input value for gyro_range. (gyro_range 的输入值。)
        """
        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=0.5,
            write_timeout=0.5,
        )
        self.device_type = self._normalize_device_type(device_type)
        self.acc_code = self._option_code(acc_range, self.ACC_RANGE_MAP, "acc_range")
        self.gyro_code = self._option_code(gyro_range, self.GYRO_RANGE_MAP, "gyro_range")
        self.buffer = bytearray()
        self.latest = {}
        self.auto_report_enabled = True
        self._config_session_depth = 0
        self._config_session_restore_report = False
        self._cache_attitude = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self._cache_quaternion = {"q0": 1.0, "q1": 0.0, "q2": 0.0, "q3": 0.0}
        self._cache_acc_gyro = {
            "ax": 0.0, "ay": 0.0, "az": 0.0,
            "gx": 0.0, "gy": 0.0, "gz": 0.0,
            "gyro_temperature_c": 0.0,
        }
        self._cache_mag = {"mx": 0, "my": 0, "mz": 0}
        self._cache_baro = {
            "pressure_pa": 0, "pressure_hpa": 0.0,
            "altitude_cm": 0, "altitude_m": 0.0,
            "baro_temperature_c": 0.0,
        }

    @staticmethod
    def _ticks_ms():
        """
        处理 ticks ms 操作。
        Handle the ticks ms operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return int(time.time() * 1000)

    @staticmethod
    def _ticks_diff(now, start):
        """
        处理 ticks diff 操作。
        Handle the ticks diff operation.
        
        Args:
                now: Input value for now. (now 的输入值。)
                start: Input value for start. (start 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return now - start

    @staticmethod
    def _sleep_ms(ms):
        """
        处理 sleep ms 操作。
        Handle the sleep ms operation.
        
        Args:
                ms: Input value for ms. (ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        time.sleep(ms / 1000.0)

    @staticmethod
    def _checksum(data):
        """
        处理 checksum 操作。
        Handle the checksum operation.
        
        Args:
                data: Input value for data. (data 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return sum(bytearray(data)) & 0xFF

    @staticmethod
    def _normalize_key(value):
        """
        处理 normalize key 操作。
        Handle the normalize key operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return str(value).strip().lower().replace("_", "").replace("-", "")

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
        key = cls._normalize_key(value)
        aliases = {
            "6": "6axis",
            "6axis": "6axis",
            "9": "9axis",
            "9axis": "9axis",
            "10": "10axis",
            "10axis": "10axis",
        }
        if key not in aliases:
            raise ValueError("device_type must be 6axis, 9axis, or 10axis")
        return aliases[key]

    @classmethod
    def _option_code(cls, value, mapping, name):
        """
        处理 option code 操作。
        Handle the option code operation.
        
        Args:
                value: Input value for value. (value 的输入值。)
                mapping: Input value for mapping. (mapping 的输入值。)
                name: Input value for name. (name 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if isinstance(value, str):
            key = cls._normalize_key(value)
            for text, code in mapping.items():
                if cls._normalize_key(text) == key:
                    return code
        else:
            value = int(value)
            for code in mapping.values():
                if value == code:
                    return value
        raise ValueError("invalid {}".format(name))

    @staticmethod
    def _reverse_map(mapping):
        """
        处理 reverse map 操作。
        Handle the reverse map operation.
        
        Args:
                mapping: Input value for mapping. (mapping 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {code: text for text, code in mapping.items()}

    @staticmethod
    def _as_bytes(data):
        """
        处理 as bytes 操作。
        Handle the as bytes operation.
        
        Args:
                data: Input value for data. (data 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if data is None:
            return bytearray()
        if isinstance(data, int):
            return bytearray([data & 0xFF])
        return bytearray([(x & 0xFF) for x in data])

    @staticmethod
    def _angle(raw):
        """
        处理 angle 操作。
        Handle the angle operation.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return raw * 180.0 / 32768.0

    @staticmethod
    def _quat(raw):
        """
        处理 quat 操作。
        Handle the quat operation.
        
        Args:
                raw: Input value for raw. (raw 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return raw / 32768.0

    def supports_mag(self):
        """
        判断设备声明是否支持mag。
        Report whether the device declaration supports mag.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.device_type in ("9axis", "10axis")

    def supports_baro(self):
        """
        判断设备声明是否支持baro。
        Report whether the device declaration supports baro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.device_type == "10axis"

    def set_device_type(self, device_type):
        """
        设置device type。
        Set device type.
        
        Args:
                device_type: Input value for device_type. (device_type 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.device_type = self._normalize_device_type(device_type)

    def get_device_type(self):
        """
        读取device type。
        Read device type.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.device_type

    def default_report_flags(self):
        """
        处理 default report flags 操作。
        Handle the default report flags operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.REPORT_FLAGS_BY_DEVICE[self.device_type]

    def _feed_uart(self):
        """
        处理 feed uart 操作。
        Handle the feed uart operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        n = self._serial.in_waiting
        if n:
            if n > self.UART_READ_CHUNK:
                n = self.UART_READ_CHUNK
            data = self._serial.read(n)
            if data:
                self.buffer.extend(data)
                if len(self.buffer) > self.RX_BUFFER_LIMIT:
                    self.buffer = self.buffer[-self.RX_BUFFER_LIMIT:]

    def _drop_buffer_bytes(self, count):
        """
        处理 drop buffer bytes 操作。
        Handle the drop buffer bytes operation.
        
        Args:
                count: Input value for count. (count 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if count <= 0:
            return
        if count >= len(self.buffer):
            self.buffer = bytearray()
        else:
            self.buffer = bytearray(self.buffer[count:])

    def clear_rx_buffer(self, quiet_ms=5, timeout_ms=80):
        """
        清理rx buffer。
        Clear rx buffer.
        
        Args:
                quiet_ms: Input value for quiet_ms. (quiet_ms 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.buffer = bytearray()
        start = self._ticks_ms()
        last_rx = start
        while self._ticks_diff(self._ticks_ms(), start) < timeout_ms:
            n = self._serial.in_waiting
            if n:
                if n > self.UART_READ_CHUNK:
                    n = self.UART_READ_CHUNK
                self._serial.read(n)
                last_rx = self._ticks_ms()
                continue
            if self._ticks_diff(self._ticks_ms(), last_rx) >= quiet_ms:
                break
            self._sleep_ms(1)

    def _pop_frame_from_buffer(self, expected_kind=None):
        """
        处理 pop frame from buffer 操作。
        Handle the pop frame from buffer operation.
        
        Args:
                expected_kind: Input value for expected_kind. (expected_kind 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        while len(self.buffer) >= 2:
            if len(self.buffer) > self.RX_BUFFER_LIMIT:
                self.buffer = self.buffer[-self.RX_BUFFER_LIMIT:]
            if self.buffer[0] != 0x55:
                self._drop_buffer_bytes(1)
                continue

            second = self.buffer[1]
            if second == self.REPORT_HEAD_2:
                kind = "report"
            elif second == self.CONFIG_HEAD_2:
                kind = "config"
            else:
                self._drop_buffer_bytes(1)
                continue

            if len(self.buffer) < 4:
                return None

            data_len = self.buffer[3]
            frame_len = 5 + data_len
            if frame_len > self.RX_BUFFER_LIMIT:
                self._drop_buffer_bytes(1)
                continue
            if len(self.buffer) < frame_len:
                if len(self.buffer) >= self.RX_BUFFER_LIMIT:
                    self._drop_buffer_bytes(1)
                    continue
                return None

            raw = bytearray(self.buffer[:frame_len])
            self._drop_buffer_bytes(frame_len)

            if self._checksum(raw[:-1]) != raw[-1]:
                continue

            if expected_kind is not None and kind != expected_kind:
                continue

            return {
                "kind": kind,
                "id": raw[2],
                "length": data_len,
                "data": raw[4:-1],
                "checksum": raw[-1],
                "raw": raw,
            }
        return None

    def read_frame(self, timeout_ms=1000, expected_kind=None):
        """
        读取frame。
        Read frame.
        
        Args:
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
                expected_kind: Input value for expected_kind. (expected_kind 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        start = self._ticks_ms()
        while self._ticks_diff(self._ticks_ms(), start) < timeout_ms:
            self._feed_uart()
            frame = self._pop_frame_from_buffer(expected_kind)
            if frame is not None:
                return frame
            self._sleep_ms(1)
        return None

    def build_config_frame(self, cmd, data=None, read=False):
        """
        构建config frame。
        Build config frame.
        
        Args:
                cmd: Input value for cmd. (cmd 的输入值。)
                data: Input value for data. (data 的输入值。)
                read: Input value for read. (read 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        cmd = int(cmd) & 0xFF
        if read:
            cmd |= 0x80
            payload = b""
        else:
            payload = self._as_bytes(data)
        frame = bytearray([self.CONFIG_HEAD_1, self.CONFIG_HEAD_2, cmd, len(payload)])
        frame.extend(payload)
        frame.append(self._checksum(frame))
        return bytes(frame)

    def write_config(self, cmd, value, wait_response=True, timeout_ms=300):
        """
        处理 write config 操作。
        Handle the write config operation.
        
        Args:
                cmd: Input value for cmd. (cmd 的输入值。)
                value: Input value for value. (value 的输入值。)
                wait_response: Input value for wait_response. (wait_response 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        frame = self.build_config_frame(cmd, value, read=False)
        self._serial.write(frame)
        if not wait_response:
            return None
        return self.read_config_response(expected_id=cmd, timeout_ms=timeout_ms)

    def read_config(self, cmd, timeout_ms=300):
        """
        读取config。
        Read config.
        
        Args:
                cmd: Input value for cmd. (cmd 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        cmd = int(cmd) & 0xFF
        own_session = self._config_session_depth == 0
        if own_session:
            self.begin_config_session()
        frame = self.build_config_frame(cmd, read=True)
        self._serial.write(frame)
        response = self.read_config_response(expected_id=(cmd | 0x80), timeout_ms=timeout_ms)
        if own_session:
            self.end_config_session()
        return response

    def begin_config_session(self):
        """
        处理 begin config session 操作。
        Handle the begin config session operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if self._config_session_depth == 0:
            self._config_session_restore_report = self.auto_report_enabled
        self._config_session_depth += 1
        if self._config_session_depth == 1 and self._config_session_restore_report:
            self._set_auto_report_raw(False, wait_response=False)
            self._sleep_ms(20)
        self.clear_rx_buffer()

    def end_config_session(self):
        """
        处理 end config session 操作。
        Handle the end config session operation.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if self._config_session_depth == 0:
            return
        self._config_session_depth -= 1
        if self._config_session_depth != 0:
            return
        self.clear_rx_buffer()
        if self._config_session_restore_report:
            self._set_auto_report_raw(True, wait_response=False)
            self._sleep_ms(20)
            self.clear_rx_buffer()
        self._config_session_restore_report = False

    def read_config_u8(self, cmd, timeout_ms=300):
        """
        读取config u8。
        Read config u8.
        
        Args:
                cmd: Input value for cmd. (cmd 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        frame = self.read_config(cmd, timeout_ms=timeout_ms)
        if frame is None or frame["length"] < 1:
            return None
        return frame["data"][0]

    def _set_auto_report_raw(self, enabled=True, wait_response=True, timeout_ms=300):
        """
        处理 set auto report raw 操作。
        Handle the set auto report raw operation.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
                wait_response: Input value for wait_response. (wait_response 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if wait_response:
            self.clear_rx_buffer()
        frame = self.build_config_frame(self.CMD_REPORTCTRL, 0x01 if enabled else 0x00, read=False)
        self._serial.write(frame)
        self.auto_report_enabled = bool(enabled)
        if not wait_response:
            return None
        response = self.read_config_response(expected_id=self.CMD_REPORTCTRL, timeout_ms=timeout_ms)
        return response

    def read_config_response(self, expected_id=None, timeout_ms=300):
        """
        读取config response。
        Read config response.
        
        Args:
                expected_id: Input value for expected_id. (expected_id 的输入值。)
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        start = self._ticks_ms()
        while self._ticks_diff(self._ticks_ms(), start) < timeout_ms:
            frame = self.read_frame(timeout_ms=20, expected_kind="config")
            if frame is None:
                continue
            if expected_id is None or frame["id"] == (expected_id & 0xFF):
                return frame
        return None

    def configure_defaults(self, save=False):
        """
        处理 configure defaults 操作。
        Handle the configure defaults operation.
        
        Args:
                save: Input value for save. (save 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.set_acc_range("4G")
        self.set_acc_bandwidth("48.3Hz")
        self.set_gyro_range("1024dps")
        self.set_gyro_bandwidth("32.6Hz")
        self.set_return_rate("100Hz")
        self.set_report_flags(self.default_report_flags())
        self.set_auto_report(True)
        if save:
            self.save_config()

    def set_acc_range(self, value):
        """
        设置acc range。
        Set acc range.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.acc_code = self._option_code(value, self.ACC_RANGE_MAP, "acc_range")
        return self.write_config(self.CMD_ACCFSR, self.acc_code)

    def set_gyro_range(self, value):
        """
        设置gyro range。
        Set gyro range.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.gyro_code = self._option_code(value, self.GYRO_RANGE_MAP, "gyro_range")
        return self.write_config(self.CMD_GYROFSR, self.gyro_code)

    def set_acc_bandwidth(self, value):
        """
        设置acc bandwidth。
        Set acc bandwidth.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_ACCBW, self._option_code(value, self.ACC_BW_MAP, "acc_bandwidth"))

    def set_gyro_bandwidth(self, value):
        """
        设置gyro bandwidth。
        Set gyro bandwidth.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_GYROBW, self._option_code(value, self.GYRO_BW_MAP, "gyro_bandwidth"))

    def set_return_rate(self, value):
        """
        设置return rate。
        Set return rate.
        
        Args:
                value: Input value for value. (value 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_RETURNRATE, self._option_code(value, self.RETURN_RATE_MAP, "return_rate"))

    def set_report_flags(self, flags):
        """
        设置report flags。
        Set report flags.
        
        Args:
                flags: Input value for flags. (flags 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_RETURNSET, int(flags) & 0xFF)

    def set_auto_report(self, enabled=True):
        """
        设置auto report。
        Set auto report.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self._set_auto_report_raw(enabled)

    def get_acc_range(self):
        """
        读取acc range。
        Read acc range.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_ACCFSR)
        if value is None:
            return None
        self.acc_code = value
        return self._reverse_map(self.ACC_RANGE_MAP).get(value, value)

    def get_gyro_range(self):
        """
        读取gyro range。
        Read gyro range.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_GYROFSR)
        if value is None:
            return None
        self.gyro_code = value
        return self._reverse_map(self.GYRO_RANGE_MAP).get(value, value)

    def get_acc_bandwidth(self):
        """
        读取acc bandwidth。
        Read acc bandwidth.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_ACCBW)
        if value is None:
            return None
        return self._reverse_map(self.ACC_BW_MAP).get(value, value)

    def get_gyro_bandwidth(self):
        """
        读取gyro bandwidth。
        Read gyro bandwidth.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_GYROBW)
        if value is None:
            return None
        return self._reverse_map(self.GYRO_BW_MAP).get(value, value)

    def get_return_rate(self):
        """
        读取return rate。
        Read return rate.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_RETURNRATE)
        if value is None:
            return None
        return self._reverse_map(self.RETURN_RATE_MAP).get(value, value)

    def get_baud_rate(self):
        """
        读取baud rate。
        Read baud rate.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_BAUD)
        if value is None:
            return None
        return self._reverse_map(self.BAUD_MAP).get(value, value)

    def get_report_flags(self):
        """
        读取report flags。
        Read report flags.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.read_config_u8(self.CMD_RETURNSET)

    def get_report_content(self):
        """
        读取report content。
        Read report content.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        flags = self.get_report_flags()
        if flags is None:
            return None
        result = {"raw": flags}
        for name, mask in self.REPORT_FLAG_MAP.items():
            result[name] = bool(flags & mask)
        return result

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
        response = self.write_config(self.CMD_ALG, self._option_code(value, self.ALG_MAP, "algorithm"))
        if not verify:
            return response
        return self.get_algorithm()

    def get_algorithm(self):
        """
        读取algorithm。
        Read algorithm.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_ALG)
        if value is None:
            return None
        return self._reverse_map(self.ALG_MAP).get(value, value)

    def set_gyro_auto_calibration(self, enabled):
        """
        设置gyro auto calibration。
        Set gyro auto calibration.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_GAUCAL, 0x01 if enabled else 0x00)

    def get_gyro_auto_calibration(self):
        """
        读取gyro auto calibration。
        Read gyro auto calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_GAUCAL)
        if value is None:
            return None
        return bool(value)

    def set_baro_auto_calibration(self, enabled):
        """
        设置baro auto calibration。
        Set baro auto calibration.
        
        Args:
                enabled: Input value for enabled. (enabled 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_BAUCAL, 0x01 if enabled else 0x00)

    def get_baro_auto_calibration(self):
        """
        读取baro auto calibration。
        Read baro auto calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        value = self.read_config_u8(self.CMD_BAUCAL)
        if value is None:
            return None
        return bool(value)

    def read_all_config(self):
        """
        读取all config。
        Read all config.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        self.begin_config_session()
        try:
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
        finally:
            self.end_config_session()

    def save_config(self):
        """
        保存config。
        Save config.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_SAVE, 0x00, timeout_ms=1000)

    def restore_default_config(self):
        """
        恢复default config。
        Restore default config.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_RESET, 0x00, timeout_ms=1000)

    def start_gyro_calibration(self):
        """
        启动gyro calibration。
        Start gyro calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_SENCAL, 0x00, timeout_ms=1200)

    def start_mag_calibration(self):
        """
        启动mag calibration。
        Start mag calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_SENCAL, 0x01, timeout_ms=1200)

    def start_baro_zero_calibration(self):
        """
        启动baro zero calibration。
        Start baro zero calibration.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return self.write_config(self.CMD_SENCAL, 0x02, timeout_ms=1200)

    def read_sensor_cal_status(self):
        """
        读取sensor cal status。
        Read sensor cal status.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        frame = self.read_config(self.CMD_SENSTA)
        if frame is None or frame["length"] < 1:
            return None
        value = frame["data"][0]
        return {
            "raw": value,
            "baro": bool(value & 0x01),
            "mag": bool(value & 0x02),
            "gyro": bool(value & 0x04),
            "acc": bool(value & 0x08),
        }

    def parse_report(self, frame):
        """
        解析一帧协议上报，并更新对应数据缓存。
        Decode one protocol report and update the corresponding data cache.
        
        Args:
                frame: Input value for frame. (frame 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        frame_id = frame["id"]
        data = frame["data"]

        if frame_id == self.FRAME_ATTITUDE and len(data) == 6:
            roll_raw, pitch_raw, yaw_raw = struct.unpack("<hhh", data)
            self._cache_attitude = {
                "roll": self._angle(roll_raw),
                "pitch": self._angle(pitch_raw),
                "yaw": self._angle(yaw_raw),
            }
            return {
                "type": "attitude",
                "roll": self._angle(roll_raw),
                "pitch": self._angle(pitch_raw),
                "yaw": self._angle(yaw_raw),
                "roll_raw": roll_raw,
                "pitch_raw": pitch_raw,
                "yaw_raw": yaw_raw,
            }

        if frame_id == self.FRAME_QUATERNION and len(data) == 8:
            q0_raw, q1_raw, q2_raw, q3_raw = struct.unpack("<hhhh", data)
            self._cache_quaternion = {
                "q0": self._quat(q0_raw),
                "q1": self._quat(q1_raw),
                "q2": self._quat(q2_raw),
                "q3": self._quat(q3_raw),
            }
            return {
                "type": "quaternion",
                "q0": self._quat(q0_raw),
                "q1": self._quat(q1_raw),
                "q2": self._quat(q2_raw),
                "q3": self._quat(q3_raw),
                "q0_raw": q0_raw,
                "q1_raw": q1_raw,
                "q2_raw": q2_raw,
                "q3_raw": q3_raw,
            }

        if frame_id == self.FRAME_ACC_GYRO and len(data) == 14:
            ax, ay, az, gx, gy, gz, temp = struct.unpack("<hhhhhhh", data)
            acc_lsb = self.ACC_LSB_PER_G[self.acc_code]
            gyro_lsb = self.GYRO_LSB_PER_DPS[self.gyro_code]
            self._cache_acc_gyro = {
                "ax": ax / acc_lsb,
                "ay": ay / acc_lsb,
                "az": az / acc_lsb,
                "gx": gx / gyro_lsb,
                "gy": gy / gyro_lsb,
                "gz": gz / gyro_lsb,
                "gyro_temperature_c": temp / 256.0,
            }
            return {
                "type": "acc_gyro",
                "ax_lsb": ax,
                "ay_lsb": ay,
                "az_lsb": az,
                "gx_lsb": gx,
                "gy_lsb": gy,
                "gz_lsb": gz,
                "gyro_temperature_raw": temp,
                "ax_g": ax / acc_lsb,
                "ay_g": ay / acc_lsb,
                "az_g": az / acc_lsb,
                "gx_dps": gx / gyro_lsb,
                "gy_dps": gy / gyro_lsb,
                "gz_dps": gz / gyro_lsb,
                "gyro_temperature_c": temp / 256.0,
            }

        if frame_id == self.FRAME_MAG and len(data) == 6:
            mx, my, mz = struct.unpack("<hhh", data)
            self._cache_mag = {"mx": mx, "my": my, "mz": mz}
            return {
                "type": "mag",
                "mx": mx,
                "my": my,
                "mz": mz,
            }

        if frame_id == self.FRAME_BARO and len(data) == 10:
            pressure_pa, altitude_cm, temperature = struct.unpack("<iih", data)
            self._cache_baro = {
                "pressure_pa": pressure_pa,
                "pressure_hpa": pressure_pa / 100.0,
                "altitude_cm": altitude_cm,
                "altitude_m": altitude_cm / 100.0,
                "baro_temperature_c": temperature / 100.0,
            }
            return {
                "type": "baro",
                "pressure_pa": pressure_pa,
                "pressure_hpa": pressure_pa / 100.0,
                "altitude_cm": altitude_cm,
                "altitude_m": altitude_cm / 100.0,
                "baro_temperature_raw": temperature,
                "baro_temperature_c": temperature / 100.0,
            }

        return {
            "type": "unknown",
            "id": frame_id,
            "length": len(data),
            "data": data,
        }

    def read_report(self, timeout_ms=1000):
        """
        读取report。
        Read report.
        
        Args:
                timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        frame = self.read_frame(timeout_ms=timeout_ms, expected_kind="report")
        if frame is None:
            return None
        report = self.parse_report(frame)
        self.latest[report["type"]] = report
        return report

    def read_reports(self, duration_ms=1000, print_result=True):
        """
        读取reports。
        Read reports.
        
        Args:
                duration_ms: Input value for duration_ms. (duration_ms 的输入值。)
                print_result: Input value for print_result. (print_result 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        start = self._ticks_ms()
        reports = []
        while self._ticks_diff(self._ticks_ms(), start) < duration_ms:
            report = self.read_report(timeout_ms=20)
            if report is None:
                continue
            reports.append(report)
            if print_result:
                print(report)
        return reports

    # Cached sensor accessors shared with the I2C API
    # 与 I2C API 保持一致的传感器缓存读取接口
    # Cached sensor accessors shared with the I2C API.

    def read_attitude(self):
        """
        读取attitude。
        Read attitude.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {
            "roll": self._cache_attitude["roll"],
            "pitch": self._cache_attitude["pitch"],
            "yaw": self._cache_attitude["yaw"],
        }

    def read_quaternion(self):
        """
        读取quaternion。
        Read quaternion.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {
            "q0": self._cache_quaternion["q0"],
            "q1": self._cache_quaternion["q1"],
            "q2": self._cache_quaternion["q2"],
            "q3": self._cache_quaternion["q3"],
        }

    def read_acc_gyro(self):
        """
        读取acc gyro。
        Read acc gyro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        return {
            "ax": self._cache_acc_gyro["ax"],
            "ay": self._cache_acc_gyro["ay"],
            "az": self._cache_acc_gyro["az"],
            "gx": self._cache_acc_gyro["gx"],
            "gy": self._cache_acc_gyro["gy"],
            "gz": self._cache_acc_gyro["gz"],
            "gyro_temperature_c": self._cache_acc_gyro["gyro_temperature_c"],
        }

    def read_mag(self):
        """
        读取mag。
        Read mag.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.supports_mag():
            raise RuntimeError("current device_type does not support magnetometer data")
        return {
            "mx": self._cache_mag["mx"],
            "my": self._cache_mag["my"],
            "mz": self._cache_mag["mz"],
        }

    def read_baro(self):
        """
        读取baro。
        Read baro.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not self.supports_baro():
            raise RuntimeError("current device_type does not support barometer data")
        return {
            "pressure_hpa": self._cache_baro["pressure_hpa"],
            "altitude_m": self._cache_baro["altitude_m"],
            "temperature_c": self._cache_baro["baro_temperature_c"],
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

    def close(self):
        """
        关闭设备连接operation。
        Close the device connection operation.
        """
        if self._serial.is_open:
            self._serial.close()


def _wait_for_report_types(imu, types, timeout_ms=2000):
    """
    处理 wait for report types 操作。
    Handle the wait for report types operation.
    
    Args:
            imu: Input value for imu. (imu 的输入值。)
            types: Input value for types. (types 的输入值。)
            timeout_ms: Input value for timeout_ms. (timeout_ms 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    start = int(time.time() * 1000)
    while int(time.time() * 1000) - start < timeout_ms:
        imu.read_report(timeout_ms=50)
        if all(t in imu.latest for t in types):
            return True
    return False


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
    if isinstance(value, str):
        value = [item for item in value.replace(",", " ").split() if item]
    result = [float(item) for item in value]
    if len(result) != length:
        raise ValueError("parameter {} must contain {} values".format(name, length))
    return result


def _validate_option(value, mapping, name):
    """
    处理 validate option 操作。
    Handle the validate option operation.
    
    Args:
            value: Input value for value. (value 的输入值。)
            mapping: Input value for mapping. (mapping 的输入值。)
            name: Input value for name. (name 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    IMUSerialHost._option_code(value, mapping, name)
    return value


def _normalize_quaternion(q):
    """
    处理 normalize quaternion 操作。
    Handle the normalize quaternion operation.
    
    Args:
            q: Input value for q. (q 的输入值。)
    
    Returns:
            Operation result when applicable. (适用时返回操作结果。)
    """
    norm = math.sqrt(q["q0"] * q["q0"] + q["q1"] * q["q1"] +
                     q["q2"] * q["q2"] + q["q3"] * q["q3"])
    if norm <= 1e-6:
        return {"q0": 1.0, "q1": 0.0, "q2": 0.0, "q3": 0.0}
    return {
        "q0": q["q0"] / norm,
        "q1": q["q1"] / norm,
        "q2": q["q2"] / norm,
        "q3": q["q3"] / norm,
    }


class IMUUSBNode(object):
    """
    配置 USB IMU 并发布运动数据的 ROS 节点。
    ROS node that configures a USB IMU and publishes motion data.
    """
    def __init__(self):
        """
        处理 init 操作。
        Handle the init operation.
        """
        self.port = _get_param("port", "/dev/imu_usb")
        self.baudrate = int(_get_param("baudrate", 115200))
        self.device_type = IMUSerialHost._normalize_device_type(_get_param("device_type", "10axis"))
        self.acc_range = _validate_option(_get_param("acc_range", "4G"), IMUSerialHost.ACC_RANGE_MAP, "acc_range")
        self.acc_bandwidth = _validate_option(_get_param("acc_bandwidth", "48.3Hz"), IMUSerialHost.ACC_BW_MAP, "acc_bandwidth")
        self.gyro_range = _validate_option(_get_param("gyro_range", "1024dps"), IMUSerialHost.GYRO_RANGE_MAP, "gyro_range")
        self.gyro_bandwidth = _validate_option(_get_param("gyro_bandwidth", "32.6Hz"), IMUSerialHost.GYRO_BW_MAP, "gyro_bandwidth")
        self.return_rate = _validate_option(_get_param("return_rate", "100Hz"), IMUSerialHost.RETURN_RATE_MAP, "return_rate")
        self.algorithm = _validate_option(_get_param("algorithm", "9axis"), IMUSerialHost.ALG_MAP, "algorithm")
        self.gyro_auto_calibration = _get_bool_param("gyro_auto_calibration", True)
        self.baro_auto_calibration = _get_bool_param("baro_auto_calibration", True)
        self.start_gyro_calibration = _get_bool_param("start_gyro_calibration", False)
        self.start_mag_calibration = _get_bool_param("start_mag_calibration", False)
        self.start_baro_zero_calibration = _get_bool_param("start_baro_zero_calibration", False)
        self.auto_report = _get_bool_param("auto_report", True)
        self.save_config = _get_bool_param("save_config", False)
        self.report_flags_mode = str(_get_param("report_flags_mode", "default_by_device")).strip()
        report_flags_param = _get_param("report_flags", 0)
        self.report_flags = int(report_flags_param, 0) if isinstance(report_flags_param, str) else int(report_flags_param)
        self.publish_topic = _get_param("publish_topic", "/imu/data_raw")
        self.frame_id = _get_param("frame_id", "imu_link")
        self.publish_tf = _get_bool_param("publish_tf", True)
        self.tf_parent_frame = _get_param("tf_parent_frame", "world")
        self.read_timeout_ms = int(_get_param("read_timeout_ms", 10))
        self.init_timeout_ms = int(_get_param("init_timeout_ms", 3000))
        self.refresh_window_ms = int(_get_param("refresh_window_ms", 10))
        self.device_info_settle_sec = float(_get_param("device_info_settle_sec", 1.0))
        self.config_settle_sec = float(_get_param("config_settle_sec", 1.0))
        self.readback_settle_sec = float(_get_param("readback_settle_sec", 1.0))
        self.publish_rate_limit = float(_get_param("publish_rate_limit", 0.0))
        self.print_data = _get_bool_param("print_data", True)
        self.print_interval_sec = float(_get_param("print_interval_sec", 0.5))
        self.loop_sleep_sec = float(_get_param("loop_sleep_sec", 0.0))
        self.diagnostics = _get_bool_param("diagnostics", True)
        self.diagnostic_interval_sec = float(_get_param("diagnostic_interval_sec", 2.0))
        self.gravity = float(_get_param("gravity", 9.80665))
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
        # Track optional sensors from received frames instead of trusting the declaration alone.
        # 根据实际收到的帧记录可选传感器，不仅依赖 device_type 声明。
        # Track optional sensors from received frames instead of trusting the device_type declaration alone.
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
        self.imu = IMUSerialHost(
            port=self.port,
            baudrate=self.baudrate,
            device_type=self.device_type,
            acc_range=self.acc_range,
            gyro_range=self.gyro_range,
        )

        rospy.loginfo("IMU USB connected: port=%s baudrate=%s device_type=%s",
                      self.port, self.baudrate, self.imu.get_device_type())
        print("-" * 40)
        print("-- 设备规格 / Device specification --")
        print(self.imu.get_device_type())
        if self.device_info_settle_sec > 0.0:
            rospy.sleep(self.device_info_settle_sec)

        print("\n-- 设置传感器配置 / Sensor configuration --")
        self.imu.set_acc_range(self.acc_range)
        self.imu.set_acc_bandwidth(self.acc_bandwidth)
        self.imu.set_gyro_range(self.gyro_range)
        self.imu.set_gyro_bandwidth(self.gyro_bandwidth)
        self.imu.set_return_rate(self.return_rate)

        if self.report_flags_mode == "default_by_device":
            report_flags = self.imu.default_report_flags()
        elif self.report_flags_mode == "explicit":
            report_flags = self.report_flags & 0xFF
        else:
            raise ValueError("report_flags_mode must be default_by_device or explicit")
        self.imu.set_report_flags(report_flags)
        self.imu.set_auto_report(self.auto_report)
        self.imu.set_algorithm(self.algorithm)
        self.imu.set_gyro_auto_calibration(self.gyro_auto_calibration)
        if self.imu.supports_baro():
            self.imu.set_baro_auto_calibration(self.baro_auto_calibration)

        if self.start_gyro_calibration:
            self.imu.start_gyro_calibration()
        if self.start_mag_calibration:
            if self.imu.supports_mag():
                self.imu.start_mag_calibration()
        if self.start_baro_zero_calibration:
            if self.imu.supports_baro():
                self.imu.start_baro_zero_calibration()

        if self.save_config:
            rospy.loginfo("Saving IMU configuration to device flash")
            self.imu.save_config()

        print("设置完成 / Setup complete")
        rospy.loginfo("IMU setup complete; waiting %.3f seconds for device data to settle", self.config_settle_sec)
        if self.config_settle_sec > 0.0:
            rospy.sleep(self.config_settle_sec)

        if self.auto_report:
            print("-- 等待初始化 / Waiting for initialization --")
            expected_types = self.expected_report_types(report_flags)
            initialized = _wait_for_report_types(self.imu, expected_types, timeout_ms=self.init_timeout_ms)
            self.available_mag = "mag" in self.imu.latest
            self.available_baro = "baro" in self.imu.latest
            missing_types = [item for item in ("mag", "baro")
                             if item in expected_types and item not in self.imu.latest]
            if missing_types:
                rospy.logwarn("device_type=%s expects %s data, but no matching report was received",
                              self.device_type, ", ".join(missing_types))
            if not initialized:
                print("警告：未能在 {:.0f} 秒内收到全部数据帧，将使用已收到的数据 / WARNING: Not all data frames arrived within {:.0f} seconds; using received data".format(
                    self.init_timeout_ms / 1000.0))
                rospy.logwarn("Timed out waiting for initial IMU reports; publishing cached values as reports arrive")
            print("数据初始化完成 / Data initialization complete")
        else:
            rospy.logwarn("auto_report is disabled; the node will not receive live report frames")

        print("-- 读取配置 / Reading configuration --")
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
        print("\n-- 读取实时数据 / Reading real-time data --")

    def expected_report_types(self, report_flags):
        """
        生成 USB 初始化阶段期望收到的上报帧集合。
        Build the set of report frames expected during USB initialization.
        
        Args:
                report_flags: Input value for report_flags. (report_flags 的输入值。)
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        expected_types = []
        for report_type in ("attitude", "quaternion", "acc_gyro"):
            if report_flags & IMUSerialHost.REPORT_FLAG_MAP[report_type]:
                expected_types.append(report_type)
        if self.imu.supports_mag() and report_flags & IMUSerialHost.REPORT_FLAG_MAP["mag"]:
            expected_types.append("mag")
        if self.imu.supports_baro() and report_flags & IMUSerialHost.REPORT_FLAG_MAP["baro"]:
            expected_types.append("baro")
        return expected_types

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

    def publish_imu(self):
        """
        发布当前运动数据及可选 TF 变换。
        Publish the current motion sample and optional TF transform.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        if not rclpy.ok():
            return
        stamp = rospy.Time.now()
        if not self.should_publish(stamp):
            return

        quaternion = self.imu.read_quaternion()
        acc_gyro = self.imu.read_acc_gyro()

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

    def print_cached_data(self):
        """
        按配置间隔输出最新 USB 上报缓存。
        Print the latest USB report cache at the configured interval.
        
        Returns:
                Operation result when applicable. (适用时返回操作结果。)
        """
        stamp = rospy.Time.now()
        if not self.should_print(stamp):
            return

        attitude = self.imu.read_attitude()
        quaternion = self.imu.read_quaternion()
        acc_gyro = self.imu.read_acc_gyro()

        print("姿态角 / Attitude: roll={:.2f} pitch={:.2f} yaw={:.2f}".format(
            attitude["roll"], attitude["pitch"], attitude["yaw"]))
        print("四元数 / Quaternion: q0={:.4f} q1={:.4f} q2={:.4f} q3={:.4f}".format(
            quaternion["q0"], quaternion["q1"], quaternion["q2"], quaternion["q3"]))
        print("加速度 / Acceleration: ax={:.3f} ay={:.3f} az={:.3f}".format(
            acc_gyro["ax"], acc_gyro["ay"], acc_gyro["az"]))
        print("角速度 / Angular velocity: gx={:.3f} gy={:.3f} gz={:.3f}".format(
            acc_gyro["gx"], acc_gyro["gy"], acc_gyro["gz"]))

        if self.available_mag:
            mag = self.imu.read_mag()
            print("磁力计 / Magnetometer: mx={} my={} mz={}".format(
                mag["mx"], mag["my"], mag["mz"]))

        if self.available_baro:
            baro = self.imu.read_baro()
            print("气压 / Barometer: pressure={:.2f}hPa altitude={:.2f}m temperature={:.2f}C".format(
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
            "IMU USB diagnostics: loop=%.2fHz publish=%.2fHz "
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
                # Collect reports in a short window so enabled caches are refreshed before publishing.
                # 在短时间窗口内收集上报，发布前尽量刷新所有启用的缓存。
                # Collect reports in a short window so all enabled caches are refreshed before publishing.
                read_started = time.monotonic()
                start = int(time.time() * 1000)
                while (not rospy.is_shutdown() and
                       int(time.time() * 1000) - start < self.refresh_window_ms):
                    if self.imu.read_report(timeout_ms=self.read_timeout_ms) is None:
                        break
                read_sec = time.monotonic() - read_started
                publish_started = time.monotonic()
                self.publish_imu()
                publish_sec = time.monotonic() - publish_started
                self.print_cached_data()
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
    rospy.init_node("imu_usb_node")
    try:
        node = IMUUSBNode()
        node.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        rospy.logerr("imu_usb_node failed: %s", exc)
        raise
    finally:
        rospy.shutdown_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
