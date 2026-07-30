import struct
import time
import serial  # 串口核心库 / Serial communication library.


class IMUSerialHost:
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
        return int(time.time() * 1000)

    @staticmethod
    def _ticks_diff(now, start):
        return now - start

    @staticmethod
    def _sleep_ms(ms):
        time.sleep(ms / 1000.0)

    @staticmethod
    def _checksum(data):
        return sum(data) & 0xFF

    @staticmethod
    def _normalize_key(value):
        return str(value).strip().lower().replace("_", "").replace("-", "")

    @classmethod
    def _normalize_device_type(cls, value):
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
        return {code: text for text, code in mapping.items()}

    @staticmethod
    def _as_bytes(data):
        if data is None:
            return b""
        if isinstance(data, int):
            return bytes([data & 0xFF])
        return bytes([(x & 0xFF) for x in data])

    @staticmethod
    def _angle(raw):
        return raw * 180.0 / 32768.0

    @staticmethod
    def _quat(raw):
        return raw / 32768.0

    def supports_mag(self):
        return self.device_type in ("9axis", "10axis")

    def supports_baro(self):
        return self.device_type == "10axis"

    def set_device_type(self, device_type):
        self.device_type = self._normalize_device_type(device_type)

    def get_device_type(self):
        return self.device_type

    def default_report_flags(self):
        return self.REPORT_FLAGS_BY_DEVICE[self.device_type]

    def _feed_uart(self):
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
        if count <= 0:
            return
        if count >= len(self.buffer):
            self.buffer = bytearray()
        else:
            self.buffer = bytearray(self.buffer[count:])

    def clear_rx_buffer(self, quiet_ms=5, timeout_ms=80):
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

            raw = bytes(self.buffer[:frame_len])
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
        start = self._ticks_ms()
        while self._ticks_diff(self._ticks_ms(), start) < timeout_ms:
            self._feed_uart()
            frame = self._pop_frame_from_buffer(expected_kind)
            if frame is not None:
                return frame
            self._sleep_ms(1)
        return None

    def build_config_frame(self, cmd, data=None, read=False):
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
        frame = self.build_config_frame(cmd, value, read=False)
        self._serial.write(frame)
        if not wait_response:
            return None
        return self.read_config_response(expected_id=cmd, timeout_ms=timeout_ms)

    def read_config(self, cmd, timeout_ms=300):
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
        if self._config_session_depth == 0:
            self._config_session_restore_report = self.auto_report_enabled
        self._config_session_depth += 1
        if self._config_session_depth == 1 and self._config_session_restore_report:
            self._set_auto_report_raw(False, wait_response=False)
            self._sleep_ms(20)
        self.clear_rx_buffer()

    def end_config_session(self):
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
        frame = self.read_config(cmd, timeout_ms=timeout_ms)
        if frame is None or frame["length"] < 1:
            return None
        return frame["data"][0]

    def _set_auto_report_raw(self, enabled=True, wait_response=True, timeout_ms=300):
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
        start = self._ticks_ms()
        while self._ticks_diff(self._ticks_ms(), start) < timeout_ms:
            frame = self.read_frame(timeout_ms=20, expected_kind="config")
            if frame is None:
                continue
            if expected_id is None or frame["id"] == (expected_id & 0xFF):
                return frame
        return None

    def configure_defaults(self, save=False):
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
        self.acc_code = self._option_code(value, self.ACC_RANGE_MAP, "acc_range")
        return self.write_config(self.CMD_ACCFSR, self.acc_code)

    def set_gyro_range(self, value):
        self.gyro_code = self._option_code(value, self.GYRO_RANGE_MAP, "gyro_range")
        return self.write_config(self.CMD_GYROFSR, self.gyro_code)

    def set_acc_bandwidth(self, value):
        return self.write_config(self.CMD_ACCBW, self._option_code(value, self.ACC_BW_MAP, "acc_bandwidth"))

    def set_gyro_bandwidth(self, value):
        return self.write_config(self.CMD_GYROBW, self._option_code(value, self.GYRO_BW_MAP, "gyro_bandwidth"))

    def set_return_rate(self, value):
        return self.write_config(self.CMD_RETURNRATE, self._option_code(value, self.RETURN_RATE_MAP, "return_rate"))

    def set_report_flags(self, flags):
        return self.write_config(self.CMD_RETURNSET, int(flags) & 0xFF)

    def set_auto_report(self, enabled=True):
        return self._set_auto_report_raw(enabled)

    def get_acc_range(self):
        value = self.read_config_u8(self.CMD_ACCFSR)
        if value is None:
            return None
        self.acc_code = value
        return self._reverse_map(self.ACC_RANGE_MAP).get(value, value)

    def get_gyro_range(self):
        value = self.read_config_u8(self.CMD_GYROFSR)
        if value is None:
            return None
        self.gyro_code = value
        return self._reverse_map(self.GYRO_RANGE_MAP).get(value, value)

    def get_acc_bandwidth(self):
        value = self.read_config_u8(self.CMD_ACCBW)
        if value is None:
            return None
        return self._reverse_map(self.ACC_BW_MAP).get(value, value)

    def get_gyro_bandwidth(self):
        value = self.read_config_u8(self.CMD_GYROBW)
        if value is None:
            return None
        return self._reverse_map(self.GYRO_BW_MAP).get(value, value)

    def get_return_rate(self):
        value = self.read_config_u8(self.CMD_RETURNRATE)
        if value is None:
            return None
        return self._reverse_map(self.RETURN_RATE_MAP).get(value, value)

    def get_baud_rate(self):
        value = self.read_config_u8(self.CMD_BAUD)
        if value is None:
            return None
        return self._reverse_map(self.BAUD_MAP).get(value, value)

    def get_report_flags(self):
        return self.read_config_u8(self.CMD_RETURNSET)

    def get_report_content(self):
        flags = self.get_report_flags()
        if flags is None:
            return None
        result = {"raw": flags}
        for name, mask in self.REPORT_FLAG_MAP.items():
            result[name] = bool(flags & mask)
        return result

    def set_algorithm(self, value, verify=False):
        response = self.write_config(self.CMD_ALG, self._option_code(value, self.ALG_MAP, "algorithm"))
        if not verify:
            return response
        return self.get_algorithm()

    def get_algorithm(self):
        value = self.read_config_u8(self.CMD_ALG)
        if value is None:
            return None
        return self._reverse_map(self.ALG_MAP).get(value, value)

    def set_gyro_auto_calibration(self, enabled):
        return self.write_config(self.CMD_GAUCAL, 0x01 if enabled else 0x00)

    def get_gyro_auto_calibration(self):
        value = self.read_config_u8(self.CMD_GAUCAL)
        if value is None:
            return None
        return bool(value)

    def set_baro_auto_calibration(self, enabled):
        return self.write_config(self.CMD_BAUCAL, 0x01 if enabled else 0x00)

    def get_baro_auto_calibration(self):
        value = self.read_config_u8(self.CMD_BAUCAL)
        if value is None:
            return None
        return bool(value)

    def read_all_config(self):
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
        return self.write_config(self.CMD_SAVE, 0x00, timeout_ms=1000)

    def restore_default_config(self):
        return self.write_config(self.CMD_RESET, 0x00, timeout_ms=1000)

    def start_gyro_calibration(self):
        return self.write_config(self.CMD_SENCAL, 0x00, timeout_ms=1200)

    def start_mag_calibration(self):
        return self.write_config(self.CMD_SENCAL, 0x01, timeout_ms=1200)

    def start_baro_zero_calibration(self):
        return self.write_config(self.CMD_SENCAL, 0x02, timeout_ms=1200)

    def read_sensor_cal_status(self):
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
        frame = self.read_frame(timeout_ms=timeout_ms, expected_kind="report")
        if frame is None:
            return None
        report = self.parse_report(frame)
        self.latest[report["type"]] = report
        return report

    def read_reports(self, duration_ms=1000, print_result=True):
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

    # ==================== 缓存读取接口（与 IIC 版本一致）====================
    # 缓存读取接口（与 IIC 版本一致） / Cached sensor accessors shared with the IIC version.

    def read_attitude(self):
        return {
            "roll": self._cache_attitude["roll"],
            "pitch": self._cache_attitude["pitch"],
            "yaw": self._cache_attitude["yaw"],
        }

    def read_quaternion(self):
        return {
            "q0": self._cache_quaternion["q0"],
            "q1": self._cache_quaternion["q1"],
            "q2": self._cache_quaternion["q2"],
            "q3": self._cache_quaternion["q3"],
        }

    def read_acc_gyro(self):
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
        if not self.supports_mag():
            raise RuntimeError("current device_type does not support magnetometer data")
        return {
            "mx": self._cache_mag["mx"],
            "my": self._cache_mag["my"],
            "mz": self._cache_mag["mz"],
        }

    def read_baro(self):
        if not self.supports_baro():
            raise RuntimeError("current device_type does not support barometer data")
        return {
            "pressure_hpa": self._cache_baro["pressure_hpa"],
            "altitude_m": self._cache_baro["altitude_m"],
            "temperature_c": self._cache_baro["baro_temperature_c"],
        }

    def read_all(self):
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
        if self._serial.is_open:
            self._serial.close()


def _wait_for_report_types(imu, types, timeout_ms=2000):
    """持续读取自动上报帧，直到指定类型都至少收到过一帧，或超时。
    Continuously read automatic report frames until every requested type has been received at least once or the timeout expires.
    """
    start = int(time.time() * 1000)
    while int(time.time() * 1000) - start < timeout_ms:
        imu.read_report(timeout_ms=50)
        if all(t in imu.latest for t in types):
            return True
    return False


def main():
    # 1. 创建 IMU 对象。port 为串口设备路径。
    # 1. Create the IMU object. port is the serial-device path.
    #    IMU TX 接 USB 转 TTL 模块 RX，IMU RX 接模块 TX，GND 共地。
    # Connect IMU TX to the USB-to-TTL RX, IMU RX to TX, and connect GND.
    # 设备规格device_type可选："6axis"、"9axis"、"10axis"。
    # device_type accepts "6axis", "9axis", or "10axis".
    imu = IMUSerialHost(
        port="/dev/imu_usb",
        baudrate=115200,
        device_type="10axis",
    )

    print("-" * 40)
    print("-- 设备规格 / Device specification --")
    print(imu.get_device_type())
    time.sleep(1)

    print("\n-- 设置传感器配置 / Sensor configuration --")
    # 2. 设置传感器量程与带宽。
    # 2. Set sensor ranges and bandwidths.
    #    加速度量程可选："2G"、"4G"、"8G"、"16G"（也可用数值码 0x00..0x03）。
    # Supported accelerometer ranges are "2G", "4G", "8G", and "16G"; numeric codes 0x00..0x03 are also accepted.
    imu.set_acc_range("4G")
    #    加速度带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    # Supported accelerometer bandwidths are "23.9Hz", "32.6Hz", "48.3Hz", and "119.9Hz".
    imu.set_acc_bandwidth("48.3Hz")
    #    陀螺仪量程可选："256dps"、"512dps"、"1024dps"、"2048dps"。
    # Supported gyroscope ranges are "256dps", "512dps", "1024dps", and "2048dps".
    imu.set_gyro_range("1024dps")
    #    陀螺仪带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    # Supported gyroscope bandwidths are "23.9Hz", "32.6Hz", "48.3Hz", and "119.9Hz".
    imu.set_gyro_bandwidth("32.6Hz")

    # 3. 设置回传速率。
    # 3. Set the return rate.
    #    可选："250Hz"、"200Hz"、"125Hz"、"100Hz"、"50Hz"、"20Hz"、"10Hz"、"5Hz"、"2Hz"、"1Hz"。
    # Supported return rates are 250Hz, 200Hz, 125Hz, 100Hz, 50Hz, 20Hz, 10Hz, 5Hz, 2Hz, and 1Hz.
    imu.set_return_rate("100Hz")

    # 4. 设置自动上报内容并开启自动上报。
    # 4. Set automatic report content and enable automatic reporting.
    #    True 表示上报，False 表示不上报。按 device_type 启用默认上报位。
    # True enables reporting; False disables reporting. Default report bits are selected by device_type.
    imu.set_report_flags(imu.default_report_flags())
    imu.set_auto_report(True)

    # 5. 设置算法和自动校准。
    # 5. Set the attitude algorithm and automatic calibration.
    #    算法可选："6axis"、"9axis"。
    # Supported algorithms are "6axis" and "9axis".
    imu.set_algorithm("9axis")
    imu.set_gyro_auto_calibration(False)
    imu.set_baro_auto_calibration(False)

    # 6. 手动校准示例。按实际场景选择性调用。
    # 6. Manual calibration examples. Call them as required by the application.
    # imu.start_gyro_calibration()
    # imu.start_mag_calibration()
    # imu.start_baro_zero_calibration()

    # 7. 保存配置。掉电保存后，UART 上电波特率需要重新上电才生效。
    # 7. Save the configuration. The UART startup baud rate takes effect after a power cycle.
    #    不需要掉电保存时，可以不调用 save_config()。
    # When persistent storage is not required, save_config() may be omitted.
    # imu.save_config()
    print("设置完成 / Setup complete")
    time.sleep(1)

    # 8. 等待所有已启用的数据帧类型都至少收到一帧，避免初始值全是 0。
    # 8. Wait until every enabled report type has arrived once, avoiding all-zero initial values.
    print("-- 等待初始化 / Waiting for initialization --")
    expected_types = ["attitude", "quaternion", "acc_gyro"]
    if imu.supports_mag():
        expected_types.append("mag")
    if imu.supports_baro():
        expected_types.append("baro")
    if not _wait_for_report_types(imu, expected_types, timeout_ms=3000):
        print("警告：未能在 3 秒内收到全部数据帧，将使用已收到的数据 / WARNING: Not all data frames arrived within 3 seconds; using the data already received.")
    print("数据初始化完成 / Data initialization complete")

    # 9. 读取当前配置与校准状态。
    # 9. Read the current configuration and calibration status.
    print("-- 读取配置 / Reading configuration --")
    print("当前配置 / Current configuration:", imu.read_all_config())
    print("校准状态 / Calibration status:", imu.read_sensor_cal_status())
    time.sleep(1)

    # 10. 循环读取实时数据。
    # 10. Read real-time data in a loop.
    print("\n-- 读取实时数据 / Reading real-time data --")
    while True:
        # 在单个时间窗口内连续读取，刷新所有缓存。
        # Read continuously within one time window to refresh all caches.
        start = int(time.time() * 1000)
        while int(time.time() * 1000) - start < 100:
            if imu.read_report(timeout_ms=10) is None:
                break

        # 一次性输出当前所有缓存数据。
        # Print all current cached data at once.
        attitude = imu.read_attitude()
        quaternion = imu.read_quaternion()
        acc_gyro = imu.read_acc_gyro()
        print("姿态角 / Attitude: roll={:.2f} pitch={:.2f} yaw={:.2f}".format(
            attitude["roll"], attitude["pitch"], attitude["yaw"]))
        print("四元数 / Quaternion: q0={:.4f} q1={:.4f} q2={:.4f} q3={:.4f}".format(
            quaternion["q0"], quaternion["q1"], quaternion["q2"], quaternion["q3"]))
        print("加速度 / Acceleration: ax={:.3f} ay={:.3f} az={:.3f}".format(
            acc_gyro["ax"], acc_gyro["ay"], acc_gyro["az"]))
        print("角速度 / Angular velocity: gx={:.3f} gy={:.3f} gz={:.3f}".format(
            acc_gyro["gx"], acc_gyro["gy"], acc_gyro["gz"]))

        if imu.supports_mag():
            mag = imu.read_mag()
            print("磁力计 / Magnetometer: mx={} my={} mz={}".format(
                mag["mx"], mag["my"], mag["mz"]))

        if imu.supports_baro():
            baro = imu.read_baro()
            print("气压 / Barometer: pressure={:.2f}hPa altitude={:.2f}m temperature={:.2f}C".format(
                baro["pressure_hpa"], baro["altitude_m"], baro["temperature_c"]))

        print("-" * 40)
        time.sleep(0.5)


if __name__ == "__main__":
    main()
