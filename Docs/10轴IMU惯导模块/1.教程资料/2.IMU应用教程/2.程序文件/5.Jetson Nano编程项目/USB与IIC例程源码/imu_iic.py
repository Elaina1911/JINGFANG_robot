import time
import struct
import smbus2


class IMUIICHost:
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
        self._bus_id = bus_id
        self._address = address
        self._device_type = self._normalize_device_type(device_type)
        self._acc_fsr = acc_fsr
        self._gyro_fsr = gyro_fsr
        self._baud_rate_cache = int(baud_rate)
        self._return_rate_cache = self._DEFAULT_RETURN_RATE
        self._iic = smbus2.SMBus(self._bus_id)

    def _read(self, reg, length):
        data = self._iic.read_i2c_block_data(self._address, reg, length)
        return bytes(data)

    def _write(self, reg, data):
        payload = self._payload_bytes(data)
        return self._iic.write_i2c_block_data(self._address, reg, list(payload))

    def _read_stable(self, reg, length, retry_count=6, retry_delay_ms=2):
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
        return raw_value * 180.0 / 32768.0

    @staticmethod
    def _quat_from_raw(raw_value):
        return raw_value / 32768.0

    @staticmethod
    def _sleep_ms(delay_ms):
        time.sleep(delay_ms / 1000.0)

    @staticmethod
    def _u8(value, name="value"):
        value = int(value)
        if value < 0 or value > 0xFF:
            raise ValueError("{} must be in 0..255".format(name))
        return value

    @classmethod
    def _payload_bytes(cls, data):
        if isinstance(data, int):
            return bytes([cls._u8(data)])
        return bytes(cls._u8(value) for value in data)

    @classmethod
    def _config_register(cls, register):
        register = int(register) & 0xFF
        if register == cls._REG_RESET:
            return cls._IIC_CONFIG_RESET
        return register | cls._IIC_CONFIG_BASE

    @staticmethod
    def _normalized_key(value):
        return str(value).strip().lower()

    @classmethod
    def _normalize_device_type(cls, value):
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
        self._device_type = self._normalize_device_type(device_type)

    def get_device_type(self):
        return self._device_type

    def supports_mag(self):
        return self._device_type in ("9axis", "10axis")

    def supports_baro(self):
        return self._device_type == "10axis"

    def default_report_flags(self):
        return self._DEFAULT_REPORT_ENABLE_FLAGS_BY_DEVICE[self._device_type]

    @classmethod
    def _option_code(cls, value, mapping, reverse, name):
        if isinstance(value, str):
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
        return reverse.get(code, code)

    @classmethod
    def _baud_code(cls, value):
        if isinstance(value, str):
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
        max_rate_by_baud = {
            0x0A: 0x08,  # 2400，最高 2Hz / Maximum return rate at 2400 baud is 2Hz.
            0x09: 0x07,  # 4800，最高 5Hz / Maximum return rate at 4800 baud is 5Hz.
            0x08: 0x06,  # 9600，最高 10Hz / Maximum return rate at 9600 baud is 10Hz.
            0x07: 0x05,  # 19200，最高 20Hz / Maximum return rate at 19200 baud is 20Hz.
            0x06: 0x04,  # 38400，最高 50Hz / Maximum return rate at 38400 baud is 50Hz.
            0x05: 0x04,  # 57600，最高 50Hz / Maximum return rate at 57600 baud is 50Hz.
            0x04: 0x02,  # 115200，最高 125Hz / Maximum return rate at 115200 baud is 125Hz.
            0x03: 0x00,  # 230400，最高 250Hz / Maximum return rate at 230400 baud is 250Hz.
            0x02: 0x00,  # 256000，最高 250Hz / Maximum return rate at 256000 baud is 250Hz.
            0x01: 0x00,  # 460800，最高 250Hz / Maximum return rate at 460800 baud is 250Hz.
            0x00: 0x00,  # 921600，最高 250Hz / Maximum return rate at 921600 baud is 250Hz.
        }
        min_baud_by_rate = {
            0x00: 0x03,  # 250Hz，最低 230400 / Minimum baud rate for 250Hz is 230400.
            0x01: 0x03,  # 200Hz，最低 230400 / Minimum baud rate for 200Hz is 230400.
            0x02: 0x04,  # 125Hz，最低 115200 / Minimum baud rate for 125Hz is 115200.
            0x03: 0x04,  # 100Hz，最低 115200 / Minimum baud rate for 100Hz is 115200.
            0x04: 0x06,  # 50Hz，最低 38400 / Minimum baud rate for 50Hz is 38400.
            0x05: 0x07,  # 20Hz，最低 19200 / Minimum baud rate for 20Hz is 19200.
            0x06: 0x08,  # 10Hz，最低 9600 / Minimum baud rate for 10Hz is 9600.
            0x07: 0x09,  # 5Hz，最低 4800 / Minimum baud rate for 5Hz is 4800.
            0x08: 0x0A,  # 2Hz，最低 2400 / Minimum baud rate for 2Hz is 2400.
            0x09: 0x0A,  # 1Hz，最低 2400 / Minimum baud rate for 1Hz is 2400.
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
        """读取 I2C 配置寄存器的原始字节。
        Read raw bytes from an I2C configuration register.

        参数:
        Parameters:
            register: 配置寄存器地址，例如 _REG_ACCFSR、_REG_GYROFSR。
            register: configuration registeraddress, for example _REG_ACCFSR, _REG_GYROFSR.
            length: 读取字节数，默认 1。
            length: Number of bytes to read; default is 1.
        返回:
        Returns:
            bytes 类型的原始数据。
            Raw data as bytes.
        """
        return self._read(self._config_register(register), length)

    def read_config_u8(self, register):
        """读取 1 字节 I2C 配置寄存器。
        Read one byte from an I2C configuration register.

        参数:
        Parameters:
            register: 配置寄存器地址。
            register: configuration registeraddress.
        返回:
        Returns:
            0..255 的整数。
            An integer from 0 to 255.
        """
        data = self.read_config_register(register, 1)
        if not data:
            raise IOError("empty I2C config response for register 0x{:02X}".format(int(register) & 0xFF))
        return data[0]

    def write_config_register(self, register, data, verify=False, verify_delay_ms=10):
        """写入 I2C 配置寄存器。
        Write an I2C configuration register.

        参数:
        Parameters:
            register: 配置寄存器地址。
            register: configuration registeraddress.
            data: 要写入的整数或整数序列，每个值范围 0..255。
            data: Integer or integer sequence to write; each value must be in the range 0..255.
            verify: True 时写入后读回同长度数据；默认 False。
            verify: When True, read back to verify after writing; default is False.
            verify_delay_ms: verify=True 时写入后等待设备处理配置命令的时间，默认 10ms。
            verify_delay_ms: Delay after writing for the device to process the configuration command; default is 10ms.
        返回:
        Returns:
            verify=True 时返回读回的 bytes，否则返回 None。
            When verify=True, return the read-back bytes; otherwise return None.
        """
        self._write(self._config_register(register), data)
        if verify:
            self._sleep_ms(verify_delay_ms)
            return self.read_config_register(register, len(self._payload_bytes(data)))
        return None

    def write_config_u8(self, register, value, verify=False, verify_delay_ms=10):
        """写入 1 字节 I2C 配置寄存器。
        Write one byte to an I2C configuration register.

        参数:
        Parameters:
            register: 配置寄存器地址。
            register: configuration registeraddress.
            value: 要写入的数值，范围 0..255。
            value: Integer to write; valid range is 0..255.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
            verify_delay_ms: verify=True 时写入后等待设备处理配置命令的时间，默认 10ms。
            verify_delay_ms: Delay after writing for the device to process the configuration command; default is 10ms.
        """
        return self.write_config_register(register, [self._u8(value)], verify=verify, verify_delay_ms=verify_delay_ms)

    def save_config(self, verify=False):
        """保存当前设备配置到 Flash。
        Save the current device configuration to Flash.

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        注意:
        Note:
            UART 上电波特率需要保存并重新上电后才生效。
            The UART startup baud rate takes effect only after saving and power cycling.
        """
        return self.write_config_u8(self._REG_SAVE, 0x00, verify=verify)

    def restore_default_config(self, verify=False):
        """恢复设备运行时默认配置。
        Restore the device runtime defaults.

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        默认值:
        Defaults:
            加速度量程 4G，加速度带宽 48.3Hz，陀螺仪量程 1024dps，
            Accelerometer range 4G, accelerometer bandwidth 48.3Hz, and gyroscope range 1024dps,
            陀螺仪带宽 32.6Hz，UART 波特率 115200，回传速率 100Hz。
            gyroscope bandwidth 32.6Hz, UART baud rate 115200, and return rate 100Hz.
        注意:
        Note:
            如需掉电后保持默认配置，需要再调用 save_config()。
            Call save_config() if the defaults must persist after a power cycle.
        """
        response = self.write_config_u8(self._REG_RESET, 0x00, verify=verify)
        self._acc_fsr = self._ACC_FSR_VALUES[self._ACC_RANGE_MAP[self._DEFAULT_ACC_RANGE]]
        self._gyro_fsr = self._GYRO_FSR_VALUES[self._GYRO_RANGE_MAP[self._DEFAULT_GYRO_RANGE]]
        self._baud_rate_cache = int(self._DEFAULT_BAUD)
        self._return_rate_cache = self._DEFAULT_RETURN_RATE
        return response

    def reset_config(self, verify=False):
        """restore_default_config 的兼容别名。
        Compatibility alias for restore_default_config.

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.restore_default_config(verify=verify)

    def start_gyro_calibration(self, verify=False):
        """启动陀螺仪校准。
        Start gyroscopecalibration..

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_SENCAL, 0x00, verify=verify)

    def start_mag_calibration(self, verify=False):
        """启动磁力计校准。
        Start magnetometercalibration..

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_SENCAL, 0x01, verify=verify)

    def start_baro_zero_calibration(self, verify=False):
        """启动气压高度零点校准。
        Start barometer altitude-zero calibration.

        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_SENCAL, 0x02, verify=verify)

    def read_sensor_cal_status(self):
        """读取校准状态。
        Read calibrationstatus..

        返回:
        Returns:
            dict，包含 raw、gyro、mag、baro、acc。
            A dict containing raw, gyro, mag, baro, and acc.
            gyro/mag/baro/acc 为 True 表示对应校准状态位有效。
            A True value for gyro/mag/baro/acc means that the corresponding calibration flag is valid.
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
        """设置加速度量程。
        Set the accelerometer range.

        参数:
        Parameters:
            value: 可选 "2G"、"4G"、"8G"、"16G"，也可传数值码 0x00..0x03。
            value: Accepts 2G, 4G, 8G, or 16G; numeric code 0x00..0x03 is also accepted.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_acc_range("4G")
            imu.set_acc_range(0x01)
        """
        code = self._option_code(value, self._ACC_RANGE_MAP, self._ACC_RANGE_REVERSE, "acc range")
        response = self.write_config_u8(self._REG_ACCFSR, code, verify=verify)
        self._acc_fsr = self._ACC_FSR_VALUES[code]
        return response

    def set_acc_fsr(self, value, verify=False):
        """set_acc_range 的兼容别名。
        Compatibility alias for set_acc_range.

        参数:
        Parameters:
            value: 可选 "2G"、"4G"、"8G"、"16G"，也可传数值码 0x00..0x03。
            value: Accepts 2G, 4G, 8G, or 16G; numeric code 0x00..0x03 is also accepted.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.set_acc_range(value, verify=verify)

    def get_acc_range(self, raw=False):
        """读取加速度量程。
        Read the accelerometer range.

        参数:
        Parameters:
            raw: False 返回 "2G" 等文本；True 返回数值码。
            raw: False returns "2G"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_ACCFSR)
        return code if raw else self._option_text(code, self._ACC_RANGE_REVERSE)

    def get_acc_fsr(self, raw=False):
        """get_acc_range 的兼容别名。
        Compatibility alias for get_acc_range.

        参数:
        Parameters:
            raw: False 返回文本；True 返回数值码。
            raw: False returns text; True returns the numeric code.
        """
        return self.get_acc_range(raw=raw)

    def set_acc_bandwidth(self, value, verify=False):
        """设置加速度带宽。
        Set accelerationbandwidth..

        参数:
        Parameters:
            value: 可选 "23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"，
            value: optional "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
                兼容旧名称："218Hz"、"99Hz"、"45Hz"、"22Hz" 会分别映射到同一组数值码。
                Legacy names map to the same numeric codes.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_acc_bandwidth("48.3Hz")
            imu.set_acc_bw("32.6Hz")
        """
        code = self._option_code(value, self._ACC_BW_MAP, self._ACC_BW_REVERSE, "acc bandwidth")
        return self.write_config_u8(self._REG_ACCBW, code, verify=verify)

    def set_acc_bw(self, value, verify=False):
        """set_acc_bandwidth 的兼容别名。
        Compatibility alias for set_acc_bandwidth.

        参数:
        Parameters:
            value: 可选 "23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"，
            value: optional "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
                兼容旧名称："218Hz"、"99Hz"、"45Hz"、"22Hz" 会分别映射到同一组数值码。
                Legacy names map to the same numeric codes.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.set_acc_bandwidth(value, verify=verify)

    def get_acc_bandwidth(self, raw=False):
        """读取加速度带宽。
        Read accelerationbandwidth..

        参数:
        Parameters:
            raw: False 返回 "48.3Hz" 等文本；True 返回数值码。
            raw: False returns "48.3Hz"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_ACCBW)
        return code if raw else self._option_text(code, self._ACC_BW_REVERSE)

    def get_acc_bw(self, raw=False):
        """get_acc_bandwidth 的兼容别名。
        Compatibility alias for get_acc_bandwidth.

        参数:
        Parameters:
            raw: False 返回文本；True 返回数值码。
            raw: False returns text; True returns the numeric code.
        """
        return self.get_acc_bandwidth(raw=raw)

    def set_gyro_range(self, value, verify=False):
        """设置陀螺仪量程。
        Set the gyroscope range.

        参数:
        Parameters:
            value: 可选 "256dps"、"512dps"、"1024dps"、"2048dps"，
            value: optional "256dps", "512dps", "1024dps", "2048dps", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_gyro_range("1024dps")
            imu.set_gyro_range(0x02)
        """
        code = self._option_code(value, self._GYRO_RANGE_MAP, self._GYRO_RANGE_REVERSE, "gyro range")
        response = self.write_config_u8(self._REG_GYROFSR, code, verify=verify)
        self._gyro_fsr = self._GYRO_FSR_VALUES[code]
        return response

    def set_gyro_fsr(self, value, verify=False):
        """set_gyro_range 的兼容别名。
        Compatibility alias for set_gyro_range.

        参数:
        Parameters:
            value: 可选 "256dps"、"512dps"、"1024dps"、"2048dps"，
            value: optional "256dps", "512dps", "1024dps", "2048dps", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.set_gyro_range(value, verify=verify)

    def get_gyro_range(self, raw=False):
        """读取陀螺仪量程。
        Read the gyroscope range.

        参数:
        Parameters:
            raw: False 返回 "2048dps" 等文本；True 返回数值码。
            raw: False returns "2048dps"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_GYROFSR)
        return code if raw else self._option_text(code, self._GYRO_RANGE_REVERSE)

    def get_gyro_fsr(self, raw=False):
        """get_gyro_range 的兼容别名。
        Compatibility alias for get_gyro_range.

        参数:
        Parameters:
            raw: False 返回文本；True 返回数值码。
            raw: False returns text; True returns the numeric code.
        """
        return self.get_gyro_range(raw=raw)

    def set_gyro_bandwidth(self, value, verify=False):
        """设置陀螺仪带宽。
        Set gyroscopebandwidth..

        参数:
        Parameters:
            value: 可选 "23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"，
            value: optional "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
                兼容旧名称："176Hz"、"92Hz"、"41Hz"、"20Hz" 会分别映射到同一组数值码。
                Legacy names map to the same numeric codes.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_gyro_bandwidth("32.6Hz")
            imu.set_gyro_bw("48.3Hz")
        """
        code = self._option_code(value, self._GYRO_BW_MAP, self._GYRO_BW_REVERSE, "gyro bandwidth")
        return self.write_config_u8(self._REG_GYROBW, code, verify=verify)

    def set_gyro_bw(self, value, verify=False):
        """set_gyro_bandwidth 的兼容别名。
        Compatibility alias for set_gyro_bandwidth.

        参数:
        Parameters:
            value: 可选 "23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"，
            value: optional "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz", 
                也可传数值码 0x00..0x03。
                A numeric code 0x00..0x03 is also accepted.
                兼容旧名称："176Hz"、"92Hz"、"41Hz"、"20Hz" 会分别映射到同一组数值码。
                Legacy names map to the same numeric codes.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.set_gyro_bandwidth(value, verify=verify)

    def get_gyro_bandwidth(self, raw=False):
        """读取陀螺仪带宽。
        Read gyroscopebandwidth..

        参数:
        Parameters:
            raw: False 返回 "32.6Hz" 等文本；True 返回数值码。
            raw: False returns "32.6Hz"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_GYROBW)
        return code if raw else self._option_text(code, self._GYRO_BW_REVERSE)

    def get_gyro_bw(self, raw=False):
        """get_gyro_bandwidth 的兼容别名。
        Compatibility alias for get_gyro_bandwidth.

        参数:
        Parameters:
            raw: False 返回文本；True 返回数值码。
            raw: False returns text; True returns the numeric code.
        """
        return self.get_gyro_bandwidth(raw=raw)

    def set_baud_rate(self, value, verify=False):
        """设置 UART 上电波特率缓存。
        Set UART startup baud rate缓存..

        参数:
        Parameters:
            value: 可选 921600、460800、256000、230400、115200、57600、
            value: optional 921600, 460800, 256000, 230400, 115200, 57600, 
                38400、19200、9600、4800、2400，也可传字符串或数值码 0x00..0x0A。
                38400, 19200, 9600, 4800, and 2400 are also accepted as strings or numeric codes 0x00..0x0A.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        注意:
        Note:
            调用 save_config() 并重新上电后，UART 波特率才会生效。
            The UART baud rate takes effect only after save_config() and a power cycle.
        用法:
        Usage:
            imu.set_baud_rate(115200)
            imu.set_baud_rate("230400")
        """
        code = self._baud_code(value)
        response = self.write_config_u8(self._REG_BAUD, code, verify=verify)
        self._baud_rate_cache = int(self._BAUD_REVERSE[code])
        return response

    def get_baud_rate(self, raw=False):
        """读取 UART 上电波特率缓存。
        Read UART startup baud rate缓存..

        参数:
        Parameters:
            raw: False 返回波特率整数，例如 115200；True 返回数值码。
            raw: False returns the baud-rate integer, for example 115200; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_BAUD)
        return code if raw else int(self._option_text(code, self._BAUD_REVERSE))

    def set_return_rate(self, value, verify=False):
        """设置 UART 数据回传速率。
        Set UART datareturn rate..

        参数:
        Parameters:
            value: 可选 "250Hz"、"200Hz"、"125Hz"、"100Hz"、"50Hz"、
            value: optional "250Hz", "200Hz", "125Hz", "100Hz", "50Hz", 
                "20Hz"、"10Hz"、"5Hz"、"2Hz"、"1Hz"，也可传数值码 0x00..0x09。
                20Hz, 10Hz, 5Hz, 2Hz, and 1Hz are also accepted as strings or numeric codes.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        注意:
        Note:
            回传速率受 UART 波特率限制，推荐使用 set_comm_config() 自动调整合法组合。
            The return rate is limited by the UART baud rate; set_comm_config() is recommended to select a valid combination.
        用法:
        Usage:
            imu.set_return_rate("125Hz")
            imu.set_return_rate(0x02)
        """
        code = self._option_code(value, self._RETURN_RATE_OPTIONS, self._RETURN_RATE_REVERSE, "return rate")
        response = self.write_config_u8(self._REG_RETURNRATE, code, verify=verify)
        self._return_rate_cache = self._RETURN_RATE_REVERSE[code]
        return response

    def get_return_rate(self, raw=False):
        """读取 UART 数据回传速率。
        Read UART datareturn rate..

        参数:
        Parameters:
            raw: False 返回 "125Hz" 等文本；True 返回数值码。
            raw: False returns "125Hz"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_RETURNRATE)
        return code if raw else self._option_text(code, self._RETURN_RATE_REVERSE)

    def set_comm_config(self, baud_rate, return_rate, auto_adjust=True, verify=False):
        """同时设置 UART 上电波特率缓存和回传速率。
        Set the cached UART startup baud rate and return rate together.

        参数:
        Parameters:
            baud_rate: 可选 921600、460800、256000、230400、115200、57600、
            baud_rate: optional 921600, 460800, 256000, 230400, 115200, 57600, 
                38400、19200、9600、4800、2400，也可传字符串或数值码 0x00..0x0A。
                38400, 19200, 9600, 4800, and 2400 are also accepted as strings or numeric codes 0x00..0x0A.
            return_rate: 可选 "250Hz"、"200Hz"、"125Hz"、"100Hz"、"50Hz"、
            return_rate: optional "250Hz", "200Hz", "125Hz", "100Hz", "50Hz", 
                "20Hz"、"10Hz"、"5Hz"、"2Hz"、"1Hz"，也可传数值码 0x00..0x09。
                20Hz, 10Hz, 5Hz, 2Hz, and 1Hz are also accepted as strings or numeric codes.
            auto_adjust: True 时自动调整为波特率允许的最高合法回传速率组合；默认 True。
            auto_adjust: Automatically adjust to a valid combination allowed by the baud rate; default is True.
            verify: True 时每次写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        返回:
        Returns:
            dict，包含实际写入的 baud_rate、return_rate 和可选读回响应。
            A dict containing the written baud_rate, return_rate, and optional read-back responses.
        用法:
        Usage:
            imu.set_comm_config(115200, "100Hz")
            imu.set_comm_config("230400", "250Hz", auto_adjust=True)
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
        """返回当前主机对象缓存的通讯配置，不访问设备。
        Return the host object's cached communication configuration without accessing the device.

        返回:
        Returns:
            dict，包含 baud_rate 和 return_rate。
            A dict containing baud_rate and return_rate.
        """
        return {
            "baud_rate": self._baud_rate_cache,
            "return_rate": self._return_rate_cache,
        }

    def set_report_flags(self, flags, verify=False):
        """设置上报内容掩码 1。
        Set report-content mask 1.

        参数:
        Parameters:
            flags: 掩码值，范围 0..255。常用位:
            value: Integer to write; valid range is 0..255.
                0x01 姿态角，0x02 四元数，0x04 加速度/角速度，0x08 磁力计，
                0x01 attitude, 0x02 quaternion, 0x04 acceleration/angular velocity, and 0x08 magnetometer,
                0x10 气压，0x20 端口，0x40 告警。
                0x10 barometer, 0x20 port, and 0x40 alarm.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_report_flags(0x1F)
        """
        return self.write_config_u8(self._REG_RETURNSET, flags, verify=verify)

    def get_report_flags(self):
        """读取上报内容掩码 1。
        Read report-content mask 1.

        返回:
        Returns:
            0..255 的掩码值。
            A mask value from 0 to 255.
        """
        return self.read_config_u8(self._REG_RETURNSET)

    def set_report_flags2(self, flags, verify=False):
        """设置上报内容掩码 2。
        Set report-content mask 2.

        参数:
        Parameters:
            flags: 掩码值，范围 0..255。
            flags: Mask value from 0 to 255; common bits are listed below.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_RETURNSET2, flags, verify=verify)

    def get_report_flags2(self):
        """读取上报内容掩码 2。
        Read report-content mask 2.

        返回:
        Returns:
            0..255 的掩码值。
            A mask value from 0 to 255.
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
        """通过布尔参数设置常用上报内容。
        Set common report content with Boolean parameters.

        参数:
        Parameters:
            attitude: True 上报姿态角 roll/pitch/yaw；默认 True。
            attitude: True reports roll/pitch/yaw; default is True.
            quaternion: True 上报四元数 q0/q1/q2/q3；默认 True。
            quaternion: True reports q0/q1/q2/q3; default is True.
            acc_gyro: True 上报加速度和角速度；默认 True。
            acc_gyro: True reports acceleration and angular velocity; default is True.
            mag: True 上报磁力计；默认 True。
            mag: True reports magnetometer data; default is True.
            baro: True 上报气压/高度/温度；默认 True。
            baro: True reports pressure, altitude, and temperature; default is True.
            port: True 上报端口数据；默认 False。
            port: True reports port data; default is False.
            alarm: True 上报告警数据；默认 False。
            alarm: True reports alarm data; default is False.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_report_content(attitude=True, quaternion=True, acc_gyro=True, mag=False, baro=False)
        """
        if not self.supports_mag():
            mag = False
        if not self.supports_baro():
            baro = False
        flags = self._report_flags_from_kwargs(attitude, quaternion, acc_gyro, mag, baro, port, alarm)
        return self.set_report_flags(flags, verify=verify)

    def set_default_report_content(self, verify=False):
        """按当前设备类型设置默认上报内容。
        Set default report content for the current device type.

        6 轴默认上报姿态角、四元数、加速度/角速度；
        6-axis devices report attitude, quaternion, and acceleration/angular velocity by default;
        9 轴额外上报磁力计；10 轴额外上报气压计。
        9-axis devices additionally report magnetometer data; 10-axis devices additionally report barometer data.
        参数:
        Parameters:
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.set_report_flags(self.default_report_flags(), verify=verify)

    def get_report_content(self):
        """读取并解码上报内容掩码 1。
        Read and decode report-content mask 1.

        返回:
        Returns:
            dict，包含 raw、attitude、quaternion、acc_gyro、mag、baro、port、alarm。
            A dict containing raw, attitude, quaternion, acc_gyro, mag, baro, port, and alarm.
        """
        flags = self.read_config_u8(self._REG_RETURNSET)
        return self._decode_report_flags(flags)

    def set_auto_report(self, enabled, verify=False):
        """开启或关闭 UART 自动上报输出。
        Enable or disable UART automatic reports.

        参数:
        Parameters:
            enabled: True 开启自动上报，False 关闭自动上报。
            enabled: True enableautomaticreport, False disableautomaticreport.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_auto_report(True)
        """
        return self.write_config_u8(self._REG_REPORT_ENABLE, 0x01 if enabled else 0x00, verify=verify)

    def get_auto_report(self):
        """读取 UART 自动上报输出状态。
        Read UART automaticreport输出status..

        返回:
        Returns:
            True 表示已开启，False 表示已关闭。
            True means enabled; False means disabled.
        """
        return bool(self.read_config_u8(self._REG_REPORT_ENABLE))

    def set_algorithm(self, value, verify=False):
        """设置算法配置。
        Set 算法configuration..

        参数:
        Parameters:
            value: 可选 "6axis"、"9axis"，也可传数值码 0x00 或 0x01。
            value: Accepts 6axis or 9axis, or numeric code 0x00 or 0x01.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        用法:
        Usage:
            imu.set_algorithm("9axis")
        """
        code = self._option_code(value, self._ALG_OPTIONS, self._ALG_REVERSE, "algorithm")
        return self.write_config_u8(self._REG_ALG, code, verify=verify)

    def get_algorithm(self, raw=False):
        """读取算法配置。
        Read 算法configuration..

        参数:
        Parameters:
            raw: False 返回 "6axis" 或 "9axis"；True 返回数值码。
            raw: False returns "6axis" or "9axis"; True returns the numeric code.
        """
        code = self.read_config_u8(self._REG_ALG)
        return code if raw else self._option_text(code, self._ALG_REVERSE)

    def set_gyro_auto_calibration(self, enabled, verify=False):
        """设置上电陀螺仪自动校准开关。
        Set startupgyroscopeautomaticcalibrationswitch..

        参数:
        Parameters:
            enabled: True 开启，False 关闭。
            enabled: True enable, False disable.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_GAUCAL, 0x01 if enabled else 0x00, verify=verify)

    def get_gyro_auto_calibration(self):
        """读取上电陀螺仪自动校准开关。
        Read startupgyroscopeautomaticcalibrationswitch..

        返回:
        Returns:
            True 表示开启，False 表示关闭。
            True means enabled; False means disabled.
        """
        return bool(self.read_config_u8(self._REG_GAUCAL))

    def set_baro_auto_calibration(self, enabled, verify=False):
        """设置上电气压自动校准开关。
        Set startupbarometerautomaticcalibrationswitch..

        参数:
        Parameters:
            enabled: True 开启，False 关闭。
            enabled: True enable, False disable.
            verify: True 时写入后读回确认；默认 False。
            verify: When True, read back to verify after writing; default is False.
        """
        return self.write_config_u8(self._REG_BAUCAL, 0x01 if enabled else 0x00, verify=verify)

    def get_baro_auto_calibration(self):
        """读取上电气压自动校准开关。
        Read startupbarometerautomaticcalibrationswitch..

        返回:
        Returns:
            True 表示开启，False 表示关闭。
            True means enabled; False means disabled.
        """
        return bool(self.read_config_u8(self._REG_BAUCAL))

    @classmethod
    def _decode_report_flags(cls, flags):
        flags = cls._u8(flags, "flags")
        decoded = {"raw": flags}
        for name, mask in cls._REPORT_FLAGS.items():
            decoded[name] = bool(flags & mask)
        return decoded

    def read_all_config_raw(self):
        """逐项读取常用配置寄存器的原始 1 字节响应。
        Read the raw one-byte response from each common configuration register.

        返回:
        Returns:
            dict，键为寄存器地址，值为 bytes。
            A dict whose keys are register addresses and whose values are bytes.
        """
        return {register: self.read_config_register(register, 1) for register in self._CONFIG_REGISTERS}

    def read_config_all_raw(self):
        """读取 0x90 配置汇总区的 36 字节原始数据。
        Read 0x90 configuration汇总区of 36 bytesrawdata..

        返回:
        Returns:
            bytes 类型的配置汇总数据。
            Configuration summary data as bytes.
        """
        return self.read_config_register(self._REG_CONFIG_ALL, 36)

    def read_all_config(self):
        """读取并解码常用配置项。
        Read 并解码commonconfiguration项..

        返回:
        Returns:
            dict，包含校准状态、量程、带宽、波特率、上报内容、回传速率、算法和自动校准开关。
            A dict containing calibration status, ranges, bandwidths, baud rate, report content, return rate, algorithm, and automatic-calibration switches.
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
        """读取姿态角原始字节和 int16 原始值。
        Read raw attitude bytes and int16 values.
        """
        data = self._read_stable(self._REG_ATTITUDE, self._LEN_ATTITUDE)
        return data, struct.unpack("<hhh", data)

    def read_attitude(self):
        """读取 roll、pitch、yaw 姿态角，单位为度。
        Read roll, pitch, and yaw in degrees.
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
        """读取四元数 int16 原始值。
        Read raw int16 quaternion values.
        """
        data = self._read(self._REG_QUATERNION, self._LEN_QUATERNION)
        return struct.unpack("<hhhh", data)

    def read_quaternion(self):
        """读取归一化 q0、q1、q2、q3 四元数。
        Read normalized q0, q1, q2, and q3 quaternion values.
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
        """读取加速度、角速度和陀螺仪温度的原始数据。
        Read raw acceleration, angular velocity, and gyroscope temperature data.
        """
        data = self._read(self._REG_ACC_GYRO, self._LEN_ACC_GYRO)
        return data, struct.unpack("<hhhhhhh", data)

    def read_acc_gyro(self):
        """读取加速度和角速度，并按当前对象量程换算。
        Read acceleration and angular velocity, converted using the current object ranges.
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
        """读取磁力计三轴 raw LSB 原始值。
        Read raw three-axis magnetometer values in LSB.
        """
        data = self._read(self._REG_MAG, self._LEN_MAG)
        return struct.unpack("<hhh", data)

    def read_mag(self):
        """读取磁力计三轴 raw LSB 数据。
        Read three-axis magnetometer data in LSB.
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
        """读取气压、相对高度和气压计温度的原始值。
        Read raw pressure, relative altitude, and barometer temperature values.
        """
        data = self._read(self._REG_BARO, self._LEN_BARO)
        pressure_pa, altitude_cm, temperature_centi = struct.unpack("<iih", data)
        return pressure_pa, altitude_cm, temperature_centi

    def read_baro(self):
        """读取气压、高度和气压计温度。
        Read pressure, altitude, and barometer temperature.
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
        """读取姿态、四元数、加速度角速度、磁力计和气压数据。
        Read attitude, quaternion, acceleration/angular velocity, magnetometer, and barometer data.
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

if __name__ == "__main__":
    # 使用例程：
    # Example usage:
    # 1. 创建对象。bus_id 为 I2C 总线号，address 为模块 I2C 地址。
    # 1. Create the object. bus_id is the I2C bus number and address is the module I2C address.
    # 设备规格device_type可选："6axis"、"9axis"、"10axis"。
    # device_type accepts 6axis, 9axis, or 10axis.
    imu = IMUIICHost(
        bus_id=1, 
        address=0x50, 
        device_type="10axis"
    )
    
    print("-" * 40)
    print("-- 设备规格 / Device specification --")
    print(imu.get_device_type())
    time.sleep(1)
   
    
    
    print("\n-- 设置传感器配置 / Sensor configuration --")
    # 2. 设置传感器量程和带宽。
    # 2. Set sensor ranges and bandwidths.
    # 加速度量程可选："2G"、"4G"、"8G"、"16G"，也可用数值码 0x00..0x03。
    # Supported accelerometer ranges are 2G, 4G, 8G, and 16G; numeric codes 0x00..0x03 are also accepted.
    imu.set_acc_range("4G")
    # 加速度带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    # accelerationbandwidthoptional: "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz".
    imu.set_acc_bandwidth("48.3Hz")
    # 陀螺仪量程可选："256dps"、"512dps"、"1024dps"、"2048dps"。
    # gyroscoperangeoptional: "256dps", "512dps", "1024dps", "2048dps".
    imu.set_gyro_range("1024dps")
    # 陀螺仪带宽可选："23.9Hz"、"32.6Hz"、"48.3Hz"、"119.9Hz"。
    # gyroscopebandwidthoptional: "23.9Hz", "32.6Hz", "48.3Hz", "119.9Hz".
    imu.set_gyro_bandwidth("32.6Hz")

    # 3. 设置 UART 波特率和回传速率。
    # 3. Set the UART baud rate and return rate.
    # 波特率可选：921600、460800、256000、230400、115200、57600、38400、19200、9600、4800、2400。
    # baud rateoptional: 921600, 460800, 256000, 230400, 115200, 57600, 38400, 19200, 9600, 4800, 2400.
    # 回传速率可选："250Hz"、"200Hz"、"125Hz"、"100Hz"、"50Hz"、"20Hz"、"10Hz"、"5Hz"、"2Hz"、"1Hz"。
    # return rateoptional: "250Hz", "200Hz", "125Hz", "100Hz", "50Hz", "20Hz", "10Hz", "5Hz", "2Hz", "1Hz".
    # auto_adjust=True 会按波特率限制自动调整为合法组合。
    # auto_adjust=True automatically adjusts the values to a valid combination allowed by the baud rate.
    imu.set_comm_config(115200, "100Hz", auto_adjust=True)

    # 4. 设置自动上报内容。
    # 4. Set automatic report content.
    # True 表示上报，False 表示不上报。
    # True enables reporting; False disables reporting.
    imu.set_default_report_content()
    imu.set_auto_report(True)

    # 5. 设置算法和自动校准。
    # 5. Set the attitude algorithm and automatic calibration.
    # 算法可选："6axis"、"9axis"。
    # Supported algorithms are 6axis and 9axis.
    imu.set_algorithm("9axis")
    imu.set_gyro_auto_calibration(False)
    imu.set_baro_auto_calibration(False)

    # 6. 手动校准示例。按实际场景选择调用。
    # 6. Manual calibration examples. Call them as required by the application.
    # imu.start_gyro_calibration()
    # imu.start_mag_calibration()
    # imu.start_baro_zero_calibration()
    
    # 7. 保存配置。保存后，UART 上电波特率需要重新上电才生效。
    # 7. Save the configuration. The UART startup baud rate takes effect after a power cycle.
    # 不需要掉电保存时，可以不调用 save_config()。
    # When persistent storage is not required, save_config() may be omitted.
    # imu.save_config()
    print("设置完成 / Setup complete")
    time.sleep(1)

    
    
    # 8. 读取当前常用配置。
    # 8. Read the current common configuration.
    print("\n--- 读取配置 / Reading configuration ---")
    print("当前配置 / Current configuration:", imu.read_all_config())
    print("校准状态 / Calibration status:", imu.read_sensor_cal_status())
    time.sleep(1)
    
    # 9. 循环读取数据。
    # 9. Read data in a loop.
    print("\n--- 读取实时数据 / Reading real-time data ---")
    while True:
        # 姿态角
        # attitude angles
        attitude = imu.read_attitude()
        print("姿态角 / Attitude: roll={:.2f} pitch={:.2f} yaw={:.2f}".format(
            attitude["roll"], attitude["pitch"], attitude["yaw"]))
        time.sleep(0.1)

        # 四元数
        # quaternion
        quaternion = imu.read_quaternion()
        print("四元数 / Quaternion: q0={:.4f} q1={:.4f} q2={:.4f} q3={:.4f}".format(
            quaternion["q0"], quaternion["q1"], quaternion["q2"], quaternion["q3"]))
        time.sleep(0.1)

        # 加速度/角速度
        # acceleration/angular velocity
        acc_gyro = imu.read_acc_gyro()
        print("加速度 / Acceleration: ax={:.3f} ay={:.3f} az={:.3f}".format(
            acc_gyro["ax"], acc_gyro["ay"], acc_gyro["az"]))
        time.sleep(0.1)
        print("角速度 / Angular velocity: gx={:.3f} gy={:.3f} gz={:.3f}".format(
            acc_gyro["gx"], acc_gyro["gy"], acc_gyro["gz"]))
        time.sleep(0.1)

        # 磁力计
        # magnetometer
        if imu.supports_mag():
            mag = imu.read_mag()
            print("磁力计 / Magnetometer: mx={} my={} mz={}".format(
                mag["mx"], mag["my"], mag["mz"]))
            time.sleep(0.1)

        # 气压计
        # barometer
        if imu.supports_baro():
            baro = imu.read_baro()
            print("气压计 / Barometer: pressure={:.2f}hPa altitude={:.2f}m temperature={:.2f}C".format(
                baro["pressure_hpa"], baro["altitude_m"], baro["temperature_c"]))
            time.sleep(0.1)
        
        print("-" * 40)
        time.sleep(0.5)
