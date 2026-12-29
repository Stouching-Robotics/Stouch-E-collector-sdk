#!/usr/bin/env python3
"""ZXCZ UVC XU tool for unified protocol v1 and compatible V7 selectors.

See docs/UVC_UNIFIED_PROTOCOL_zh.md for selector 0x0F and
docs/UVC_XU_PROTOCOL_zh.md / docs/UVC_XU_PROTOCOL_en.md for V7.
The customer-facing operations are:
  - unified selector 0x0F controls, device identity, and USB time mapping
  - output synchronization mode get/set
  - exposure range and ISP system gain get/set
  - versioned selector 0x09 rate-control configuration/capability get/set
  - versioned selector 0x0B IMU configuration/capability get/set
  - active calibration blob readback and offline parsing
  - recovery mode trigger

Linux uses native UVCIOC_CTRL_QUERY on /dev/videoX. Windows uses the system
UVC driver through DirectShow/KS IKsControl. Other platforms can use the
optional pyusb/libusb backend when the VideoControl interface is accessible.
"""

import argparse
import ctypes
from decimal import Decimal, InvalidOperation
import glob
import hashlib
import json
import os
import platform
import re
import struct
import sys
import textwrap
import time
import uuid
import zlib


DEFAULT_UNIT_ID = 0x0A
DEFAULT_XU_GUID = "a29e7641-de04-47e3-8b2b-f4341aff003b"

SELECTOR_RECOVERY = 0x01
SELECTOR_CALIB_INFO = 0x02
SELECTOR_CALIB_TRANSFER = 0x03
SELECTOR_CALIB_COMMAND = 0x04
SELECTOR_CALIB_STATUS = 0x05
SELECTOR_OUTPUT_MODE = 0x06
SELECTOR_EXPOSURE_TIME = 0x07
SELECTOR_SYSTEM_GAIN = 0x08
SELECTOR_BITRATE = 0x09
SELECTOR_RC_CONFIG = SELECTOR_BITRATE
SELECTOR_CPU_TEMPERATURE = 0x0A
SELECTOR_IMU_CONFIG = 0x0B
SELECTOR_SYSTEM_TIME = 0x0C
SELECTOR_UNIFIED = 0x0F

UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81
UVC_GET_MIN = 0x82
UVC_GET_MAX = 0x83
UVC_GET_RES = 0x84
UVC_GET_LEN = 0x85
UVC_GET_INFO = 0x86
UVC_GET_DEF = 0x87

ZXCZ_XU_CMD_READ_CHUNK = 0x05
ZXCZ_XU_INFO_LEN = 16
ZXCZ_XU_STATUS_LEN = 8
ZXCZ_XU_COMMAND_LEN = 16
ZXCZ_XU_TRANSFER_LEN = 60
ZXCZ_XU_TRANSFER_DATA_MAX = 48
U32_CONTROL_LEN = 4
EXPOSURE_RANGE_CONTROL_LEN = 8
CPU_TEMPERATURE_CONTROL_LEN = 4
# SYSTEM_TIME payload: u64 system_time_us + u64 mpp_pts_us (little-endian).
# SET_CUR also accepts the payload with the second field present (ignored).
SYSTEM_TIME_CONTROL_LEN = 16
# The payload carries a u64 microsecond timestamp and the device time_t is 64-bit
# (musl 1.2+), so there is no 2038 limit; bound the value to the u64 wire format.
SYSTEM_TIME_MAX_US = 0xFFFFFFFFFFFFFFFF

RC_XU_PROTOCOL_VERSION = 1
RC_XU_MAGIC = b"RC"
RC_XU_HEADER_LEN = 16
RC_XU_PAYLOAD_LEN = 44
RC_XU_FRAME_LEN = 60

RC_CMD_SET_CONFIG = 0x01
RC_CMD_GET_CONFIG = 0x02
RC_CMD_GET_CAPABILITY = 0x03
RC_CMD_READ_PAGE = 0x04
RC_CMD_COMMIT = 0x05
RC_CMD_ABORT = 0x06

RC_COMMAND_NAMES = {
    RC_CMD_SET_CONFIG: "SET_CONFIG",
    RC_CMD_GET_CONFIG: "GET_CONFIG",
    RC_CMD_GET_CAPABILITY: "GET_CAPABILITY",
    RC_CMD_READ_PAGE: "READ_PAGE",
    RC_CMD_COMMIT: "COMMIT",
    RC_CMD_ABORT: "ABORT",
}

RC_CODEC_AUTO = 0x00
RC_CODEC_H264 = 0x01
RC_CODEC_H265 = 0x02
RC_CODEC_MJPEG = 0x03
RC_CODEC_SVAC3 = 0x04

RC_CODEC_NAMES = {
    RC_CODEC_AUTO: "AUTO",
    RC_CODEC_H264: "H264",
    RC_CODEC_H265: "H265",
    RC_CODEC_MJPEG: "MJPEG",
    RC_CODEC_SVAC3: "SVAC3",
}

RC_MODE_AUTO = 0x00
RC_MODE_CBR = 0x01
RC_MODE_VBR = 0x02
RC_MODE_AVBR = 0x03
RC_MODE_CVBR = 0x04
RC_MODE_QVBR = 0x05
RC_MODE_ABR = 0x06
RC_MODE_FIXQP = 0x07
RC_MODE_QPMAP = 0x08
RC_MODE_RANGEQP = 0x09

RC_MODE_NAMES = {
    RC_MODE_AUTO: "AUTO",
    RC_MODE_CBR: "CBR",
    RC_MODE_VBR: "VBR",
    RC_MODE_AVBR: "AVBR",
    RC_MODE_CVBR: "CVBR",
    RC_MODE_QVBR: "QVBR",
    RC_MODE_ABR: "ABR",
    RC_MODE_FIXQP: "FIXQP",
    RC_MODE_QPMAP: "QPMAP",
    RC_MODE_RANGEQP: "RANGEQP",
}

RC_FLAG_RESPONSE = 0x01
RC_FLAG_APPLY_NOW = 0x02
RC_FLAG_STAGED = 0x04
RC_FLAG_MORE = 0x08
RC_FLAG_ERROR = 0x80
RC_FLAG_KNOWN_MASK = RC_FLAG_RESPONSE | RC_FLAG_APPLY_NOW | RC_FLAG_STAGED | RC_FLAG_MORE | RC_FLAG_ERROR

RC_FIELD_NAMES = (
    "bit_rate", "max_bit_rate", "target_bit_rate", "gop", "stats_time",
    "src_frame_rate", "dst_frame_rate", "i_qp", "p_qp", "b_qp",
    "min_i_qp", "max_i_qp", "min_p_qp", "max_p_qp", "min_b_qp",
    "max_b_qp", "max_i_proportion", "min_i_proportion", "min_still_percent",
    "max_still_qp", "motion_sensitivity", "max_bit_percent", "min_bit_percent",
    "max_psnr_fluctuate", "min_psnr_fluctuate", "short_term_stats_time",
    "long_term_stats_time", "long_term_max_bit_rate", "long_term_min_bit_rate",
)
RC_FIELD_TLVS = {name: index + 1 for index, name in enumerate(RC_FIELD_NAMES)}
RC_TLV_FIELDS = {value: key for key, value in RC_FIELD_TLVS.items()}
RC_FIELD_MASKS = {name: (1 << index) for index, name in enumerate(RC_FIELD_NAMES)}
RC_ALL_FIELD_MASK = (1 << len(RC_FIELD_NAMES)) - 1

RC_TLV_CAP_CODEC_MASK = 0x30
RC_TLV_CAP_MODE_MASK = 0x31
RC_TLV_CAP_STREAM_COUNT = 0x32
RC_TLV_CAP_BITRATE_MIN = 0x33
RC_TLV_CAP_BITRATE_MAX = 0x34
RC_TLV_CAP_BITRATE_DEFAULT = 0x35
RC_TLV_STATUS = 0x7F

RC_STATUS_NAMES = {
    0x0000: "OK",
    0x0001: "INVALID_LENGTH",
    0x0002: "BAD_MAGIC",
    0x0003: "UNSUPPORTED_VERSION",
    0x0004: "BAD_COMMAND",
    0x0005: "BAD_CODEC",
    0x0006: "BAD_MODE",
    0x0007: "BAD_FLAGS",
    0x0008: "BAD_FIELD_MASK",
    0x0009: "BAD_TLV",
    0x000A: "UNSUPPORTED",
    0x000B: "OUT_OF_RANGE",
    0x000C: "TRANSACTION",
    0x000D: "BACKEND",
}

IMU_XU_PROTOCOL_VERSION = 1
IMU_XU_MAGIC = b"IM"
IMU_XU_HEADER_LEN = 16
IMU_XU_PAYLOAD_LEN = 44
IMU_XU_FRAME_LEN = 60

IMU_CMD_SET_CONFIG = 0x01
IMU_CMD_GET_CONFIG = 0x02
IMU_CMD_GET_CAPABILITY = 0x03
IMU_CMD_READ_PAGE = 0x04
IMU_CMD_COMMIT = 0x05
IMU_CMD_ABORT = 0x06

IMU_COMMAND_NAMES = {
    IMU_CMD_SET_CONFIG: "SET_CONFIG",
    IMU_CMD_GET_CONFIG: "GET_CONFIG",
    IMU_CMD_GET_CAPABILITY: "GET_CAPABILITY",
    IMU_CMD_READ_PAGE: "READ_PAGE",
    IMU_CMD_COMMIT: "COMMIT",
    IMU_CMD_ABORT: "ABORT",
}

IMU_FIELD_NAMES = (
    "gyro_odr_hz", "accel_odr_hz", "gyro_fsr_mdps", "accel_fsr_mg",
    "low_latency_filter", "gyro_notch_filter", "aaf",
    "gyro_aaf_bw_hz", "accel_aaf_bw_hz", "ui_filter_order", "ui_filter_bw",
)
IMU_FIELD_TLVS = {name: index + 1 for index, name in enumerate(IMU_FIELD_NAMES)}
IMU_TLV_FIELDS = {value: key for key, value in IMU_FIELD_TLVS.items()}
IMU_FIELD_MASKS = {name: (1 << index) for index, name in enumerate(IMU_FIELD_NAMES)}
IMU_ALL_FIELD_MASK = (1 << len(IMU_FIELD_NAMES)) - 1
IMU_BASE_FIELD_MASK = 0x7F
IMU_AAF_BW_VALUES_HZ = (
    42, 84, 126, 170, 213, 258, 303, 348, 394, 441, 488, 536, 585, 634, 684, 734,
    785, 837, 890, 943, 997, 1051, 1107, 1163, 1220, 1277, 1336, 1395, 1454, 1515,
    1577, 1639, 1702, 1766, 1830, 1896, 1962, 2029, 2097, 2166, 2235, 2306, 2377,
    2449, 2522, 2596, 2671, 2746, 2823, 2900, 2978, 3057, 3137, 3217, 3299, 3381,
    3464, 3548, 3633, 3718, 3805, 3892, 3979,
)
IMU_UI_FILTER_ORDERS = (1, 2, 3)
IMU_UI_FILTER_BW_VALUES = (0, 1, 2, 3, 4, 5, 6, 7, 14, 15)

IMU_TLV_CAP_FIELD_MASK = 0x30
IMU_TLV_CAP_ODR_MASK = 0x31
IMU_TLV_CAP_GYRO_FSR_MASK = 0x32
IMU_TLV_CAP_ACCEL_FSR_MASK = 0x33
IMU_TLV_STATUS = 0x7F

IMU_STATUS_NAMES = {
    0x0000: "OK",
    0x0001: "INVALID_LENGTH",
    0x0002: "BAD_MAGIC",
    0x0003: "UNSUPPORTED_VERSION",
    0x0004: "BAD_COMMAND",
    0x0005: "BAD_FLAGS",
    0x0006: "BAD_FIELD_MASK",
    0x0007: "BAD_TLV",
    0x0008: "UNSUPPORTED",
    0x0009: "OUT_OF_RANGE",
    0x000A: "TRANSACTION",
    0x000B: "BACKEND",
}

IMU_ODR_VALUES_HZ = (50, 100, 200, 500, 1000, 2000)
IMU_GYRO_FSR_VALUES_DPS = (31.25, 62.5, 125, 250, 500, 1000, 2000)
IMU_ACCEL_FSR_VALUES_G = (2, 4, 8, 16)

OUTPUT_MODE_INTERNAL = 1
OUTPUT_MODE_EXTERNAL = 2

CALIBRATION_BLOB_MAGIC = b"ZXCZ"
CALIBRATION_SCHEMA_V1 = 1
CALIBRATION_SCHEMA_V2 = 2
CALIBRATION_HEADER_SIZE = 64
CALIBRATION_SN_OFFSET = 12
CALIBRATION_SN_SIZE = 32
CALIBRATION_SN_END = CALIBRATION_SN_OFFSET + CALIBRATION_SN_SIZE
CALIBRATION_PAYLOAD_DOUBLE_COUNT = 112
CALIBRATION_PAYLOAD_DOUBLE_BYTES = CALIBRATION_PAYLOAD_DOUBLE_COUNT * 8
KALIBR_SCHEMA_V2_REQUIRED_FIELDS = (
    "cam0:",
    "cam1:",
    "T_cam_imu:",
    "T_cn_cnm1:",
    "timeshift_cam_imu:",
)
SELECTOR_NAMES = {
    SELECTOR_RECOVERY: "RECOVERY",
    SELECTOR_CALIB_INFO: "CALIB_INFO",
    SELECTOR_CALIB_TRANSFER: "CALIB_TRANSFER",
    SELECTOR_CALIB_COMMAND: "CALIB_COMMAND",
    SELECTOR_CALIB_STATUS: "CALIB_STATUS",
    SELECTOR_OUTPUT_MODE: "OUTPUT_MODE",
    SELECTOR_EXPOSURE_TIME: "EXPOSURE_TIME",
    SELECTOR_SYSTEM_GAIN: "SYSTEM_GAIN",
    SELECTOR_BITRATE: "RC_CONFIG",
    SELECTOR_CPU_TEMPERATURE: "CPU_TEMPERATURE",
    SELECTOR_IMU_CONFIG: "IMU_CONFIG",
    SELECTOR_SYSTEM_TIME: "SYSTEM_TIME",
    SELECTOR_UNIFIED: "UNIFIED",
}

EXPECTED_SELECTOR_LENGTHS = {
    SELECTOR_RECOVERY: 4,
    SELECTOR_CALIB_INFO: 16,
    SELECTOR_CALIB_TRANSFER: 60,
    SELECTOR_CALIB_COMMAND: 16,
    SELECTOR_CALIB_STATUS: 8,
    SELECTOR_OUTPUT_MODE: 1,
    SELECTOR_EXPOSURE_TIME: EXPOSURE_RANGE_CONTROL_LEN,
    SELECTOR_SYSTEM_GAIN: U32_CONTROL_LEN,
    SELECTOR_BITRATE: RC_XU_FRAME_LEN,
    SELECTOR_CPU_TEMPERATURE: CPU_TEMPERATURE_CONTROL_LEN,
    SELECTOR_IMU_CONFIG: IMU_XU_FRAME_LEN,
    SELECTOR_SYSTEM_TIME: SYSTEM_TIME_CONTROL_LEN,
    SELECTOR_UNIFIED: 60,
}

# Selector 0x09 changed from the pre-V6 scalar bitrate control to the V6
# 60-byte RC frame.  Keep both lengths valid during device discovery so an
# old device can reach the explicit legacy fallback instead of being rejected
# by the probe phase.
ALLOWED_SELECTOR_LENGTHS = {
    SELECTOR_BITRATE: (U32_CONTROL_LEN, RC_XU_FRAME_LEN),
}

U32_CONTROL_SPECS = {
    SELECTOR_EXPOSURE_TIME: {
        "unit": "us",
        "minimum": 250,
        "maximum": 10000,
        "resolution": 1,
        "default": 10000,
    },
    SELECTOR_SYSTEM_GAIN: {
        "unit": "22.10 fixed-point",
        "minimum": 0x400,
        "maximum": 0xFFFFFFFF,
        "resolution": 1,
        "default": 0x400,
    },
}

# Devices shipped before V6 exposed selector 0x09 as a raw uint32 bitrate.
# Keep its range here so --legacy-bitrate can still be used explicitly.
LEGACY_BITRATE_SPEC = {
    "unit": "Kbps",
    "minimum": 4096,
    "maximum": 65536,
    "resolution": 1,
    "default": 12288,
}

U32_CAPABILITY_QUERIES = (
    ("minimum", UVC_GET_MIN),
    ("maximum", UVC_GET_MAX),
    ("resolution", UVC_GET_RES),
    ("default", UVC_GET_DEF),
)

U32_CAPABILITY_QUERY_FIELDS = dict((query, field) for field, query in U32_CAPABILITY_QUERIES)


class UvcXuError(RuntimeError):
    pass


class UvcXuControlQuery(ctypes.Structure):
    _fields_ = [
        ("unit", ctypes.c_uint8),
        ("selector", ctypes.c_uint8),
        ("query", ctypes.c_uint8),
        ("size", ctypes.c_uint16),
        ("data", ctypes.POINTER(ctypes.c_uint8)),
    ]


def parse_int(text):
    try:
        return int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("invalid integer: {}".format(text)) from exc


def parse_u8(text):
    value = parse_int(text)
    if value < 0 or value > 0xFF:
        raise argparse.ArgumentTypeError("value out of uint8 range: {}".format(text))
    return value


def parse_u16(text):
    value = parse_int(text)
    if value < 0 or value > 0xFFFF:
        raise argparse.ArgumentTypeError("value out of uint16 range: {}".format(text))
    return value


def parse_u32(text):
    value = parse_int(text)
    if value < 0 or value > 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("value out of uint32 range: {}".format(text))
    return value


def parse_u64(text):
    value = parse_int(text)
    if value < 0 or value > 0xFFFFFFFFFFFFFFFF:
        raise argparse.ArgumentTypeError("value out of uint64 range: {}".format(text))
    return value


def parse_guid(text):
    try:
        return str(uuid.UUID(str(text).strip().strip("{}")))
    except (ValueError, AttributeError) as exc:
        raise argparse.ArgumentTypeError("invalid GUID: {}".format(text)) from exc


def parse_output_mode(text):
    normalized = str(text).strip().lower()
    if normalized in ("1", "internal", "in"):
        return OUTPUT_MODE_INTERNAL
    if normalized in ("2", "external", "ex"):
        return OUTPUT_MODE_EXTERNAL
    raise argparse.ArgumentTypeError("output mode must be internal/1 or external/2")


def output_mode_name(mode):
    if int(mode) == OUTPUT_MODE_INTERNAL:
        return "INTERNAL"
    if int(mode) == OUTPUT_MODE_EXTERNAL:
        return "EXTERNAL"
    return "UNKNOWN"


def _parse_named_enum(text, names, label):
    normalized = re.sub(r"[^A-Za-z0-9]", "", str(text).strip()).upper()
    for value, name in names.items():
        if normalized == re.sub(r"[^A-Za-z0-9]", "", name).upper():
            return value
    value = parse_int(text)
    if value not in names:
        raise argparse.ArgumentTypeError("{} must be one of {} or a valid numeric value".format(
            label, ", ".join(names.values())))
    return value


def parse_rc_codec(text):
    return _parse_named_enum(text, RC_CODEC_NAMES, "RC codec")


def parse_rc_mode(text):
    return _parse_named_enum(text, RC_MODE_NAMES, "RC mode")


def rc_codec_name(codec):
    return RC_CODEC_NAMES.get(int(codec), "UNKNOWN")


def rc_mode_name(mode):
    return RC_MODE_NAMES.get(int(mode), "UNKNOWN")


def rc_command_name(command):
    return RC_COMMAND_NAMES.get(int(command), "UNKNOWN")


def rc_flag_names(flags):
    names = []
    for bit, name in ((RC_FLAG_RESPONSE, "RESPONSE"), (RC_FLAG_APPLY_NOW, "APPLY_NOW"),
                      (RC_FLAG_STAGED, "STAGED"), (RC_FLAG_MORE, "MORE"),
                      (RC_FLAG_ERROR, "ERROR")):
        if int(flags) & bit:
            names.append(name)
    return names


def rc_field_name(text):
    normalized = re.sub(r"[^A-Za-z0-9]", "", str(text).strip()).lower()
    aliases = {
        "bitrate": "bit_rate",
        "maxbitrate": "max_bit_rate",
        "targetbitrate": "target_bit_rate",
        "gop": "gop",
        "statstime": "stats_time",
        "srcframerate": "src_frame_rate",
        "dstframerate": "dst_frame_rate",
        "iqp": "i_qp",
        "pqp": "p_qp",
        "bqp": "b_qp",
        "miniqp": "min_i_qp",
        "maxiqp": "max_i_qp",
        "minpqp": "min_p_qp",
        "maxpqp": "max_p_qp",
        "minbqp": "min_b_qp",
        "maxbqp": "max_b_qp",
        "maxiproportion": "max_i_proportion",
        "miniproportion": "min_i_proportion",
        "minstillpercent": "min_still_percent",
        "maxstillqp": "max_still_qp",
        "motionsensitivity": "motion_sensitivity",
        "maxbitpercent": "max_bit_percent",
        "minbitpercent": "min_bit_percent",
        "maxpsnrfluctuate": "max_psnr_fluctuate",
        "minpsnrfluctuate": "min_psnr_fluctuate",
        "shorttermstatstime": "short_term_stats_time",
        "longtermstatstime": "long_term_stats_time",
        "longtermmaxbitrate": "long_term_max_bit_rate",
        "longtermminbitrate": "long_term_min_bit_rate",
    }
    if normalized in aliases:
        return aliases[normalized]
    for name in RC_FIELD_NAMES:
        if normalized == re.sub(r"[^A-Za-z0-9]", "", name).lower():
            return name
    raise UvcXuError("unknown RC field: {}".format(text))


def parse_rc_field_assignment(text):
    if "=" not in str(text):
        raise argparse.ArgumentTypeError("RC field must use NAME=VALUE: {}".format(text))
    name_text, value_text = str(text).split("=", 1)
    try:
        name = rc_field_name(name_text)
        value = parse_u32(value_text)
    except (UvcXuError, argparse.ArgumentTypeError) as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    return name, value


def _parse_decimal_milli(text, label):
    try:
        value = Decimal(str(text).strip()) * 1000
    except (InvalidOperation, ValueError) as exc:
        raise argparse.ArgumentTypeError("invalid {} value: {}".format(label, text)) from exc
    if not value.is_finite() or value < 0 or value != value.to_integral_value() or value > 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("{} must resolve to a non-negative uint32 with 0.001 precision".format(label))
    return int(value)


def _parse_uint32_unit(text, label):
    try:
        return parse_u32(text)
    except argparse.ArgumentTypeError as exc:
        raise argparse.ArgumentTypeError("invalid {} value: {}".format(label, text)) from exc


def _parse_hz(text, label):
    try:
        value = Decimal(str(text).strip())
    except (InvalidOperation, ValueError) as exc:
        raise argparse.ArgumentTypeError("invalid {} value: {}".format(label, text)) from exc
    if not value.is_finite() or value < 0 or value != value.to_integral_value() or value > 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("{} must be a non-negative integer Hz value".format(label))
    return int(value)


def _parse_switch(text, label):
    normalized = str(text).strip().lower()
    if normalized in ("1", "on", "true", "enable", "enabled"):
        return 1
    if normalized in ("0", "off", "false", "disable", "disabled"):
        return 0
    raise argparse.ArgumentTypeError("{} must be on/off or 1/0".format(label))


def _parse_aaf_bw(text, label):
    value = _parse_hz(text, label)
    if value not in IMU_AAF_BW_VALUES_HZ:
        raise argparse.ArgumentTypeError("{} must be a supported ICM42688P bandwidth: {}".format(
            label, ", ".join(str(item) for item in IMU_AAF_BW_VALUES_HZ)))
    return value


def _parse_ui_order(text, label):
    value = _parse_uint32_unit(text, label)
    if value not in IMU_UI_FILTER_ORDERS:
        raise argparse.ArgumentTypeError("{} must be 1, 2 or 3".format(label))
    return value


def _parse_ui_bw(text, label):
    normalized = str(text).strip().upper()
    if normalized.startswith("BW"):
        normalized = normalized[2:]
    value = _parse_uint32_unit(normalized, label)
    if value not in IMU_UI_FILTER_BW_VALUES:
        raise argparse.ArgumentTypeError("{} must be one of 0..7, 14, 15".format(label))
    return value


def parse_imu_field_assignment(text):
    if "=" not in str(text):
        raise argparse.ArgumentTypeError("IMU field must use NAME=VALUE: {}".format(text))
    name_text, value_text = str(text).split("=", 1)
    normalized = re.sub(r"[^A-Za-z0-9]", "", name_text).lower()
    aliases = {
        "gyroodr": ("gyro_odr_hz", "gyro ODR in Hz", _parse_hz),
        "gyroodrhz": ("gyro_odr_hz", "gyro ODR in Hz", _parse_hz),
        "accelodr": ("accel_odr_hz", "accelerometer ODR in Hz", _parse_hz),
        "accelodrhz": ("accel_odr_hz", "accelerometer ODR in Hz", _parse_hz),
        "gyrofsr": ("gyro_fsr_mdps", "gyro FSR in dps", _parse_decimal_milli),
        "gyrofsrdps": ("gyro_fsr_mdps", "gyro FSR in dps", _parse_decimal_milli),
        "gyrofsrmdps": ("gyro_fsr_mdps", "gyro FSR in mdps", _parse_uint32_unit),
        "accelfsr": ("accel_fsr_mg", "accelerometer FSR in g", _parse_decimal_milli),
        "accelfsrg": ("accel_fsr_mg", "accelerometer FSR in g", _parse_decimal_milli),
        "accelfsrmg": ("accel_fsr_mg", "accelerometer FSR in mg", _parse_uint32_unit),
        "lowlatencyfilter": ("low_latency_filter", "low_latency_filter", _parse_switch),
        "gyronotchfilter": ("gyro_notch_filter", "gyro_notch_filter", _parse_switch),
        "aaf": ("aaf", "aaf", _parse_switch),
        "gyroaafbw": ("gyro_aaf_bw_hz", "gyro AAF bandwidth in Hz", _parse_aaf_bw),
        "gyroaafbwhz": ("gyro_aaf_bw_hz", "gyro AAF bandwidth in Hz", _parse_aaf_bw),
        "accelaafbw": ("accel_aaf_bw_hz", "accelerometer AAF bandwidth in Hz", _parse_aaf_bw),
        "accelaafbwhz": ("accel_aaf_bw_hz", "accelerometer AAF bandwidth in Hz", _parse_aaf_bw),
        "uifilterorder": ("ui_filter_order", "UI filter order (1/2/3)", _parse_ui_order),
        "uiorder": ("ui_filter_order", "UI filter order (1/2/3)", _parse_ui_order),
        "uifilterbw": ("ui_filter_bw", "UI filter BW code (0-7/14/15)", _parse_ui_bw),
        "uibw": ("ui_filter_bw", "UI filter BW code (0-7/14/15)", _parse_ui_bw),
    }
    if normalized not in aliases:
        raise argparse.ArgumentTypeError("unknown IMU field: {}".format(name_text))
    name, label, parser = aliases[normalized]
    return name, parser(value_text, label)


def md5_hex(data):
    return hashlib.md5(data).hexdigest()


def crc16_modbus(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def rc_pack_frame(command, stream_id=0, codec=RC_CODEC_AUTO, rc_mode=RC_MODE_AUTO,
                  flags=0, field_mask=0, transaction_or_page=0, payload=b""):
    payload = bytes(payload)
    if len(payload) > RC_XU_PAYLOAD_LEN:
        raise UvcXuError("RC payload is {} bytes; maximum is {}".format(len(payload), RC_XU_PAYLOAD_LEN))
    if int(command) not in RC_COMMAND_NAMES:
        raise UvcXuError("unsupported RC command: 0x{:02x}".format(int(command)))
    if int(stream_id) < 0 or int(stream_id) > 0xFF:
        raise UvcXuError("RC stream_id must fit uint8")
    if int(codec) not in RC_CODEC_NAMES:
        raise UvcXuError("unsupported RC codec: 0x{:02x}".format(int(codec)))
    if int(rc_mode) not in RC_MODE_NAMES:
        raise UvcXuError("unsupported RC mode: 0x{:02x}".format(int(rc_mode)))
    if int(flags) & ~RC_FLAG_KNOWN_MASK:
        raise UvcXuError("RC flags contain reserved bits: 0x{:02x}".format(int(flags)))
    if int(field_mask) < 0 or int(field_mask) > RC_ALL_FIELD_MASK:
        raise UvcXuError("RC field_mask contains unknown bits: 0x{:08x}".format(int(field_mask)))
    if int(transaction_or_page) < 0 or int(transaction_or_page) > 0xFFFF:
        raise UvcXuError("RC transaction/page must fit uint16")
    header = struct.pack(
        "<2sBBBBBBIHH",
        RC_XU_MAGIC,
        RC_XU_PROTOCOL_VERSION,
        int(command),
        int(stream_id),
        int(codec),
        int(rc_mode),
        int(flags),
        int(field_mask),
        int(transaction_or_page),
        len(payload),
    )
    return header + payload + (b"\x00" * (RC_XU_FRAME_LEN - RC_XU_HEADER_LEN - len(payload)))


def rc_pack_u32_tlv(tlv_type, value):
    if int(tlv_type) not in RC_TLV_FIELDS:
        raise UvcXuError("unknown RC parameter TLV type: 0x{:02x}".format(int(tlv_type)))
    return struct.pack("<BBI", int(tlv_type), 4, int(value))


def rc_parse_tlvs(payload):
    payload = bytes(payload)
    entries = []
    seen_types = set()
    offset = 0
    while offset < len(payload):
        if len(payload) - offset < 2:
            raise UvcXuError("RC payload ends with an incomplete TLV header")
        tlv_type = payload[offset]
        length = payload[offset + 1]
        offset += 2
        if length > len(payload) - offset:
            raise UvcXuError("RC TLV 0x{:02x} exceeds payload length".format(tlv_type))
        if tlv_type in seen_types:
            raise UvcXuError("duplicate RC TLV type: 0x{:02x}".format(tlv_type))
        seen_types.add(tlv_type)
        value = payload[offset:offset + length]
        item = {
            "type": tlv_type,
            "length": length,
            "raw_hex": value.hex(),
        }
        if tlv_type in RC_TLV_FIELDS:
            if length != 4:
                raise UvcXuError("RC parameter TLV 0x{:02x} length must be 4, got {}".format(
                    tlv_type, length))
            item["name"] = RC_TLV_FIELDS[tlv_type]
            item["value"] = struct.unpack("<I", value)[0]
        elif tlv_type == RC_TLV_CAP_CODEC_MASK:
            if length != 1:
                raise UvcXuError("RC codec capability TLV length must be 1")
            item["name"] = "codec_mask"
            item["value"] = value[0]
        elif tlv_type == RC_TLV_CAP_MODE_MASK:
            if length != 2:
                raise UvcXuError("RC mode capability TLV length must be 2")
            item["name"] = "mode_mask"
            item["value"] = struct.unpack("<H", value)[0]
        elif tlv_type == RC_TLV_CAP_STREAM_COUNT:
            if length != 1:
                raise UvcXuError("RC stream-count capability TLV length must be 1")
            item["name"] = "stream_count"
            item["value"] = value[0]
        elif tlv_type in (RC_TLV_CAP_BITRATE_MIN, RC_TLV_CAP_BITRATE_MAX, RC_TLV_CAP_BITRATE_DEFAULT):
            if length != 4:
                raise UvcXuError("RC bitrate capability TLV 0x{:02x} length must be 4".format(tlv_type))
            item["name"] = {
                RC_TLV_CAP_BITRATE_MIN: "bitrate_min_kbps",
                RC_TLV_CAP_BITRATE_MAX: "bitrate_max_kbps",
                RC_TLV_CAP_BITRATE_DEFAULT: "bitrate_default_kbps",
            }[tlv_type]
            item["value"] = struct.unpack("<I", value)[0]
        elif tlv_type == RC_TLV_STATUS:
            if length != 4:
                raise UvcXuError("RC status TLV length must be 4")
            status, detail = struct.unpack("<HH", value)
            item["name"] = "status"
            item["status_code"] = status
            item["status_name"] = RC_STATUS_NAMES.get(status, "UNKNOWN")
            item["detail_code"] = detail
        else:
            item["name"] = "UNKNOWN"
        entries.append(item)
        offset += length
    return entries


def rc_parse_frame(wire):
    wire = bytes(wire)
    if len(wire) != RC_XU_FRAME_LEN:
        raise UvcXuError("RC frame length must be {}, got {}".format(RC_XU_FRAME_LEN, len(wire)))
    (magic, version, command, stream_id, codec, rc_mode, flags, field_mask,
     transaction_or_page, payload_length) = struct.unpack("<2sBBBBBBIHH", wire[:RC_XU_HEADER_LEN])
    if magic != RC_XU_MAGIC:
        raise UvcXuError("invalid RC magic: {!r}".format(magic))
    if version != RC_XU_PROTOCOL_VERSION:
        raise UvcXuError("unsupported RC protocol version: {}".format(version))
    if flags & ~RC_FLAG_KNOWN_MASK:
        raise UvcXuError("RC flags contain reserved bits: 0x{:02x}".format(flags))
    if field_mask & ~RC_ALL_FIELD_MASK:
        raise UvcXuError("RC field_mask contains unknown bits: 0x{:08x}".format(field_mask))
    if payload_length > RC_XU_PAYLOAD_LEN:
        raise UvcXuError("RC payload length {} exceeds {}".format(payload_length, RC_XU_PAYLOAD_LEN))
    payload = wire[RC_XU_HEADER_LEN:RC_XU_HEADER_LEN + payload_length]
    tlvs = rc_parse_tlvs(payload)
    parameters = {}
    seen_mask = 0
    for item in tlvs:
        if "name" in item and item["name"] in RC_FIELD_MASKS:
            field = item["name"]
            if seen_mask & RC_FIELD_MASKS[field]:
                raise UvcXuError("duplicate RC parameter field: {}".format(field))
            seen_mask |= RC_FIELD_MASKS[field]
            parameters[field] = item["value"]
    if field_mask != seen_mask:
        raise UvcXuError("RC field_mask 0x{:08x} does not match TLVs 0x{:08x}".format(
            field_mask, seen_mask))
    result = {
        "magic": magic.decode("ascii"),
        "protocol_version": version,
        "command": command,
        "command_name": rc_command_name(command),
        "stream_id": stream_id,
        "codec": codec,
        "codec_name": rc_codec_name(codec),
        "rc_mode": rc_mode,
        "rc_mode_name": rc_mode_name(rc_mode),
        "flags": flags,
        "flag_names": rc_flag_names(flags),
        "field_mask": field_mask,
        "transaction_or_page": transaction_or_page,
        "payload_length": payload_length,
        "parameters": parameters,
        "tlvs": tlvs,
        "raw_hex": wire.hex(),
    }
    status_items = [item for item in tlvs if item.get("type") == RC_TLV_STATUS]
    if status_items:
        status_item = status_items[0]
        result["status_code"] = status_item["status_code"]
        result["status_name"] = status_item["status_name"]
        result["detail_code"] = status_item["detail_code"]
    return result


def rc_parse_field_values(assignments):
    fields = {}
    for assignment in assignments or ():
        name, value = assignment if isinstance(assignment, tuple) else parse_rc_field_assignment(assignment)
        if name in fields:
            raise UvcXuError("RC field specified more than once: {}".format(name))
        fields[name] = int(value)
    return fields


def imu_pack_frame(command, flags=0, field_mask=0, transaction_or_page=0, payload=b""):
    payload = bytes(payload)
    if int(command) not in IMU_COMMAND_NAMES:
        raise UvcXuError("unsupported IMU command: 0x{:02x}".format(int(command)))
    if len(payload) > IMU_XU_PAYLOAD_LEN:
        raise UvcXuError("IMU payload is {} bytes; maximum is {}".format(len(payload), IMU_XU_PAYLOAD_LEN))
    if int(flags) & ~RC_FLAG_KNOWN_MASK:
        raise UvcXuError("IMU flags contain reserved bits: 0x{:02x}".format(int(flags)))
    if int(field_mask) < 0 or int(field_mask) > IMU_ALL_FIELD_MASK:
        raise UvcXuError("IMU field_mask contains unknown bits: 0x{:08x}".format(int(field_mask)))
    if int(transaction_or_page) < 0 or int(transaction_or_page) > 0xFFFF:
        raise UvcXuError("IMU transaction/page must fit uint16")
    header = struct.pack(
        "<2sBBBBBBIHH", IMU_XU_MAGIC, IMU_XU_PROTOCOL_VERSION, int(command),
        0, 0, 0, int(flags), int(field_mask), int(transaction_or_page), len(payload),
    )
    return header + payload + (b"\x00" * (IMU_XU_FRAME_LEN - IMU_XU_HEADER_LEN - len(payload)))


def imu_parse_tlvs(payload):
    names = {
        IMU_TLV_CAP_FIELD_MASK: "supported_field_mask",
        IMU_TLV_CAP_ODR_MASK: "supported_odr_mask",
        IMU_TLV_CAP_GYRO_FSR_MASK: "supported_gyro_fsr_mask",
        IMU_TLV_CAP_ACCEL_FSR_MASK: "supported_accel_fsr_mask",
    }
    entries = []
    seen = set()
    offset = 0
    while offset < len(payload):
        if len(payload) - offset < 2:
            raise UvcXuError("IMU payload ends with an incomplete TLV header")
        tlv_type, length = payload[offset], payload[offset + 1]
        offset += 2
        if length > len(payload) - offset or length != 4:
            raise UvcXuError("IMU TLV 0x{:02x} must contain one uint32".format(tlv_type))
        if tlv_type in seen:
            raise UvcXuError("duplicate IMU TLV type: 0x{:02x}".format(tlv_type))
        seen.add(tlv_type)
        value = struct.unpack_from("<I", payload, offset)[0]
        item = {"type": tlv_type, "length": length, "value": value}
        if tlv_type in IMU_TLV_FIELDS:
            item["name"] = IMU_TLV_FIELDS[tlv_type]
        elif tlv_type in names:
            item["name"] = names[tlv_type]
        elif tlv_type == IMU_TLV_STATUS:
            item["name"] = "status"
            item["status_code"] = value
            item["status_name"] = IMU_STATUS_NAMES.get(value, "UNKNOWN")
        else:
            item["name"] = "UNKNOWN"
        entries.append(item)
        offset += length
    return entries


def imu_parse_frame(wire):
    wire = bytes(wire)
    if len(wire) != IMU_XU_FRAME_LEN:
        raise UvcXuError("IMU frame length must be {}, got {}".format(IMU_XU_FRAME_LEN, len(wire)))
    (magic, version, command, reserved0, reserved1, reserved2, flags, field_mask,
     transaction_or_page, payload_length) = struct.unpack("<2sBBBBBBIHH", wire[:IMU_XU_HEADER_LEN])
    if magic != IMU_XU_MAGIC:
        raise UvcXuError("invalid IMU magic: {!r}".format(magic))
    if version != IMU_XU_PROTOCOL_VERSION:
        raise UvcXuError("unsupported IMU protocol version: {}".format(version))
    if reserved0 or reserved1 or reserved2:
        raise UvcXuError("IMU reserved header bytes must be zero")
    if flags & ~RC_FLAG_KNOWN_MASK:
        raise UvcXuError("IMU flags contain reserved bits: 0x{:02x}".format(flags))
    if field_mask & ~IMU_ALL_FIELD_MASK or payload_length > IMU_XU_PAYLOAD_LEN:
        raise UvcXuError("invalid IMU field mask or payload length")
    payload = wire[IMU_XU_HEADER_LEN:IMU_XU_HEADER_LEN + payload_length]
    tlvs = imu_parse_tlvs(payload)
    parameters = {}
    capability = {}
    seen_mask = 0
    for item in tlvs:
        name = item.get("name")
        if name in IMU_FIELD_MASKS:
            seen_mask |= IMU_FIELD_MASKS[name]
            parameters[name] = item["value"]
        elif name and name.startswith("supported_"):
            capability[name] = item["value"]
    if parameters and seen_mask != field_mask:
        raise UvcXuError("IMU field_mask 0x{:08x} does not match TLVs 0x{:08x}".format(
            field_mask, seen_mask))
    result = {
        "magic": magic.decode("ascii"),
        "protocol_version": version,
        "command": command,
        "command_name": IMU_COMMAND_NAMES.get(command, "UNKNOWN"),
        "flags": flags,
        "flag_names": rc_flag_names(flags),
        "field_mask": field_mask,
        "transaction_or_page": transaction_or_page,
        "payload_length": payload_length,
        "parameters": parameters,
        "tlvs": tlvs,
        "raw_hex": wire.hex(),
    }
    if parameters:
        values = {}
        converted_names = {
            "gyro_fsr_mdps": ("gyro_fsr_dps", 1000.0),
            "accel_fsr_mg": ("accel_fsr_g", 1000.0),
        }
        for name, value in parameters.items():
            output_name, scale = converted_names.get(name, (name, 1.0))
            values[output_name] = value / scale
        result["values"] = values
    if capability:
        odr_mask = capability.get("supported_odr_mask", 0)
        gyro_mask = capability.get("supported_gyro_fsr_mask", 0)
        accel_mask = capability.get("supported_accel_fsr_mask", 0)
        capability["supported_odr_hz"] = [value for index, value in enumerate(IMU_ODR_VALUES_HZ)
                                           if odr_mask & (1 << index)]
        capability["supported_gyro_fsr_dps"] = [value for index, value in enumerate(IMU_GYRO_FSR_VALUES_DPS)
                                                 if gyro_mask & (1 << index)]
        capability["supported_accel_fsr_g"] = [value for index, value in enumerate(IMU_ACCEL_FSR_VALUES_G)
                                                if accel_mask & (1 << index)]
        if capability.get("supported_field_mask", 0) & (
                IMU_FIELD_MASKS["gyro_aaf_bw_hz"] | IMU_FIELD_MASKS["accel_aaf_bw_hz"]):
            capability["supported_aaf_bw_hz"] = list(IMU_AAF_BW_VALUES_HZ)
        if capability.get("supported_field_mask", 0) & IMU_FIELD_MASKS["ui_filter_order"]:
            capability["supported_ui_filter_orders"] = list(IMU_UI_FILTER_ORDERS)
        if capability.get("supported_field_mask", 0) & IMU_FIELD_MASKS["ui_filter_bw"]:
            capability["supported_ui_filter_bw"] = list(IMU_UI_FILTER_BW_VALUES)
        result["capability"] = capability
    status_items = [item for item in tlvs if item.get("type") == IMU_TLV_STATUS]
    if status_items:
        result["status_code"] = status_items[0]["status_code"]
        result["status_name"] = status_items[0]["status_name"]
    return result


def imu_parse_field_values(assignments):
    fields = {}
    for assignment in assignments or ():
        name, value = assignment if isinstance(assignment, tuple) else parse_imu_field_assignment(assignment)
        if name in fields:
            raise UvcXuError("IMU field specified more than once: {}".format(name))
        fields[name] = int(value)
    return fields


def imu_build_config_frame(args, fields, flags=0):
    if ("gyro_odr_hz" in fields and "accel_odr_hz" in fields and
            int(fields["gyro_odr_hz"]) != int(fields["accel_odr_hz"])):
        raise UvcXuError("gyro_odr_hz and accel_odr_hz must be equal")
    field_mask = 0
    payload = bytearray()
    for name in IMU_FIELD_NAMES:
        if name not in fields:
            continue
        value = int(fields[name])
        if value < 0 or value > 0xFFFFFFFF:
            raise UvcXuError("IMU field {} must fit uint32".format(name))
        if name in ("gyro_aaf_bw_hz", "accel_aaf_bw_hz") and value not in IMU_AAF_BW_VALUES_HZ:
            raise UvcXuError("unsupported ICM42688P AAF bandwidth: {} Hz".format(value))
        if name == "ui_filter_order" and value not in IMU_UI_FILTER_ORDERS:
            raise UvcXuError("UI filter order must be 1, 2 or 3")
        if name == "ui_filter_bw" and value not in IMU_UI_FILTER_BW_VALUES:
            raise UvcXuError("UI filter BW must be one of 0..7, 14, 15")
        if len(payload) + 6 > IMU_XU_PAYLOAD_LEN:
            raise UvcXuError("IMU SET_CONFIG supports at most seven fields per request")
        payload.extend(struct.pack("<BBI", IMU_FIELD_TLVS[name], 4, value))
        field_mask |= IMU_FIELD_MASKS[name]
    if field_mask == 0:
        raise UvcXuError("IMU SET_CONFIG needs at least one --imu-field")
    return imu_pack_frame(IMU_CMD_SET_CONFIG, flags=flags, field_mask=field_mask,
                          transaction_or_page=args.imu_transaction_id, payload=payload)


def rc_build_config_frame(args, fields, command=RC_CMD_SET_CONFIG, flags=0, transaction=None):
    field_mask = 0
    payload = bytearray()
    for name in RC_FIELD_NAMES:
        if name not in fields:
            continue
        value = int(fields[name])
        if value < 0 or value > 0xFFFFFFFF:
            raise UvcXuError("RC field {} must fit uint32".format(name))
        if len(payload) + 6 > RC_XU_PAYLOAD_LEN:
            raise UvcXuError(
                "RC SET_CONFIG supports at most seven fields per request; reduce the number of --rc-field options"
            )
        payload.extend(rc_pack_u32_tlv(RC_FIELD_TLVS[name], value))
        field_mask |= RC_FIELD_MASKS[name]
    if command == RC_CMD_SET_CONFIG and field_mask == 0:
        raise UvcXuError("RC SET_CONFIG needs at least one --rc-field")
    tx = args.rc_transaction_id if transaction is None else int(transaction)
    return rc_pack_frame(
        command,
        stream_id=args.rc_stream_id,
        codec=args.rc_codec,
        rc_mode=args.rc_mode,
        flags=flags,
        field_mask=field_mask,
        transaction_or_page=tx,
        payload=payload,
    )


def normalize_linux_video_device(device):
    if device is None:
        return None
    if device.startswith("/dev/"):
        return device
    if re.match(r"^video[0-9]+$", device):
        return "/dev/{}".format(device)
    return device


def read_text(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fp:
            return fp.read().strip()
    except OSError:
        return None


def decode_fixed_text(data):
    return bytes(data).split(b"\x00", 1)[0].decode("utf-8", errors="ignore")


def is_valid_serial_field(data):
    has_text = False
    for byte in bytes(data):
        if byte == 0:
            return has_text
        if byte < 0x21 or byte > 0x7E:
            return False
        has_text = True
    return has_text


def reshape(values, rows, cols):
    return [
        [float(values[row * cols + col]) for col in range(cols)]
        for row in range(rows)
    ]


def validate_kalibr_yaml_payload(payload):
    data = bytes(payload)
    if not data:
        raise ValueError("Kalibr YAML payload is empty")
    if b"\x00" in data:
        raise ValueError("Kalibr YAML payload contains a NUL byte")
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ValueError("Kalibr YAML payload is not valid UTF-8") from exc

    missing = [field for field in KALIBR_SCHEMA_V2_REQUIRED_FIELDS if field.encode("ascii") not in data]
    if missing:
        raise ValueError("Kalibr YAML payload is missing required fields: {}".format(", ".join(missing)))
    return text


def parse_calibration_blob(blob, strict_stereo_payload=False):
    data = bytes(blob)
    if len(data) < CALIBRATION_HEADER_SIZE + 4:
        raise ValueError("blob is too short")

    magic, schema_version = struct.unpack_from("<4sH", data, 0)
    if magic != CALIBRATION_BLOB_MAGIC:
        raise ValueError("invalid blob magic: {!r}".format(magic))
    if int(schema_version) not in (CALIBRATION_SCHEMA_V1, CALIBRATION_SCHEMA_V2):
        raise ValueError("unsupported schema version: {}".format(schema_version))

    payload_length = struct.unpack_from("<I", data, 8)[0]
    expected_total = CALIBRATION_HEADER_SIZE + int(payload_length) + 4
    if len(data) != expected_total:
        raise ValueError("blob length mismatch: {} != {}".format(len(data), expected_total))

    stored_crc32 = struct.unpack_from("<I", data, len(data) - 4)[0]
    actual_crc32 = zlib.crc32(data[:-4]) & 0xFFFFFFFF
    if int(stored_crc32) != int(actual_crc32):
        raise ValueError("blob tail crc32 mismatch: {} != {}".format(stored_crc32, actual_crc32))

    serial_field = data[CALIBRATION_SN_OFFSET:CALIBRATION_SN_END]
    reserved = data[CALIBRATION_SN_END:CALIBRATION_HEADER_SIZE]
    firmware_sn_header = is_valid_serial_field(serial_field) and reserved == (b"\x00" * len(reserved))
    if firmware_sn_header:
        serial_number = decode_fixed_text(serial_field)
        header_format = "firmware_sn"
        header_sample_count = 0
        device_model = ""
        lens_type = ""
        tool_version = ""
    else:
        serial_number = ""
        header_format = "legacy_metadata"
        header_sample_count = int(struct.unpack_from("<I", data, 12)[0])
        device_model = decode_fixed_text(data[16:32])
        lens_type = decode_fixed_text(data[32:48])
        tool_version = decode_fixed_text(data[48:64])

    payload = data[CALIBRATION_HEADER_SIZE:-4]
    if int(schema_version) == CALIBRATION_SCHEMA_V2:
        if strict_stereo_payload:
            raise ValueError("--strict-parse only supports the schema v1 stereo-double payload")
        yaml_text = validate_kalibr_yaml_payload(payload)
        return {
            "format": "kalibr_camchain_imucam",
            "header": {
                "magic": magic.decode("ascii"),
                "schema_version": int(schema_version),
                "payload_length": int(payload_length),
                "serial_number": serial_number,
                "header_format": header_format,
                "header_sample_count": header_sample_count,
                "device_model": device_model,
                "lens_type": lens_type,
                "tool_version": tool_version,
                "blob_crc32": int(stored_crc32),
            },
            "payload": {
                "length": int(payload_length),
                "parser": "kalibr_yaml_v2",
                "encoding": "utf-8",
                "sha256": hashlib.sha256(payload).hexdigest(),
                "required_fields": list(KALIBR_SCHEMA_V2_REQUIRED_FIELDS),
            },
            "kalibr_yaml": yaml_text,
        }

    parsed = {
        "format": "stereo_calibration",
        "header": {
            "magic": magic.decode("ascii"),
            "schema_version": int(schema_version),
            "payload_length": int(payload_length),
            "serial_number": serial_number,
            "header_format": header_format,
            "header_sample_count": header_sample_count,
            "device_model": device_model,
            "lens_type": lens_type,
            "tool_version": tool_version,
            "blob_crc32": int(stored_crc32),
        },
        "payload": {
            "length": int(payload_length),
            "parser": "stereo_double_v1"
            if int(payload_length) == CALIBRATION_PAYLOAD_DOUBLE_BYTES else "unparsed",
        },
        "calibration": {},
        "metrics": {},
    }

    if len(payload) != CALIBRATION_PAYLOAD_DOUBLE_BYTES:
        if strict_stereo_payload:
            raise ValueError(
                "payload length mismatch: {} != {}".format(len(payload), CALIBRATION_PAYLOAD_DOUBLE_BYTES)
            )
        parsed["payload"]["warning"] = "unsupported payload length; binary readback is still valid"
        return parsed

    values = list(struct.unpack("<" + ("d" * CALIBRATION_PAYLOAD_DOUBLE_COUNT), payload))
    cursor = 0

    def take(count):
        nonlocal cursor
        chunk = values[cursor:cursor + count]
        if len(chunk) != count:
            raise ValueError("payload truncated at {}, expected {} values".format(cursor, count))
        cursor += count
        return chunk

    parsed["calibration"]["K1"] = reshape(take(9), 3, 3)
    parsed["calibration"]["D1"] = [float(value) for value in take(8)]
    parsed["calibration"]["K2"] = reshape(take(9), 3, 3)
    parsed["calibration"]["D2"] = [float(value) for value in take(8)]
    parsed["calibration"]["R"] = reshape(take(9), 3, 3)
    parsed["calibration"]["T"] = reshape(take(3), 3, 1)
    parsed["calibration"]["R1"] = reshape(take(9), 3, 3)
    parsed["calibration"]["R2"] = reshape(take(9), 3, 3)
    parsed["calibration"]["P1"] = reshape(take(12), 3, 4)
    parsed["calibration"]["P2"] = reshape(take(12), 3, 4)
    parsed["calibration"]["Q"] = reshape(take(16), 4, 4)
    parsed["metrics"]["stereo_rms"] = float(take(1)[0])
    parsed["metrics"]["left_calibrate_rms"] = float(take(1)[0])
    parsed["metrics"]["right_calibrate_rms"] = float(take(1)[0])
    parsed["metrics"]["sample_count"] = float(take(1)[0])
    parsed["metrics"]["baseline_mm"] = float(take(1)[0])
    parsed["metrics"]["yaw_deg"] = float(take(1)[0])
    parsed["metrics"]["pitch_deg"] = float(take(1)[0])
    parsed["metrics"]["roll_deg"] = float(take(1)[0])

    if cursor != len(values):
        raise ValueError("payload parse did not consume all values: {} != {}".format(cursor, len(values)))
    return parsed


def extract_kalibr_yaml_payload(blob):
    data = bytes(blob)
    parsed = parse_calibration_blob(data)
    if int(parsed["header"]["schema_version"]) != CALIBRATION_SCHEMA_V2:
        raise ValueError("blob schema is {}, not Kalibr YAML schema v2".format(parsed["header"]["schema_version"]))
    payload = data[CALIBRATION_HEADER_SIZE:-4]
    validate_kalibr_yaml_payload(payload)
    return payload


def default_json_output_path(binary_path):
    root, _ext = os.path.splitext(os.path.abspath(binary_path))
    return root + ".json"


def write_parsed_json(blob, json_path, strict_stereo_payload=False):
    parsed = parse_calibration_blob(blob, strict_stereo_payload=strict_stereo_payload)
    out_dir = os.path.dirname(os.path.abspath(json_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(json_path, "w", encoding="utf-8") as fp:
        json.dump(parsed, fp, ensure_ascii=False, indent=2)
        fp.write("\n")
    return parsed


def linux_ioc(direction, type_char, nr, size):
    ioc_nrbits = 8
    ioc_typebits = 8
    ioc_sizebits = 14
    ioc_nrshift = 0
    ioc_typeshift = ioc_nrshift + ioc_nrbits
    ioc_sizeshift = ioc_typeshift + ioc_typebits
    ioc_dirshift = ioc_sizeshift + ioc_sizebits
    return (
        (direction << ioc_dirshift)
        | (ord(type_char) << ioc_typeshift)
        | (nr << ioc_nrshift)
        | (size << ioc_sizeshift)
    )


def linux_uvcioc_ctrl_query():
    ioc_write = 1
    ioc_read = 2
    return linux_ioc(ioc_read | ioc_write, "u", 0x21, ctypes.sizeof(UvcXuControlQuery))


def linux_xu_query(video_device, unit, selector, query, size, payload=None):
    import fcntl

    buf_len = max(size, 1)
    buf = (ctypes.c_uint8 * buf_len)()
    if payload is not None:
        if len(payload) != size:
            raise UvcXuError("payload length {} does not match query size {}".format(len(payload), size))
        for idx, value in enumerate(payload):
            buf[idx] = value

    q = UvcXuControlQuery(unit, selector, query, size, buf)
    fd = os.open(video_device, os.O_RDWR)
    try:
        fcntl.ioctl(fd, linux_uvcioc_ctrl_query(), q, True)
    finally:
        os.close(fd)
    return bytes(buf[:size])


def linux_video_devices():
    def key(path):
        suffix = re.sub(r"^\D+", "", os.path.basename(path))
        return int(suffix) if suffix.isdigit() else 0

    return sorted(glob.glob("/dev/video*"), key=key)


def linux_video_sysfs_dir(video_device):
    base = os.path.basename(os.path.realpath(video_device))
    path = "/sys/class/video4linux/{}/device".format(base)
    if not os.path.exists(path):
        return None
    return os.path.realpath(path)


def linux_video_metadata(video_device):
    base = os.path.basename(os.path.realpath(video_device))
    meta = {
        "path": video_device,
        "name": read_text("/sys/class/video4linux/{}/name".format(base)),
        "vid": None,
        "pid": None,
    }

    sys_dir = linux_video_sysfs_dir(video_device)
    while sys_dir and sys_dir != "/":
        id_vendor = read_text(os.path.join(sys_dir, "idVendor"))
        id_product = read_text(os.path.join(sys_dir, "idProduct"))
        if id_vendor is not None and id_product is not None:
            try:
                meta["vid"] = int(id_vendor, 16)
                meta["pid"] = int(id_product, 16)
            except ValueError:
                pass
            break
        parent = os.path.dirname(sys_dir)
        if parent == sys_dir:
            break
        sys_dir = parent
    return meta


def expected_selector_for_args(args):
    override = getattr(args, "xu_expected_selector_override", None)
    if override is not None:
        return int(override)
    if getattr(args, "usb_time_sync", False):
        return SELECTOR_UNIFIED
    if args.recovery:
        return SELECTOR_RECOVERY
    if args.get_output_mode or args.set_output_mode is not None:
        return SELECTOR_OUTPUT_MODE
    if (args.get_exposure_time or args.set_exposure_time_us is not None or
            args.set_exposure_range_us is not None):
        return SELECTOR_EXPOSURE_TIME
    if args.get_system_gain or args.set_system_gain is not None:
        return SELECTOR_SYSTEM_GAIN
    if (args.get_bitrate or args.set_bitrate_kbps is not None or
            getattr(args, "get_rc_config", False) or getattr(args, "get_rc_capability", False) or
            getattr(args, "set_rc_config", False) or getattr(args, "rc_commit", False) or
            getattr(args, "rc_abort", False) or getattr(args, "rc_read_page", False)):
        return SELECTOR_BITRATE
    if args.get_cpu_temperature:
        return SELECTOR_CPU_TEMPERATURE
    if (getattr(args, "get_system_time", False) or getattr(args, "set_system_time_now", False) or
            getattr(args, "set_system_time_us", None) is not None):
        return SELECTOR_SYSTEM_TIME
    if (getattr(args, "get_imu_config", False) or getattr(args, "get_imu_capability", False) or
            getattr(args, "set_imu_config", False) or getattr(args, "imu_commit", False) or
            getattr(args, "imu_abort", False) or getattr(args, "imu_read_page", False)):
        return SELECTOR_IMU_CONFIG
    return SELECTOR_CALIB_INFO


def expected_selector_requires_set(args):
    if getattr(args, "xu_expected_selector_requires_set", False):
        return True
    return bool(
        args.recovery
        or getattr(args, "usb_time_sync", False)
        or args.set_output_mode is not None
        or args.set_exposure_time_us is not None
        or args.set_exposure_range_us is not None
        or args.set_system_gain is not None
        or args.get_bitrate
        or args.set_bitrate_kbps is not None
        or getattr(args, "get_rc_config", False)
        or getattr(args, "get_rc_capability", False)
        or getattr(args, "set_rc_config", False)
        or getattr(args, "rc_commit", False)
        or getattr(args, "rc_abort", False)
        or getattr(args, "rc_read_page", False)
        or getattr(args, "get_imu_config", False)
        or getattr(args, "get_imu_capability", False)
        or getattr(args, "set_imu_config", False)
        or getattr(args, "imu_commit", False)
        or getattr(args, "imu_abort", False)
        or getattr(args, "imu_read_page", False)
        or getattr(args, "set_system_time_now", False)
        or getattr(args, "set_system_time_us", None) is not None
    )


def probe_selector(query_func, unit, selector):
    length_raw = query_func(unit, selector, UVC_GET_LEN, 2)
    info_raw = query_func(unit, selector, UVC_GET_INFO, 1)
    length = struct.unpack("<H", length_raw)[0]
    info = info_raw[0]
    expected_len = EXPECTED_SELECTOR_LENGTHS.get(selector)
    allowed_lengths = ALLOWED_SELECTOR_LENGTHS.get(selector)
    length_ok = (length in allowed_lengths) if allowed_lengths is not None else (
        expected_len is None or expected_len == length)
    return {
        "selector": selector,
        "name": SELECTOR_NAMES.get(selector, "UNKNOWN"),
        "length": length,
        "expected_length": expected_len,
        "info": info,
        "get_supported": bool(info & 0x01),
        "set_supported": bool(info & 0x02),
        "length_ok": length_ok,
    }


def selector_probe_summary(query_func, unit):
    result = {}
    for selector in sorted(SELECTOR_NAMES):
        name = SELECTOR_NAMES[selector].lower()
        try:
            result[name] = probe_selector(query_func, unit, selector)
        except Exception as exc:
            result[name] = {
                "selector": selector,
                "name": SELECTOR_NAMES[selector],
                "error": str(exc),
            }
    return result


class LinuxIoctlBackend:
    name = "linux-ioctl"

    def __init__(self, args):
        self.args = args
        self.target = None

    def query(self, unit, selector, query, size, payload=None):
        if self.target is None:
            self.target = self.select_target()
        return linux_xu_query(self.target["path"], unit, selector, query, size, payload)

    def close(self):
        return

    def _query_on_device(self, video_device):
        return lambda unit, selector, query, size: linux_xu_query(video_device, unit, selector, query, size)

    def probe(self, video_device):
        meta = linux_video_metadata(video_device)
        meta.update({"selector_probe": {}, "xu_supported": False, "xu_error": ""})
        if self.args.vid is not None and meta["vid"] != self.args.vid:
            return None
        if self.args.pid is not None and meta["pid"] != self.args.pid:
            return None
        if self.args.skip_probe:
            meta["xu_supported"] = True
            return meta

        expected_selector = expected_selector_for_args(self.args)
        query_func = self._query_on_device(video_device)
        try:
            probe = probe_selector(query_func, self.args.unit_id, expected_selector)
            meta["selector_probe"][SELECTOR_NAMES[expected_selector].lower()] = probe
            meta["xu_supported"] = bool(probe["length_ok"] and (probe["info"] & 0x01))
            if expected_selector_requires_set(self.args):
                meta["xu_supported"] = meta["xu_supported"] and bool(probe["info"] & 0x02)
        except Exception as exc:
            meta["xu_error"] = "{}: {}".format(exc.__class__.__name__, exc)
        return meta

    def list_targets(self):
        if self.args.device:
            device = normalize_linux_video_device(self.args.device)
            entry = self.probe(device)
            return [] if entry is None else [entry]

        entries = []
        for device in linux_video_devices():
            entry = self.probe(device)
            if entry is not None:
                entries.append(entry)
        return entries

    def select_target(self):
        entries = self.list_targets()
        if self.args.list:
            return None

        if self.args.index is not None:
            if self.args.index < 0 or self.args.index >= len(entries):
                print_target_list(entries, stream=sys.stderr)
                raise UvcXuError("--index is out of range")
            entry = entries[self.args.index]
            if not self.args.skip_probe and not entry.get("xu_supported"):
                print_target_list([entry], stream=sys.stderr)
                raise UvcXuError("selected Linux video node does not report the requested ZXCZ XU selector")
            return entry

        if self.args.device:
            if not entries:
                raise UvcXuError("selected Linux video node does not match filters")
            entry = entries[0]
            if not self.args.skip_probe and not entry.get("xu_supported"):
                print_target_list([entry], stream=sys.stderr)
                raise UvcXuError("selected Linux video node does not report the requested ZXCZ XU selector")
            return entry

        supported = [entry for entry in entries if entry.get("xu_supported")]
        if len(supported) == 1:
            return supported[0]
        print_target_list(entries, stream=sys.stderr)
        if not supported:
            raise UvcXuError("no Linux video node reported the requested ZXCZ XU selector")
        raise UvcXuError("multiple matching Linux video nodes; pass --device or --index")


class PyUsbBackend:
    name = "pyusb"

    def __init__(self, args):
        self.args = args
        self.target = None
        self.claimed = False
        try:
            import usb.core
            import usb.util
            import usb.backend.libusb1
        except ImportError as exc:
            raise UvcXuError("pyusb backend requires: python -m pip install pyusb") from exc
        self.usb_core = usb.core
        self.usb_util = usb.util
        self.usb_backend = usb.backend.libusb1.get_backend()
        if self.usb_backend is None:
            try:
                import libusb_package
                self.usb_backend = usb.backend.libusb1.get_backend(find_library=libusb_package.find_library)
            except ImportError:
                self.usb_backend = None
        if self.usb_backend is None:
            raise UvcXuError("pyusb backend cannot find libusb; install libusb or python -m pip install libusb-package")

    def _iter_candidates(self):
        candidates = []
        for dev in self.usb_core.find(find_all=True, backend=self.usb_backend):
            vid = int(dev.idVendor)
            pid = int(dev.idProduct)
            if self.args.vid is not None and vid != self.args.vid:
                continue
            if self.args.pid is not None and pid != self.args.pid:
                continue
            if self.args.bus is not None and getattr(dev, "bus", None) != self.args.bus:
                continue
            if self.args.address is not None and getattr(dev, "address", None) != self.args.address:
                continue
            try:
                for cfg in dev:
                    for intf in cfg:
                        if int(intf.bInterfaceClass) != 0x0E or int(intf.bInterfaceSubClass) != 0x01:
                            continue
                        interface_number = int(intf.bInterfaceNumber)
                        if self.args.interface is not None and interface_number != self.args.interface:
                            continue
                        candidates.append({
                            "backend": self.name,
                            "dev": dev,
                            "vid": vid,
                            "pid": pid,
                            "bus": getattr(dev, "bus", None),
                            "address": getattr(dev, "address", None),
                            "configuration": int(cfg.bConfigurationValue),
                            "interface": interface_number,
                            "name": "",
                            "xu_supported": True,
                        })
            except Exception:
                continue
        return candidates

    def list_targets(self):
        return self._iter_candidates()

    def select_target(self):
        entries = self.list_targets()
        if self.args.list:
            return None
        if self.args.index is not None:
            if self.args.index < 0 or self.args.index >= len(entries):
                print_target_list(entries, stream=sys.stderr)
                raise UvcXuError("--index is out of range")
            return entries[self.args.index]
        if len(entries) == 1:
            return entries[0]
        print_target_list(entries, stream=sys.stderr)
        if not entries:
            raise UvcXuError("no pyusb-accessible UVC VideoControl interface found")
        raise UvcXuError("multiple pyusb candidates; pass --vid/--pid, --interface, or --index")

    def ensure_interface_ready(self, dev, interface_number):
        if self.claimed or self.args.no_claim:
            return
        try:
            if platform.system() != "Windows" and dev.is_kernel_driver_active(interface_number):
                dev.detach_kernel_driver(interface_number)
        except (NotImplementedError, AttributeError):
            pass
        try:
            self.usb_util.claim_interface(dev, interface_number)
            self.claimed = True
        except Exception:
            self.claimed = False

    def query(self, unit, selector, query, size, payload=None):
        if self.target is None:
            self.target = self.select_target()
        dev = self.target["dev"]
        interface_number = self.target["interface"]
        request_type = 0xA1 if query & 0x80 else 0x21
        w_value = int(selector) << 8
        w_index = (int(unit) << 8) | int(interface_number)
        try:
            self.ensure_interface_ready(dev, interface_number)
            if query & 0x80:
                data = dev.ctrl_transfer(request_type, int(query), w_value, w_index, int(size),
                                         timeout=self.args.timeout_ms)
                return bytes(data)
            if payload is None or len(payload) != size:
                raise UvcXuError("SET_CUR payload length must be {}".format(size))
            written = dev.ctrl_transfer(request_type, int(query), w_value, w_index, payload,
                                        timeout=self.args.timeout_ms)
            if int(written) != int(size):
                raise UvcXuError("short SET_CUR write: {} != {}".format(written, size))
            return b""
        except Exception as exc:
            hint = ""
            if platform.system() == "Windows":
                hint = "; on Windows pyusb needs a libusb/WinUSB-compatible driver for the device/interface"
            raise UvcXuError("pyusb control transfer failed: {}{}".format(exc, hint)) from exc

    def close(self):
        if self.target is None or not self.claimed:
            return
        try:
            self.usb_util.release_interface(self.target["dev"], self.target["interface"])
        except Exception:
            pass
        self.claimed = False


class WindowsKsBackend:
    name = "windows-ks"

    KSPROPERTY_TYPE_GET = 0x00000001
    KSPROPERTY_TYPE_SET = 0x00000002
    KSPROPERTY_TYPE_BASICSUPPORT = 0x00000200
    KSPROPERTY_TYPE_TOPOLOGY = 0x10000000

    def __init__(self, args):
        if platform.system() != "Windows":
            raise UvcXuError("windows-ks backend is only available on Windows")
        self.args = args
        self.target = None
        self.com = self._load_com_types()
        self.xu_guid = self.com["GUID"]("{" + parse_guid(args.xu_guid or DEFAULT_XU_GUID) + "}")

    def _load_com_types(self):
        try:
            import comtypes
            from comtypes import GUID, IUnknown, COMMETHOD, HRESULT
            from comtypes.client import CreateObject
        except ImportError as exc:
            raise UvcXuError("windows-ks backend requires: python -m pip install comtypes") from exc

        POINTER = ctypes.POINTER
        c_ulong = ctypes.c_ulong
        c_longlong = ctypes.c_longlong
        c_void_p = ctypes.c_void_p

        class IBindCtx(IUnknown):
            _iid_ = GUID("{0000000e-0000-0000-C000-000000000046}")
            _methods_ = []

        class IStream(IUnknown):
            _iid_ = GUID("{0000000c-0000-0000-C000-000000000046}")
            _methods_ = []

        class IMoniker(IUnknown):
            _iid_ = GUID("{0000000f-0000-0000-C000-000000000046}")
            _methods_ = []

        class IEnumMoniker(IUnknown):
            _iid_ = GUID("{00000102-0000-0000-C000-000000000046}")
            _methods_ = []

        IEnumMoniker._methods_ = [
            COMMETHOD([], HRESULT, "Next",
                      (["in"], c_ulong, "celt"),
                      (["out"], POINTER(POINTER(IMoniker)), "rgelt"),
                      (["out"], POINTER(c_ulong), "pceltFetched")),
            COMMETHOD([], HRESULT, "Skip", (["in"], c_ulong, "celt")),
            COMMETHOD([], HRESULT, "Reset"),
            COMMETHOD([], HRESULT, "Clone", (["out"], POINTER(POINTER(IEnumMoniker)), "ppenum")),
        ]

        IMoniker._methods_ = [
            COMMETHOD([], HRESULT, "GetClassID", (["out"], POINTER(GUID), "pClassID")),
            COMMETHOD([], HRESULT, "IsDirty"),
            COMMETHOD([], HRESULT, "Load", (["in"], POINTER(IStream), "pStm")),
            COMMETHOD([], HRESULT, "Save",
                      (["in"], POINTER(IStream), "pStm"),
                      (["in"], ctypes.c_int, "fClearDirty")),
            COMMETHOD([], HRESULT, "GetSizeMax", (["out"], POINTER(c_longlong), "pcbSize")),
            COMMETHOD([], HRESULT, "BindToObject",
                      (["in"], POINTER(IBindCtx), "pbc"),
                      (["in"], POINTER(IMoniker), "pmkToLeft"),
                      (["in"], POINTER(GUID), "riidResult"),
                      (["out"], POINTER(POINTER(IUnknown)), "ppvResult")),
            COMMETHOD([], HRESULT, "BindToStorage",
                      (["in"], POINTER(IBindCtx), "pbc"),
                      (["in"], POINTER(IMoniker), "pmkToLeft"),
                      (["in"], POINTER(GUID), "riid"),
                      (["out"], POINTER(POINTER(IUnknown)), "ppvObj")),
            COMMETHOD([], HRESULT, "Reduce"),
            COMMETHOD([], HRESULT, "ComposeWith"),
            COMMETHOD([], HRESULT, "Enum"),
            COMMETHOD([], HRESULT, "IsEqual"),
            COMMETHOD([], HRESULT, "Hash"),
            COMMETHOD([], HRESULT, "IsRunning"),
            COMMETHOD([], HRESULT, "GetTimeOfLastChange"),
            COMMETHOD([], HRESULT, "Inverse"),
            COMMETHOD([], HRESULT, "CommonPrefixWith"),
            COMMETHOD([], HRESULT, "RelativePathTo"),
            COMMETHOD([], HRESULT, "GetDisplayName",
                      (["in"], POINTER(IBindCtx), "pbc"),
                      (["in"], POINTER(IMoniker), "pmkToLeft"),
                      (["out"], POINTER(ctypes.c_wchar_p), "ppszDisplayName")),
        ]

        class ICreateDevEnum(IUnknown):
            _iid_ = GUID("{29840822-5B84-11D0-BD3B-00A0C911CE86}")
            _methods_ = [
                COMMETHOD([], HRESULT, "CreateClassEnumerator",
                          (["in"], POINTER(GUID), "clsidDeviceClass"),
                          (["out"], POINTER(POINTER(IEnumMoniker)), "ppEnumMoniker"),
                          (["in"], c_ulong, "dwFlags")),
            ]

        class KsTopologyConnection(ctypes.Structure):
            _fields_ = [
                ("from_node", c_ulong),
                ("from_node_pin", c_ulong),
                ("to_node", c_ulong),
                ("to_node_pin", c_ulong),
            ]

        class IKsTopologyInfo(IUnknown):
            _iid_ = GUID("{720D4AC0-7533-11D0-A5D6-28DB04C10000}")
            _methods_ = [
                COMMETHOD([], HRESULT, "get_NumCategories", (["out"], POINTER(c_ulong), "pdwNumCategories")),
                COMMETHOD([], HRESULT, "get_Category",
                          (["in"], c_ulong, "dwIndex"),
                          (["out"], POINTER(GUID), "pCategory")),
                COMMETHOD([], HRESULT, "get_NumConnections", (["out"], POINTER(c_ulong), "pdwNumConnections")),
                COMMETHOD([], HRESULT, "get_ConnectionInfo",
                          (["in"], c_ulong, "dwIndex"),
                          (["out"], POINTER(KsTopologyConnection), "pConnectionInfo")),
                COMMETHOD([], HRESULT, "get_NodeName",
                          (["in"], c_ulong, "dwNodeId"),
                          (["out"], ctypes.c_wchar_p, "pwchNodeName"),
                          (["in"], c_ulong, "dwBufSize"),
                          (["out"], POINTER(c_ulong), "pdwNameLen")),
                COMMETHOD([], HRESULT, "get_NumNodes", (["out"], POINTER(c_ulong), "pdwNumNodes")),
                COMMETHOD([], HRESULT, "get_NodeType",
                          (["in"], c_ulong, "dwNodeId"),
                          (["out"], POINTER(GUID), "pNodeType")),
                COMMETHOD([], HRESULT, "CreateNodeInstance",
                          (["in"], c_ulong, "dwNodeId"),
                          (["in"], POINTER(GUID), "iid"),
                          (["out"], POINTER(POINTER(IUnknown)), "ppvObject")),
            ]

        class KsProperty(ctypes.Structure):
            _fields_ = [
                ("set", GUID),
                ("id", c_ulong),
                ("flags", c_ulong),
            ]

        class KsNodeProperty(ctypes.Structure):
            _fields_ = [
                ("property", KsProperty),
                ("node_id", c_ulong),
                ("reserved", c_ulong),
            ]

        class IKsControl(IUnknown):
            _iid_ = GUID("{28F54685-06FD-11D2-B27A-00A0C9223196}")
            _methods_ = [
                COMMETHOD([], HRESULT, "KsProperty",
                          (["in"], POINTER(KsProperty), "Property"),
                          (["in"], c_ulong, "PropertyLength"),
                          (["in", "out"], c_void_p, "PropertyData"),
                          (["in"], c_ulong, "DataLength"),
                          (["out"], POINTER(c_ulong), "BytesReturned")),
                COMMETHOD([], HRESULT, "KsMethod"),
                COMMETHOD([], HRESULT, "KsEvent"),
            ]

        return {
            "GUID": GUID,
            "IBindCtx": IBindCtx,
            "IUnknown": IUnknown,
            "CreateObject": CreateObject,
            "ICreateDevEnum": ICreateDevEnum,
            "IEnumMoniker": IEnumMoniker,
            "IKsTopologyInfo": IKsTopologyInfo,
            "IKsControl": IKsControl,
            "KsProperty": KsProperty,
            "KsNodeProperty": KsNodeProperty,
            "CLSID_SystemDeviceEnum": GUID("{62BE5D10-60EB-11d0-BD3B-00A0C911CE86}"),
            "CLSID_VideoInputDeviceCategory": GUID("{860BB310-5D01-11d0-BD3B-00A0C911CE86}"),
        }

    def _format_com_error(self, exc):
        hresult = getattr(exc, "hresult", None)
        if hresult is None and getattr(exc, "args", None):
            hresult = exc.args[0]
        if isinstance(hresult, int):
            return "HRESULT 0x{:08x}: {}".format(hresult & 0xFFFFFFFF, exc)
        return str(exc)

    def _new_node_property(self, node_id, selector, flags):
        node = self.com["KsNodeProperty"](
            self.com["KsProperty"](self.xu_guid, int(selector), int(flags) | self.KSPROPERTY_TYPE_TOPOLOGY),
            int(node_id),
            0,
        )
        return node

    def _ks_property(self, ks, node_id, selector, flags, size, payload=None):
        buf_len = max(int(size), 1)
        buf = (ctypes.c_ubyte * buf_len)()
        if payload is not None:
            if len(payload) != size:
                raise UvcXuError("payload length {} does not match query size {}".format(len(payload), size))
            for idx, value in enumerate(payload):
                buf[idx] = value

        node = self._new_node_property(node_id, selector, flags)
        try:
            ks.KsProperty(
                ctypes.cast(ctypes.byref(node), ctypes.POINTER(self.com["KsProperty"])),
                ctypes.sizeof(node),
                ctypes.cast(buf, ctypes.c_void_p),
                int(size),
            )
        except Exception as exc:
            raise UvcXuError("Windows KS XU query failed: {}".format(self._format_com_error(exc))) from exc
        return bytes(buf[:size])

    def _basic_support(self, ks, node_id, selector):
        raw = self._ks_property(
            ks,
            node_id,
            selector,
            self.KSPROPERTY_TYPE_BASICSUPPORT,
            4,
        )
        return struct.unpack("<I", raw)[0]

    def _uvc_info_from_basic_support(self, flags):
        info = 0
        if flags & self.KSPROPERTY_TYPE_GET:
            info |= 0x01
        if flags & self.KSPROPERTY_TYPE_SET:
            info |= 0x02
        return info

    def _create_bind_ctx(self):
        bind_ctx = ctypes.POINTER(self.com["IBindCtx"])()
        hr = ctypes.oledll.ole32.CreateBindCtx(0, ctypes.byref(bind_ctx))
        if hr != 0:
            raise UvcXuError("CreateBindCtx failed: HRESULT 0x{:08x}".format(hr & 0xFFFFFFFF))
        return bind_ctx

    def _moniker_display_name(self, moniker):
        try:
            return moniker.GetDisplayName(self._create_bind_ctx(), None)
        except Exception:
            return ""

    def _vid_pid_from_display_name(self, display_name):
        match = re.search(r"vid_([0-9a-fA-F]{4})&pid_([0-9a-fA-F]{4})", display_name or "")
        if not match:
            return None, None
        return int(match.group(1), 16), int(match.group(2), 16)

    def _iter_filter_monikers(self):
        dev_enum = self.com["CreateObject"](
            self.com["CLSID_SystemDeviceEnum"],
            interface=self.com["ICreateDevEnum"],
        )
        enum = dev_enum.CreateClassEnumerator(
            ctypes.byref(self.com["CLSID_VideoInputDeviceCategory"]),
            0,
        )
        idx = 0
        while True:
            moniker, fetched = enum.Next(1)
            if fetched != 1 or not moniker:
                break
            display_name = self._moniker_display_name(moniker)
            vid, pid = self._vid_pid_from_display_name(display_name)
            if self.args.vid is not None and vid != self.args.vid:
                idx += 1
                continue
            if self.args.pid is not None and pid != self.args.pid:
                idx += 1
                continue
            yield idx, moniker, display_name, vid, pid
            idx += 1

    def _entry_supports_expected_operation(self, info):
        if not (info & 0x01):
            return False
        if expected_selector_requires_set(self.args) and not (info & 0x02):
            return False
        return True

    def _probe_filter(self, filter_index, moniker, display_name, vid, pid):
        try:
            unknown = moniker.BindToObject(
                None,
                None,
                ctypes.byref(self.com["IKsTopologyInfo"]._iid_),
            )
            topo = unknown.QueryInterface(self.com["IKsTopologyInfo"])
            ks = unknown.QueryInterface(self.com["IKsControl"])
        except Exception as exc:
            return [{
                "backend": self.name,
                "filter_index": filter_index,
                "vid": vid,
                "pid": pid,
                "device_path": display_name,
                "xu_supported": False,
                "xu_error": self._format_com_error(exc),
            }]

        expected_selector = expected_selector_for_args(self.args)
        node_ids = [self.args.node_id] if self.args.node_id is not None else range(int(topo.get_NumNodes()))
        entries = []
        for node_id in node_ids:
            try:
                basic_flags = self._basic_support(ks, node_id, expected_selector)
                info = self._uvc_info_from_basic_support(basic_flags)
                node_type = str(topo.get_NodeType(node_id))
                entries.append({
                    "backend": self.name,
                    "filter_index": filter_index,
                    "vid": vid,
                    "pid": pid,
                    "device_path": display_name,
                    "node_id": int(node_id),
                    "node_type": node_type,
                    "xu_guid": str(self.xu_guid),
                    "xu_info": info,
                    "xu_basic_support": basic_flags,
                    "xu_supported": self._entry_supports_expected_operation(info),
                    "unknown": unknown,
                    "topo": topo,
                    "ks": ks,
                })
            except Exception:
                continue
        if not entries and self.args.node_id is not None:
            return [{
                "backend": self.name,
                "filter_index": filter_index,
                "vid": vid,
                "pid": pid,
                "device_path": display_name,
                "node_id": int(self.args.node_id),
                "xu_guid": str(self.xu_guid),
                "xu_supported": False,
                "xu_error": "node does not expose the requested XU selector",
            }]
        return entries

    def list_targets(self):
        entries = []
        for filter_index, moniker, display_name, vid, pid in self._iter_filter_monikers():
            entries.extend(self._probe_filter(filter_index, moniker, display_name, vid, pid))
        return entries

    def select_target(self):
        entries = self.list_targets()
        if self.args.list:
            return None
        supported = [entry for entry in entries if entry.get("xu_supported")]
        if self.args.index is not None:
            if self.args.index < 0 or self.args.index >= len(entries):
                print_target_list(entries, stream=sys.stderr)
                raise UvcXuError("--index is out of range")
            entry = entries[self.args.index]
            if not entry.get("xu_supported"):
                print_target_list([entry], stream=sys.stderr)
                raise UvcXuError("selected Windows KS node does not support the requested ZXCZ XU selector")
            return entry
        if len(supported) == 1:
            return supported[0]
        print_target_list(entries, stream=sys.stderr)
        if not supported:
            raise UvcXuError("no Windows KS node reported the requested ZXCZ XU selector")
        raise UvcXuError("multiple matching Windows KS nodes; pass --index or --node-id")

    def query(self, unit, selector, query, size, payload=None):
        if int(unit) != int(self.args.unit_id):
            raise UvcXuError("windows-ks uses KS topology node ids; --unit-id must remain the device XU unit id")
        if self.target is None:
            self.target = self.select_target()
        ks = self.target["ks"]
        node_id = self.target["node_id"]

        if query == UVC_GET_LEN:
            expected_len = EXPECTED_SELECTOR_LENGTHS.get(selector)
            if expected_len is None:
                raise UvcXuError("Windows KS backend does not know selector 0x{:02x} length".format(selector))
            return struct.pack("<H", expected_len)
        if query == UVC_GET_INFO:
            basic_flags = self._basic_support(ks, node_id, selector)
            return bytes([self._uvc_info_from_basic_support(basic_flags)])
        if query in U32_CAPABILITY_QUERY_FIELDS:
            spec = U32_CONTROL_SPECS.get(selector)
            if spec is None:
                raise UvcXuError("Windows KS backend does not know selector 0x{:02x} capabilities".format(selector))
            if selector == SELECTOR_EXPOSURE_TIME:
                if int(size) != EXPOSURE_RANGE_CONTROL_LEN:
                    raise UvcXuError("selector 0x{:02x} capability length must be {}".format(
                        selector, EXPOSURE_RANGE_CONTROL_LEN))
                exposure_capabilities = {
                    UVC_GET_MIN: (250, 250),
                    UVC_GET_MAX: (10000, 10000),
                    UVC_GET_RES: (1, 1),
                    UVC_GET_DEF: (10000, 250),
                }
                return struct.pack("<II", *exposure_capabilities[query])
            if int(size) != U32_CONTROL_LEN:
                raise UvcXuError("selector 0x{:02x} capability length must be {}".format(
                    selector, U32_CONTROL_LEN))
            # IKsControl exposes GET_CUR/SET_CUR, not the raw UVC range requests.
            return struct.pack("<I", int(spec[U32_CAPABILITY_QUERY_FIELDS[query]]))
        if query == UVC_GET_CUR:
            return self._ks_property(ks, node_id, selector, self.KSPROPERTY_TYPE_GET, size)
        if query == UVC_SET_CUR:
            self._ks_property(ks, node_id, selector, self.KSPROPERTY_TYPE_SET, size, payload=payload)
            return b""
        raise UvcXuError("Windows KS backend supports GET_LEN/GET_INFO/GET_CUR/SET_CUR only")

    def close(self):
        self.target = None


def build_backend(args):
    backend = args.backend
    if backend == "auto":
        backend = "linux-ioctl" if platform.system() == "Linux" else "windows-ks"
    if backend == "linux-ioctl":
        if platform.system() != "Linux":
            raise UvcXuError("linux-ioctl backend is only available on Linux")
        return LinuxIoctlBackend(args)
    if backend == "windows-ks":
        return WindowsKsBackend(args)
    if backend == "pyusb":
        return PyUsbBackend(args)
    raise UvcXuError("unsupported backend: {}".format(backend))


def xu_get_cur(backend, unit, selector, size):
    data = backend.query(unit, selector, UVC_GET_CUR, size)
    if len(data) != size:
        raise UvcXuError("GET_CUR selector 0x{:02x} length mismatch: {} != {}".format(selector, len(data), size))
    return data


def xu_set_cur(backend, unit, selector, payload):
    backend.query(unit, selector, UVC_SET_CUR, len(payload), payload=payload)


def xu_get_u32(backend, unit, selector, query):
    payload = backend.query(unit, selector, query, U32_CONTROL_LEN)
    if len(payload) != U32_CONTROL_LEN:
        raise UvcXuError(
            "selector 0x{:02x} query 0x{:02x} length mismatch: {} != {}".format(
                selector, query, len(payload), U32_CONTROL_LEN))
    return struct.unpack("<I", payload)[0]


def xu_get_s32(backend, unit, selector, query):
    payload = backend.query(unit, selector, query, CPU_TEMPERATURE_CONTROL_LEN)
    if len(payload) != CPU_TEMPERATURE_CONTROL_LEN:
        raise UvcXuError(
            "selector 0x{:02x} query 0x{:02x} length mismatch: {} != {}".format(
                selector, query, len(payload), CPU_TEMPERATURE_CONTROL_LEN))
    return struct.unpack("<i", payload)[0]


def xu_get_exposure_range(backend, unit, selector, query):
    payload = backend.query(unit, selector, query, EXPOSURE_RANGE_CONTROL_LEN)
    if len(payload) != EXPOSURE_RANGE_CONTROL_LEN:
        raise UvcXuError(
            "selector 0x{:02x} query 0x{:02x} length mismatch: {} != {}".format(
                selector, query, len(payload), EXPOSURE_RANGE_CONTROL_LEN))
    max_us, min_us = struct.unpack("<II", payload)
    return max_us, min_us


def xu_get_system_time(backend, unit, selector, query):
    payload = backend.query(unit, selector, query, SYSTEM_TIME_CONTROL_LEN)
    if len(payload) != SYSTEM_TIME_CONTROL_LEN:
        raise UvcXuError(
            "selector 0x{:02x} query 0x{:02x} length mismatch: {} != {}".format(
                selector, query, len(payload), SYSTEM_TIME_CONTROL_LEN))
    return struct.unpack("<QQ", payload)


def rc_selector_length(backend, args):
    raw = backend.query(args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_LEN, 2)
    if len(raw) != 2:
        raise UvcXuError("RC_CONFIG GET_LEN response length mismatch: {} != 2".format(len(raw)))
    return struct.unpack("<H", raw)[0]


def rc_selector_info(backend, args):
    raw = backend.query(args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_INFO, 1)
    if len(raw) != 1:
        raise UvcXuError("RC_CONFIG GET_INFO response length mismatch: {} != 1".format(len(raw)))
    return raw[0]


def rc_exchange(backend, args, request):
    if len(request) != RC_XU_FRAME_LEN:
        raise UvcXuError("RC request must be exactly {} bytes".format(RC_XU_FRAME_LEN))
    xu_set_cur(backend, args.unit_id, SELECTOR_RC_CONFIG, request)
    response = rc_parse_frame(xu_get_cur(backend, args.unit_id, SELECTOR_RC_CONFIG, RC_XU_FRAME_LEN))
    if response.get("flags", 0) & RC_FLAG_ERROR:
        status = response.get("status_code", 0xFFFF)
        detail = response.get("detail_code", 0)
        raise UvcXuError("RC {} failed: status=0x{:04x} {} detail=0x{:04x}".format(
            response.get("command_name", "command"), status,
            response.get("status_name", "UNKNOWN"), detail))
    return response


def legacy_bitrate_capabilities(backend, args):
    length_raw = backend.query(args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_LEN, 2)
    if len(length_raw) != 2:
        raise UvcXuError("BITRATE GET_LEN response length mismatch: {} != 2".format(len(length_raw)))
    length = struct.unpack("<H", length_raw)[0]
    if length != U32_CONTROL_LEN:
        raise UvcXuError("legacy BITRATE expects GET_LEN=4, got {}".format(length))
    info_raw = backend.query(args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_INFO, 1)
    if len(info_raw) != 1:
        raise UvcXuError("BITRATE GET_INFO response length mismatch: {} != 1".format(len(info_raw)))
    info = info_raw[0]
    if not (info & 0x01):
        raise UvcXuError("BITRATE does not support GET_CUR")
    result = {
        "selector": SELECTOR_RC_CONFIG,
        "selector_name": "BITRATE_LEGACY",
        "unit": LEGACY_BITRATE_SPEC["unit"],
        "length": length,
        "info": info,
        "get_supported": True,
        "set_supported": bool(info & 0x02),
        "capability_source": "device",
    }
    result.update(LEGACY_BITRATE_SPEC)
    return result


def read_legacy_bitrate(backend, args):
    capabilities = legacy_bitrate_capabilities(backend, args)
    value = xu_get_u32(backend, args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_CUR)
    result = dict(capabilities)
    result.update({
        "value": value,
        "value_kbps": value,
        "raw_hex": struct.pack("<I", value).hex(),
        "compatibility_mode": "legacy-4-byte",
    })
    return result


def set_legacy_bitrate(backend, args, value):
    capabilities = legacy_bitrate_capabilities(backend, args)
    if not capabilities["set_supported"]:
        raise UvcXuError("legacy BITRATE does not support SET_CUR")
    validate_u32_control_value(capabilities, int(value))
    xu_set_cur(backend, args.unit_id, SELECTOR_RC_CONFIG, struct.pack("<I", int(value)))
    readback = xu_get_u32(backend, args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_CUR)
    if readback != int(value):
        raise UvcXuError("legacy BITRATE SET_CUR readback mismatch: {} != {}".format(readback, value))
    result = dict(capabilities)
    result.update({
        "value": readback,
        "value_kbps": readback,
        "requested_value": int(value),
        "raw_hex": struct.pack("<I", readback).hex(),
        "compatibility_mode": "legacy-4-byte",
    })
    return result


def rc_capability_result(response):
    capability = {
        "codec_mask": None,
        "codec_names": [],
        "mode_mask": None,
        "mode_names": [],
        "stream_count": None,
        "bitrate_min_kbps": None,
        "bitrate_max_kbps": None,
        "bitrate_default_kbps": None,
    }
    for item in response.get("tlvs", []):
        name = item.get("name")
        if name in capability:
            capability[name] = item.get("value")
    if capability["codec_mask"] is not None:
        capability["codec_names"] = [name for value, name in RC_CODEC_NAMES.items()
                                       if value != RC_CODEC_AUTO and capability["codec_mask"] & (1 << value)]
    if capability["mode_mask"] is not None:
        capability["mode_names"] = [name for value, name in RC_MODE_NAMES.items()
                                     if value != RC_MODE_AUTO and capability["mode_mask"] & (1 << value)]
    result = dict(response)
    result["capability"] = capability
    return result


def read_rc_capability(backend, args):
    length = rc_selector_length(backend, args)
    if length == U32_CONTROL_LEN:
        return legacy_bitrate_capabilities(backend, args)
    if length != RC_XU_FRAME_LEN:
        raise UvcXuError("RC_CONFIG GET_LEN returned {} instead of {}".format(length, RC_XU_FRAME_LEN))
    info = rc_selector_info(backend, args)
    if not (info & 0x01) or not (info & 0x02):
        raise UvcXuError("RC_CONFIG must support GET_CUR and SET_CUR")
    request = rc_pack_frame(
        RC_CMD_GET_CAPABILITY,
        stream_id=args.rc_stream_id,
        codec=args.rc_codec,
        rc_mode=args.rc_mode,
        transaction_or_page=args.rc_transaction_id,
    )
    return rc_capability_result(rc_exchange(backend, args, request))


def read_rc_config(backend, args):
    length = rc_selector_length(backend, args)
    if length == U32_CONTROL_LEN:
        return read_legacy_bitrate(backend, args)
    if length != RC_XU_FRAME_LEN:
        raise UvcXuError("RC_CONFIG GET_LEN returned {} instead of {}".format(length, RC_XU_FRAME_LEN))
    info = rc_selector_info(backend, args)
    if (info & 0x03) != 0x03:
        raise UvcXuError("RC_CONFIG must support both SET_CUR and GET_CUR")
    request = rc_pack_frame(
        RC_CMD_GET_CONFIG,
        stream_id=args.rc_stream_id,
        codec=args.rc_codec,
        rc_mode=args.rc_mode,
        transaction_or_page=args.rc_transaction_id,
    )
    return rc_exchange(backend, args, request)


def set_rc_config(backend, args, fields, apply_now=False):
    length = rc_selector_length(backend, args)
    if length == U32_CONTROL_LEN:
        if set(fields) != {"bit_rate"}:
            raise UvcXuError("legacy selector 0x09 accepts only bit_rate")
        return set_legacy_bitrate(backend, args, fields["bit_rate"])
    if length != RC_XU_FRAME_LEN:
        raise UvcXuError("RC_CONFIG GET_LEN returned {} instead of {}".format(length, RC_XU_FRAME_LEN))
    info = rc_selector_info(backend, args)
    if (info & 0x03) != 0x03:
        raise UvcXuError("RC_CONFIG must support both SET_CUR and GET_CUR")
    flags = RC_FLAG_APPLY_NOW if apply_now else 0
    request = rc_build_config_frame(args, fields, flags=flags)
    response = rc_exchange(backend, args, request)
    result = dict(response)
    result["requested_parameters"] = dict(fields)
    result["apply_now"] = bool(apply_now)
    return result


def rc_result_bitrate(result):
    if "parameters" in result:
        parameters = result["parameters"]
        for name in ("bit_rate", "target_bit_rate", "max_bit_rate", "long_term_max_bit_rate"):
            if name in parameters:
                value = int(parameters[name])
                enriched = dict(result)
                enriched.update({
                    "value": value,
                    "value_kbps": value,
                    "bitrate_field": name,
                })
                return enriched
        raise UvcXuError("RC GET_CONFIG response contains no bitrate parameter")
    return result


def set_bitrate_control(backend, args, value):
    length = rc_selector_length(backend, args)
    if args.legacy_bitrate:
        if length == U32_CONTROL_LEN:
            return set_legacy_bitrate(backend, args, value)
        if length != RC_XU_FRAME_LEN:
            raise UvcXuError("selector 0x09 has unsupported length {}".format(length))
        capability = read_rc_capability(backend, args)
        if capability.get("capability", {}).get("bitrate_min_kbps") is not None:
            minimum = capability["capability"]["bitrate_min_kbps"]
            maximum = capability["capability"]["bitrate_max_kbps"]
            if int(value) < minimum or int(value) > maximum:
                raise UvcXuError("BITRATE value {} is outside device range {}..{}".format(value, minimum, maximum))
        xu_set_cur(backend, args.unit_id, SELECTOR_RC_CONFIG, struct.pack("<I", int(value)))
        readback = xu_get_u32(backend, args.unit_id, SELECTOR_RC_CONFIG, UVC_GET_CUR)
        if readback != int(value):
            raise UvcXuError("legacy BITRATE SET_CUR readback mismatch: {} != {}".format(readback, value))
        return {
            "selector": SELECTOR_RC_CONFIG,
            "selector_name": "BITRATE_LEGACY",
            "value": readback,
            "value_kbps": readback,
            "requested_value": int(value),
            "raw_hex": struct.pack("<I", readback).hex(),
            "compatibility_mode": "legacy-4-byte",
            "capability": capability.get("capability", {}),
        }
    if length == U32_CONTROL_LEN:
        return set_legacy_bitrate(backend, args, value)
    if length != RC_XU_FRAME_LEN:
        raise UvcXuError("RC_CONFIG GET_LEN returned {} instead of {}".format(length, RC_XU_FRAME_LEN))
    capability = read_rc_capability(backend, args)
    cap = capability.get("capability", {})
    minimum = cap.get("bitrate_min_kbps")
    maximum = cap.get("bitrate_max_kbps")
    if minimum is not None and (int(value) < int(minimum) or int(value) > int(maximum)):
        raise UvcXuError("RC bit_rate value {} is outside device range {}..{}".format(value, minimum, maximum))
    result = set_rc_config(backend, args, {"bit_rate": int(value)}, apply_now=not args.rc_staged)
    result["capability"] = cap
    return rc_result_bitrate(result)


def rc_command(backend, args, command):
    length = rc_selector_length(backend, args)
    if length != RC_XU_FRAME_LEN:
        raise UvcXuError("RC command requires the 60-byte selector 0x09 protocol, got length {}".format(length))
    info = rc_selector_info(backend, args)
    if not (info & 0x03):
        raise UvcXuError("RC_CONFIG does not support GET/SET")
    request = rc_pack_frame(
        command,
        stream_id=args.rc_stream_id,
        codec=args.rc_codec,
        rc_mode=args.rc_mode,
        transaction_or_page=args.rc_transaction_id,
    )
    return rc_exchange(backend, args, request)


def imu_exchange(backend, args, request):
    xu_set_cur(backend, args.unit_id, SELECTOR_IMU_CONFIG, request)
    response = imu_parse_frame(xu_get_cur(
        backend, args.unit_id, SELECTOR_IMU_CONFIG, IMU_XU_FRAME_LEN))
    if response.get("flags", 0) & RC_FLAG_ERROR:
        message = "IMU {} failed: status=0x{:04x} {}".format(
            response.get("command_name", "command"), response.get("status_code", 0xFFFF),
            response.get("status_name", "UNKNOWN"))
        if response.get("status_code") == 0x000B:
            if response.get("command") != IMU_CMD_GET_CAPABILITY:
                message += "; start video streaming to initialize the IMU, then retry"
            message += ("; check device-side uvc_app2 logs and /dev/motionsensor_chip, "
                        "and ensure uvc_app2 and motionsensor_chip.ko are compatible")
        raise UvcXuError(message)
    return response


def imu_check_selector(backend, args):
    raw = backend.query(args.unit_id, SELECTOR_IMU_CONFIG, UVC_GET_LEN, 2)
    length = struct.unpack("<H", raw)[0] if len(raw) == 2 else -1
    if length != IMU_XU_FRAME_LEN:
        raise UvcXuError("IMU_CONFIG GET_LEN returned {} instead of {}".format(length, IMU_XU_FRAME_LEN))
    info = backend.query(args.unit_id, SELECTOR_IMU_CONFIG, UVC_GET_INFO, 1)
    if len(info) != 1 or (info[0] & 0x03) != 0x03:
        raise UvcXuError("IMU_CONFIG must support GET_CUR and SET_CUR")


def read_imu_config(backend, args):
    imu_check_selector(backend, args)
    result = imu_exchange(backend, args, imu_pack_frame(
        IMU_CMD_GET_CONFIG, transaction_or_page=args.imu_transaction_id))
    if result["flags"] & RC_FLAG_MORE:
        base_page = dict(result)
        aaf_page = imu_exchange(backend, args, imu_pack_frame(IMU_CMD_READ_PAGE, transaction_or_page=1))
        if aaf_page["flags"] & RC_FLAG_MORE:
            raise UvcXuError("unexpected extra IMU configuration page")
        result["pages"] = [base_page, aaf_page]
        result["parameters"] = dict(base_page["parameters"], **aaf_page["parameters"])
        result["values"] = dict(base_page.get("values", {}), **aaf_page.get("values", {}))
        result["field_mask"] |= aaf_page["field_mask"]
    return result


def read_imu_capability(backend, args):
    imu_check_selector(backend, args)
    return imu_exchange(backend, args, imu_pack_frame(
        IMU_CMD_GET_CAPABILITY, transaction_or_page=args.imu_transaction_id))


def read_imu_page(backend, args):
    imu_check_selector(backend, args)
    return imu_exchange(backend, args, imu_pack_frame(
        IMU_CMD_READ_PAGE, transaction_or_page=args.imu_transaction_id))


def set_imu_config(backend, args):
    imu_check_selector(backend, args)
    fields = imu_parse_field_values(args.imu_field)
    flags = RC_FLAG_APPLY_NOW if args.imu_apply_now else 0
    result = imu_exchange(backend, args, imu_build_config_frame(args, fields, flags=flags))
    result["requested_parameters"] = fields
    result["apply_now"] = bool(args.imu_apply_now)
    return result


def imu_command(backend, args, command):
    imu_check_selector(backend, args)
    return imu_exchange(backend, args, imu_pack_frame(
        command, transaction_or_page=args.imu_transaction_id))


def read_u32_control_capabilities(backend, args, selector):
    expected_name = SELECTOR_NAMES.get(selector, "UNKNOWN")
    length_raw = backend.query(args.unit_id, selector, UVC_GET_LEN, 2)
    if len(length_raw) != 2:
        raise UvcXuError("{} GET_LEN response length mismatch: {} != 2".format(expected_name, len(length_raw)))
    length = struct.unpack("<H", length_raw)[0]
    if length != U32_CONTROL_LEN:
        raise UvcXuError("{} GET_LEN returned {} instead of {}".format(
            expected_name, length, U32_CONTROL_LEN))

    info_raw = backend.query(args.unit_id, selector, UVC_GET_INFO, 1)
    if len(info_raw) != 1:
        raise UvcXuError("{} GET_INFO response length mismatch: {} != 1".format(expected_name, len(info_raw)))
    info = info_raw[0]
    if not (info & 0x01):
        raise UvcXuError("{} does not support GET_CUR".format(expected_name))

    capabilities = {
        "selector": selector,
        "selector_name": expected_name,
        "unit": U32_CONTROL_SPECS[selector]["unit"],
        "length": length,
        "info": info,
        "get_supported": True,
        "set_supported": bool(info & 0x02),
        "capability_source": "protocol" if getattr(backend, "name", "") == "windows-ks" else "device",
    }
    for field, query in U32_CAPABILITY_QUERIES:
        capabilities[field] = xu_get_u32(backend, args.unit_id, selector, query)

    if capabilities["minimum"] > capabilities["maximum"]:
        raise UvcXuError("{} reports minimum greater than maximum".format(expected_name))
    if capabilities["resolution"] == 0:
        raise UvcXuError("{} reports zero resolution".format(expected_name))
    return capabilities


def read_exposure_range_capabilities(backend, args):
    selector = SELECTOR_EXPOSURE_TIME
    expected_name = SELECTOR_NAMES[selector]
    length_raw = backend.query(args.unit_id, selector, UVC_GET_LEN, 2)
    if len(length_raw) != 2:
        raise UvcXuError("{} GET_LEN response length mismatch: {} != 2".format(expected_name, len(length_raw)))
    length = struct.unpack("<H", length_raw)[0]
    if length != EXPOSURE_RANGE_CONTROL_LEN:
        raise UvcXuError("{} GET_LEN returned {} instead of {}".format(
            expected_name, length, EXPOSURE_RANGE_CONTROL_LEN))

    info_raw = backend.query(args.unit_id, selector, UVC_GET_INFO, 1)
    if len(info_raw) != 1:
        raise UvcXuError("{} GET_INFO response length mismatch: {} != 1".format(expected_name, len(info_raw)))
    info = info_raw[0]
    if not (info & 0x01):
        raise UvcXuError("{} does not support GET_CUR".format(expected_name))

    pairs = {}
    for field, query in U32_CAPABILITY_QUERIES:
        max_us, min_us = xu_get_exposure_range(backend, args.unit_id, selector, query)
        pairs[field] = {"max_us": max_us, "min_us": min_us}

    minimum = pairs["minimum"]["min_us"]
    maximum = pairs["maximum"]["max_us"]
    resolution = pairs["resolution"]["max_us"]
    default = pairs["default"]["max_us"]
    if minimum > maximum:
        raise UvcXuError("{} reports minimum greater than maximum".format(expected_name))
    if resolution == 0 or pairs["resolution"]["min_us"] == 0:
        raise UvcXuError("{} reports zero resolution".format(expected_name))

    return {
        "selector": selector,
        "selector_name": expected_name,
        "unit": "us",
        "length": length,
        "info": info,
        "get_supported": True,
        "set_supported": bool(info & 0x02),
        "minimum": minimum,
        "maximum": maximum,
        "resolution": resolution,
        "default": default,
        "minimum_pair": pairs["minimum"],
        "maximum_pair": pairs["maximum"],
        "resolution_pair": pairs["resolution"],
        "default_pair": pairs["default"],
        "capability_source": "protocol" if getattr(backend, "name", "") == "windows-ks" else "device",
    }


def u32_control_result(capabilities, value):
    result = dict(capabilities)
    result["value"] = int(value)
    result["raw_hex"] = struct.pack("<I", int(value)).hex()
    if result["selector"] == SELECTOR_SYSTEM_GAIN:
        result["gain_multiplier"] = float(value) / 1024.0
    if result["selector"] == SELECTOR_EXPOSURE_TIME:
        result["value_ms"] = float(value) / 1000.0
    if result["selector"] == SELECTOR_BITRATE:
        result["value_mbps"] = float(value) / 1024.0
    return result


def exposure_range_result(capabilities, max_us, min_us):
    result = dict(capabilities)
    result["max_us"] = int(max_us)
    result["min_us"] = int(min_us)
    result["value"] = int(max_us)
    result["raw_hex"] = struct.pack("<II", int(max_us), int(min_us)).hex()
    result["value_ms"] = float(max_us) / 1000.0
    result["min_ms"] = float(min_us) / 1000.0
    return result


def read_u32_control(backend, args, selector):
    capabilities = read_u32_control_capabilities(backend, args, selector)
    value = xu_get_u32(backend, args.unit_id, selector, UVC_GET_CUR)
    return u32_control_result(capabilities, value)


def read_exposure_range_control(backend, args):
    capabilities = read_exposure_range_capabilities(backend, args)
    max_us, min_us = xu_get_exposure_range(backend, args.unit_id, SELECTOR_EXPOSURE_TIME, UVC_GET_CUR)
    if min_us > max_us:
        raise UvcXuError("EXPOSURE_TIME GET_CUR reports min_us greater than max_us")
    return exposure_range_result(capabilities, max_us, min_us)


def validate_u32_control_value(capabilities, value):
    selector_name = capabilities["selector_name"]
    minimum = capabilities["minimum"]
    maximum = capabilities["maximum"]
    resolution = capabilities["resolution"]
    if value < minimum or value > maximum:
        raise UvcXuError("{} value {} is outside device range {}..{}".format(
            selector_name, value, minimum, maximum))
    if (value - minimum) % resolution != 0:
        raise UvcXuError("{} value {} does not match device resolution {}".format(
            selector_name, value, resolution))


def set_u32_control(backend, args, selector, value):
    capabilities = read_u32_control_capabilities(backend, args, selector)
    if not capabilities["set_supported"]:
        raise UvcXuError("{} does not support SET_CUR".format(capabilities["selector_name"]))
    validate_u32_control_value(capabilities, value)

    xu_set_cur(backend, args.unit_id, selector, struct.pack("<I", int(value)))
    readback = xu_get_u32(backend, args.unit_id, selector, UVC_GET_CUR)
    if readback != int(value):
        raise UvcXuError("{} SET_CUR readback mismatch: {} != {}".format(
            capabilities["selector_name"], readback, value))

    result = u32_control_result(capabilities, readback)
    result["requested_value"] = int(value)
    return result


def validate_exposure_range_values(capabilities, min_us, max_us):
    if min_us < capabilities["minimum"] or max_us > capabilities["maximum"]:
        raise UvcXuError("EXPOSURE_TIME range {}..{} is outside device range {}..{}".format(
            min_us, max_us, capabilities["minimum"], capabilities["maximum"]))
    if min_us > max_us:
        raise UvcXuError("EXPOSURE_TIME min_us {} is greater than max_us {}".format(min_us, max_us))
    resolution = capabilities["resolution"]
    if ((min_us - capabilities["minimum"]) % resolution != 0 or
            (max_us - capabilities["minimum"]) % resolution != 0):
        raise UvcXuError("EXPOSURE_TIME range does not match device resolution {}".format(resolution))


def set_exposure_range(backend, args, min_us, max_us):
    capabilities = read_exposure_range_capabilities(backend, args)
    if not capabilities["set_supported"]:
        raise UvcXuError("EXPOSURE_TIME does not support SET_CUR")
    validate_exposure_range_values(capabilities, int(min_us), int(max_us))

    xu_set_cur(backend, args.unit_id, SELECTOR_EXPOSURE_TIME,
        struct.pack("<II", int(max_us), int(min_us)))
    readback_max, readback_min = xu_get_exposure_range(
        backend, args.unit_id, SELECTOR_EXPOSURE_TIME, UVC_GET_CUR)
    if (readback_max, readback_min) != (int(max_us), int(min_us)):
        raise UvcXuError("EXPOSURE_TIME SET_CUR readback mismatch: max/min {}..{} != {}..{}".format(
            readback_min, readback_max, min_us, max_us))

    result = exposure_range_result(capabilities, readback_max, readback_min)
    result["requested_max_us"] = int(max_us)
    result["requested_min_us"] = int(min_us)
    result["payload_length"] = EXPOSURE_RANGE_CONTROL_LEN
    return result


def set_exposure_max_compat(backend, args, max_us):
    capabilities = read_exposure_range_capabilities(backend, args)
    if not capabilities["set_supported"]:
        raise UvcXuError("EXPOSURE_TIME does not support SET_CUR")
    value = int(max_us)
    validate_exposure_range_values(capabilities, value, value)

    # Windows KS (usbvideo.sys) enforces that a SET_CUR payload length matches
    # the XU control's declared length (8 bytes for selector 0x07); the
    # historical 4-byte "max-only" frame is rejected there with
    # ERROR_INSUFFICIENT_BUFFER (HRESULT 0x8007007a). Send the full 8-byte frame
    # with min==max: the device maps a min==max range to its single fixed
    # exposure callback (see uvc_v6_xu_data_exposure), so the legacy
    # "set a fixed exposure time" semantics are preserved on every backend.
    xu_set_cur(backend, args.unit_id, SELECTOR_EXPOSURE_TIME, struct.pack("<II", value, value))
    readback_max, readback_min = xu_get_exposure_range(
        backend, args.unit_id, SELECTOR_EXPOSURE_TIME, UVC_GET_CUR)
    if readback_max != value or readback_min != value:
        raise UvcXuError("EXPOSURE_TIME max-only SET_CUR readback mismatch: max/min {}..{}".format(
            readback_min, readback_max))

    result = exposure_range_result(capabilities, readback_max, readback_min)
    result["requested_max_us"] = value
    result["requested_min_us"] = value
    result["payload_length"] = EXPOSURE_RANGE_CONTROL_LEN
    result["compatibility_mode"] = "max-only"
    return result


def read_calib_info(backend, args):
    payload = xu_get_cur(backend, args.unit_id, SELECTOR_CALIB_INFO, ZXCZ_XU_INFO_LEN)
    schema_version, calibration_version, payload_crc32, payload_length = struct.unpack("<HHII", payload[:12])
    return {
        "schema_version": schema_version,
        "calibration_version": calibration_version,
        "payload_crc32": payload_crc32,
        "payload_length": payload_length,
        "status_code": payload[12],
        "raw_hex": payload.hex(),
    }


def read_calib_status(backend, args):
    payload = xu_get_cur(backend, args.unit_id, SELECTOR_CALIB_STATUS, ZXCZ_XU_STATUS_LEN)
    state, status_code, detail_code, received_length = struct.unpack("<BBHI", payload)
    return {
        "state": state,
        "state_name": {
            0: "IDLE",
            1: "RECEIVING",
            2: "READY",
            3: "ERROR",
        }.get(state, "UNKNOWN"),
        "status_code": status_code,
        "detail_code": detail_code,
        "received_length": received_length,
        "raw_hex": payload.hex(),
    }


def pack_read_chunk_command(session_id, offset, read_size):
    return struct.pack(
        "<BBHIII",
        ZXCZ_XU_CMD_READ_CHUNK,
        0,
        0,
        int(session_id),
        int(offset),
        int(read_size),
    )


def unpack_transfer(payload, expected_session_id, expected_offset):
    if len(payload) != ZXCZ_XU_TRANSFER_LEN:
        raise UvcXuError("TRANSFER length mismatch: {} != {}".format(len(payload), ZXCZ_XU_TRANSFER_LEN))
    session_id, offset, chunk_len, chunk_crc16 = struct.unpack("<IIHH", payload[:12])
    if chunk_len == 0 or chunk_len > ZXCZ_XU_TRANSFER_DATA_MAX:
        raise UvcXuError("TRANSFER chunk_len out of range: {}".format(chunk_len))
    data = payload[12:12 + chunk_len]
    actual_crc16 = crc16_modbus(data)
    if actual_crc16 != chunk_crc16:
        raise UvcXuError("TRANSFER chunk crc16 mismatch: {:#06x} != {:#06x}".format(actual_crc16, chunk_crc16))
    if session_id != int(expected_session_id):
        raise UvcXuError("TRANSFER session_id mismatch: {} != {}".format(session_id, expected_session_id))
    if offset != int(expected_offset):
        raise UvcXuError("TRANSFER offset mismatch: {} != {}".format(offset, expected_offset))
    return {
        "session_id": session_id,
        "offset": offset,
        "chunk_len": chunk_len,
        "chunk_crc16": chunk_crc16,
        "data": data,
        "raw_hex": payload.hex(),
    }


def read_calibration_blob(backend, args, session_id=None):
    info = read_calib_info(backend, args)
    total = int(info["payload_length"])
    if total <= 0:
        raise UvcXuError("device reports no active calibration blob")
    if total > int(args.max_blob_size):
        raise UvcXuError("reported blob length {} exceeds --max-blob-size {}".format(total, args.max_blob_size))
    if int(info["status_code"]) != 0:
        raise UvcXuError("CALIB_INFO status_code is not OK: {}".format(info["status_code"]))

    read_session_id = int(args.session_id) if session_id is None else int(session_id)
    blob = bytearray()
    for offset in range(0, total, int(args.chunk_size)):
        read_size = min(int(args.chunk_size), total - offset)
        command = pack_read_chunk_command(read_session_id, offset, read_size)
        xu_set_cur(backend, args.unit_id, SELECTOR_CALIB_COMMAND, command)
        transfer = unpack_transfer(
            xu_get_cur(backend, args.unit_id, SELECTOR_CALIB_TRANSFER, ZXCZ_XU_TRANSFER_LEN),
            read_session_id,
            offset,
        )
        if int(transfer["chunk_len"]) != int(read_size):
            raise UvcXuError("TRANSFER chunk_len mismatch: {} != {}".format(transfer["chunk_len"], read_size))
        blob.extend(transfer["data"])

    if len(blob) != total:
        raise UvcXuError("readback length mismatch: {} != {}".format(len(blob), total))
    actual_crc32 = zlib.crc32(blob) & 0xFFFFFFFF
    if actual_crc32 != int(info["payload_crc32"]):
        raise UvcXuError("blob CRC32 mismatch: {} != {}".format(actual_crc32, info["payload_crc32"]))
    return bytes(blob), info


def read_output_mode(backend, args):
    payload = xu_get_cur(backend, args.unit_id, SELECTOR_OUTPUT_MODE, 1)
    mode = payload[0]
    return {
        "mode": mode,
        "mode_name": output_mode_name(mode),
        "raw_hex": payload.hex(),
    }


def read_cpu_temperature(backend, args):
    selector = SELECTOR_CPU_TEMPERATURE
    name = SELECTOR_NAMES[selector]
    probe = probe_selector(
        lambda unit, current_selector, query, size: backend.query(unit, current_selector, query, size),
        args.unit_id,
        selector,
    )
    if not probe["length_ok"] or not probe["get_supported"] or probe["set_supported"]:
        raise UvcXuError("{} selector metadata is invalid".format(name))

    temperature = xu_get_s32(backend, args.unit_id, selector, UVC_GET_CUR)
    return {
        "selector": selector,
        "selector_name": name,
        "temperature_c": temperature,
        "unit": "degC",
        "raw_hex": struct.pack("<i", temperature).hex(),
    }


def set_output_mode(backend, args):
    payload = bytes([int(args.set_output_mode)])
    xu_set_cur(backend, args.unit_id, SELECTOR_OUTPUT_MODE, payload)
    return read_output_mode(backend, args)


def system_time_utc_text(system_time_us):
    try:
        return time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime(system_time_us / 1000000.0))
    except (OverflowError, OSError, ValueError):
        return None


def probe_system_time_selector(backend, args):
    selector = SELECTOR_SYSTEM_TIME
    name = SELECTOR_NAMES[selector]
    probe = probe_selector(
        lambda unit, current_selector, query, size: backend.query(unit, current_selector, query, size),
        args.unit_id,
        selector,
    )
    if not probe["length_ok"]:
        raise UvcXuError("{} GET_LEN returned {} instead of {}".format(
            name, probe["length"], SYSTEM_TIME_CONTROL_LEN))
    return probe


def read_system_time(backend, args):
    name = SELECTOR_NAMES[SELECTOR_SYSTEM_TIME]
    probe = probe_system_time_selector(backend, args)
    if not probe["get_supported"]:
        raise UvcXuError("{} does not support GET_CUR".format(name))

    system_time_us, mpp_pts_us = xu_get_system_time(
        backend, args.unit_id, SELECTOR_SYSTEM_TIME, UVC_GET_CUR)
    return {
        "selector": SELECTOR_SYSTEM_TIME,
        "selector_name": name,
        "system_time_us": int(system_time_us),
        "system_time_utc": system_time_utc_text(int(system_time_us)),
        "mpp_pts_us": int(mpp_pts_us),
        "skew_us": int(system_time_us) - int(mpp_pts_us),
        "unit": "us",
        "raw_hex": struct.pack("<QQ", int(system_time_us), int(mpp_pts_us)).hex(),
    }


def set_system_time(backend, args, system_time_us):
    name = SELECTOR_NAMES[SELECTOR_SYSTEM_TIME]
    if system_time_us < 0 or system_time_us > SYSTEM_TIME_MAX_US:
        raise UvcXuError("{} value {} us is outside the device writable range 0..{} us".format(
            name, system_time_us, SYSTEM_TIME_MAX_US))
    probe = probe_system_time_selector(backend, args)
    if not probe["set_supported"]:
        raise UvcXuError("{} does not support SET_CUR".format(name))

    payload = struct.pack("<QQ", int(system_time_us), 0)
    xu_set_cur(backend, args.unit_id, SELECTOR_SYSTEM_TIME, payload)

    result = read_system_time(backend, args)
    result["requested_system_time_us"] = int(system_time_us)
    result["requested_system_time_utc"] = system_time_utc_text(int(system_time_us))
    # Positive: device clock reads ahead of the requested value after the write.
    result["write_delta_us"] = result["system_time_us"] - int(system_time_us)
    return result


def recovery_payload_from_args(args):
    if args.recovery_payload and args.recovery_value is not None:
        raise UvcXuError("--recovery-payload and --recovery-value are mutually exclusive")
    if args.recovery_payload:
        hex_text = re.sub(r"[^0-9a-fA-F]", "", args.recovery_payload)
        if len(hex_text) == 0 or len(hex_text) % 2 != 0:
            raise UvcXuError("--recovery-payload must contain an even number of hex digits")
        payload = bytes.fromhex(hex_text)
    else:
        value = 1 if args.recovery_value is None else int(args.recovery_value)
        if value < 0 or value > 0xFFFFFFFF:
            raise UvcXuError("--recovery-value must fit uint32")
        payload = struct.pack("<I", value)
    if len(payload) != 4:
        raise UvcXuError("RECOVERY selector expects a 4-byte payload, got {}".format(len(payload)))
    return payload


def trigger_recovery(backend, args):
    payload = recovery_payload_from_args(args)
    if args.dry_run:
        return {
            "sent": False,
            "unit_id": args.unit_id,
            "selector": SELECTOR_RECOVERY,
            "payload_hex": payload.hex(),
        }
    xu_set_cur(backend, args.unit_id, SELECTOR_RECOVERY, payload)
    return {
        "sent": True,
        "unit_id": args.unit_id,
        "selector": SELECTOR_RECOVERY,
        "payload_hex": payload.hex(),
    }


def run_probe(backend, args):
    def query_func(unit, selector, query, size):
        return backend.query(unit, selector, query, size)

    return selector_probe_summary(query_func, args.unit_id)


def print_target_list(entries, stream=sys.stdout):
    for idx, entry in enumerate(entries):
        parts = ["[{}]".format(idx), entry.get("backend", "linux-ioctl")]
        if entry.get("path"):
            parts.append(entry["path"])
        if entry.get("name"):
            parts.append("name={!r}".format(entry["name"]))
        if entry.get("vid") is not None and entry.get("pid") is not None:
            parts.append("vid:pid=0x{:04x}:0x{:04x}".format(entry["vid"], entry["pid"]))
        if entry.get("bus") is not None:
            parts.append("bus={}".format(entry["bus"]))
        if entry.get("address") is not None:
            parts.append("address={}".format(entry["address"]))
        if entry.get("interface") is not None:
            parts.append("interface={}".format(entry["interface"]))
        if entry.get("filter_index") is not None:
            parts.append("filter={}".format(entry["filter_index"]))
        if entry.get("node_id") is not None:
            parts.append("node={}".format(entry["node_id"]))
        if entry.get("xu_guid"):
            parts.append("xu_guid={}".format(entry["xu_guid"]))
        if entry.get("xu_info") is not None:
            parts.append("xu_info=0x{:02x}".format(entry["xu_info"]))
        if entry.get("xu_supported") is not None:
            parts.append("xu_supported={}".format(entry["xu_supported"]))
        if entry.get("xu_error"):
            parts.append("error={}".format(entry["xu_error"]))
        print(" ".join(parts), file=stream)


def write_binary_output(path, data):
    out_dir = os.path.dirname(os.path.abspath(path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(path, "wb") as fp:
        fp.write(data)


def write_kalibr_yaml_output(path, blob):
    payload = extract_kalibr_yaml_payload(blob)
    write_binary_output(path, payload)
    return os.path.abspath(path)


def run_calib_parse(args):
    with open(args.parse_file, "rb") as fp:
        blob = fp.read()
    parsed = None
    json_out = "" if args.no_json_out else (args.json_out or default_json_output_path(args.parse_file))
    if json_out:
        parsed = write_parsed_json(blob, json_out, strict_stereo_payload=args.strict_parse)
    elif args.yaml_out or args.strict_parse:
        parsed = parse_calibration_blob(blob, strict_stereo_payload=args.strict_parse)
    yaml_out = ""
    if args.yaml_out:
        yaml_out = write_kalibr_yaml_output(args.yaml_out, blob)
    return {
        "ok": True,
        "operation": "calib-parse",
        "input_file": os.path.abspath(args.parse_file),
        "blob_length": len(blob),
        "md5": md5_hex(blob),
        "json_out": os.path.abspath(json_out) if json_out else "",
        "yaml_out": yaml_out,
        "header": parsed.get("header", {}) if parsed else {},
    }, 0


def run_calib_read(backend, args):
    protocol_probe = run_probe(backend, args) if args.validate_protocol else None
    if getattr(args, "unified", False):
        from zxcz_uvc_unified_protocol import UnifiedXuClient, CALIBRATION
        client = UnifiedXuClient(backend, args.unit_id)
        client.probe()
        blob = client.read_blob()
        fields = client.get(CALIBRATION)
        info = dict(zip(("schema_version", "calibration_version", "payload_crc32", "payload_length"),
                        (int.from_bytes(fields[key], "little") for key in (1, 2, 3, 4))))
    else:
        blob, info = read_calibration_blob(backend, args)
    write_binary_output(args.out, blob)

    json_out = "" if args.no_json_out else (args.json_out or default_json_output_path(args.out))
    parsed = None
    if json_out:
        parsed = write_parsed_json(blob, json_out, strict_stereo_payload=args.strict_parse)
    elif args.yaml_out or args.strict_parse:
        parsed = parse_calibration_blob(blob, strict_stereo_payload=args.strict_parse)
    yaml_out = ""
    if args.yaml_out:
        yaml_out = write_kalibr_yaml_output(args.yaml_out, blob)

    output_md5 = md5_hex(blob)
    expected_file_match = None
    expected_file_md5 = None
    if args.expected_file:
        with open(args.expected_file, "rb") as fp:
            expected_blob = fp.read()
        expected_file_md5 = md5_hex(expected_blob)
        expected_file_match = expected_blob == blob

    expected_md5_match = None
    if args.expected_md5:
        expected_md5_match = output_md5.lower() == args.expected_md5.lower()

    result = {
        "ok": True,
        "operation": "calib-read",
        "backend": backend.name,
        "output_file": os.path.abspath(args.out),
        "json_out": os.path.abspath(json_out) if json_out else "",
        "yaml_out": yaml_out,
        "schema_version": info["schema_version"],
        "calibration_version": info["calibration_version"],
        "blob_crc32": info["payload_crc32"],
        "blob_length": info["payload_length"],
        "output_md5": output_md5,
        "expected_file": os.path.abspath(args.expected_file) if args.expected_file else "",
        "expected_file_md5": expected_file_md5,
        "expected_file_match": expected_file_match,
        "expected_md5": args.expected_md5,
        "expected_md5_match": expected_md5_match,
        "header": parsed.get("header", {}) if parsed else {},
    }
    if protocol_probe is not None:
        result["protocol_probe"] = protocol_probe

    if expected_file_match is False:
        return result, 2
    if expected_md5_match is False:
        return result, 3
    return result, 0


def determine_operation(args):
    operations = [
        bool(args.probe),
        bool(args.get_output_mode),
        args.set_output_mode is not None,
        bool(args.get_exposure_time),
        args.set_exposure_time_us is not None,
        args.set_exposure_range_us is not None,
        bool(args.get_system_gain),
        args.set_system_gain is not None,
        bool(args.get_bitrate),
        args.set_bitrate_kbps is not None,
        bool(args.get_rc_config),
        bool(args.get_rc_capability),
        bool(args.set_rc_config),
        bool(args.rc_commit),
        bool(args.rc_abort),
        bool(args.rc_read_page),
        bool(args.get_cpu_temperature),
        bool(args.get_system_time),
        args.set_system_time_us is not None,
        bool(args.set_system_time_now),
        bool(args.get_imu_config),
        bool(args.get_imu_capability),
        bool(args.set_imu_config),
        bool(args.imu_commit),
        bool(args.imu_abort),
        bool(args.imu_read_page),
        bool(args.recovery),
        bool(args.calib_info),
        bool(args.calib_status),
        bool(args.parse_file),
        bool(getattr(args, "get_sn", False)),
        getattr(args, "set_sn", None) is not None,
        bool(getattr(args, "get_firmware_info", False)),
        bool(getattr(args, "get_device_info", False)),
        bool(getattr(args, "get_hardware_info", False)),
        bool(getattr(args, "get_protocol_info", False)),
        getattr(args, "unified_caps", None) is not None,
        bool(getattr(args, "usb_time_sync", False)),
    ]
    if sum(1 for item in operations if item) > 1:
        raise UvcXuError("select only one operation")
    for flag, name in (("get_sn", "sn-get"), ("get_firmware_info", "firmware-info"),
                       ("get_device_info", "device-info"), ("get_hardware_info", "hardware-info"),
                       ("get_protocol_info", "protocol-info"), ("usb_time_sync", "usb-time-sync")):
        if getattr(args, flag, False):
            return name
    if getattr(args, "set_sn", None) is not None:
        return "sn-set"
    if getattr(args, "unified_caps", None) is not None:
        return "unified-caps"
    if args.probe:
        return "probe"
    if args.get_output_mode:
        return "output-get"
    if args.set_output_mode is not None:
        return "output-set"
    if args.get_exposure_time:
        return "exposure-get"
    if args.set_exposure_time_us is not None:
        return "exposure-set"
    if args.set_exposure_range_us is not None:
        return "exposure-range-set"
    if args.get_system_gain:
        return "system-gain-get"
    if args.set_system_gain is not None:
        return "system-gain-set"
    if args.get_bitrate:
        return "bitrate-get"
    if args.set_bitrate_kbps is not None:
        return "bitrate-set"
    if args.get_rc_config:
        return "rc-config-get"
    if args.get_rc_capability:
        return "rc-capability-get"
    if args.set_rc_config:
        return "rc-config-set"
    if args.rc_commit:
        return "rc-commit"
    if args.rc_abort:
        return "rc-abort"
    if args.rc_read_page:
        return "rc-read-page"
    if args.get_cpu_temperature:
        return "cpu-temperature-get"
    if args.get_system_time:
        return "system-time-get"
    if args.set_system_time_us is not None or args.set_system_time_now:
        return "system-time-set"
    if args.get_imu_config:
        return "imu-config-get"
    if args.get_imu_capability:
        return "imu-capability-get"
    if args.set_imu_config:
        return "imu-config-set"
    if args.imu_commit:
        return "imu-commit"
    if args.imu_abort:
        return "imu-abort"
    if args.imu_read_page:
        return "imu-read-page"
    if args.recovery:
        return "recovery"
    if args.calib_info:
        return "calib-info"
    if args.calib_status:
        return "calib-status"
    if args.parse_file:
        return "calib-parse"
    return "calib-read"


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="ZXCZ UVC XU protocol tool.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=textwrap.dedent(
            """\
            Examples:
              List Linux video nodes:
                %(prog)s --list

              Output synchronization mode:
                %(prog)s --device /dev/video1 --get-output-mode
                %(prog)s --device /dev/video1 --set-output-mode external

              ZXCZ controls:
                %(prog)s --device /dev/video1 --get-exposure-time
                %(prog)s --device /dev/video1 --set-exposure-time-us 3000
                %(prog)s --device /dev/video1 --set-exposure-range-us 250 3000
                %(prog)s --device /dev/video1 --get-system-gain
                %(prog)s --device /dev/video1 --set-system-gain 0x800
                %(prog)s --device /dev/video1 --set-system-gain 0xFFFFFFFF
                %(prog)s --device /dev/video1 --get-bitrate
                %(prog)s --device /dev/video1 --set-bitrate-kbps 12288

              Versioned selector 0x09 rate-control frame:
                %(prog)s --device /dev/video1 --get-rc-capability
                %(prog)s --device /dev/video1 --get-rc-config
                %(prog)s --device /dev/video1 --set-rc-config --rc-codec h264 --rc-mode cbr \\
                    --rc-field bit_rate=12288 --rc-field gop=60 --rc-apply-now
                %(prog)s --device /dev/video1 --rc-commit --rc-transaction-id 1
                %(prog)s --device /dev/video1 --rc-abort --rc-transaction-id 1

              CPU temperature (all products):
                %(prog)s --device /dev/video1 --get-cpu-temperature

              System time on selector 0x0c (all products):
                %(prog)s --device /dev/video1 --get-system-time
                %(prog)s --device /dev/video1 --set-system-time-now
                %(prog)s --device /dev/video1 --set-system-time-us 1769000000000000

              IMU configuration on selector 0x0B:
                %(prog)s --device /dev/video1 --get-imu-capability
                %(prog)s --device /dev/video1 --get-imu-config
                %(prog)s --device /dev/video1 --imu-read-page
                %(prog)s --device /dev/video1 --set-imu-config --imu-apply-now \
                    --imu-field gyro_odr_hz=1000 --imu-field gyro_fsr_mdps=62500 \
                    --imu-field low_latency_filter=on --imu-field aaf=off
                %(prog)s --device /dev/video1 --set-imu-config --imu-apply-now \
                    --imu-field ui_filter_order=3 --imu-field ui_filter_bw=15
                %(prog)s --device /dev/video1 --imu-commit --imu-transaction-id 1

              Calibration blob readback:
                %(prog)s --device /dev/video1 --out stereo_calibration.bin
                %(prog)s --parse-file stereo_calibration.bin

              Recovery:
                %(prog)s --device /dev/video1 --recovery
                %(prog)s --device /dev/video1 --recovery --dry-run
            """
        ),
    )
    parser.add_argument("--backend", choices=("auto", "linux-ioctl", "windows-ks", "pyusb"), default="auto")
    parser.add_argument("--list", action="store_true", help="list candidate devices/interfaces and exit")
    parser.add_argument("--device", help="Linux video node, for example /dev/video1 or video1")
    parser.add_argument("--vid", type=parse_u16, help="USB vendor id filter, for example 0x1234")
    parser.add_argument("--pid", type=parse_u16, help="USB product id filter, for example 0x5678")
    parser.add_argument("--index", type=int, help="select an entry printed by --list")
    parser.add_argument("--interface", type=parse_u8, help="USB VideoControl interface number for pyusb")
    parser.add_argument("--bus", type=parse_int, help="pyusb bus filter")
    parser.add_argument("--address", type=parse_int, help="pyusb address filter")
    parser.add_argument("--xu-guid", type=parse_guid, default=DEFAULT_XU_GUID,
                        help="Windows KS Extension Unit GUID, default {}".format(DEFAULT_XU_GUID))
    parser.add_argument("--node-id", type=parse_int,
                        help="Windows KS topology node id override; auto-scanned by default")
    parser.add_argument("--timeout-ms", type=int, default=3000, help="USB control transfer timeout, default 3000")
    parser.add_argument("--skip-probe", action="store_true", help="Linux: skip GET_LEN/GET_INFO support check")
    parser.add_argument("--no-claim", action="store_true", help="pyusb: do not claim the VideoControl interface")
    parser.add_argument("--unit-id", type=parse_u8, default=DEFAULT_UNIT_ID, help="XU unit id, default 0x0a")

    parser.add_argument("--probe", action="store_true", help="probe all documented selectors")
    parser.add_argument("--get-output-mode", action="store_true", help="read OUTPUT_MODE selector 0x06")
    parser.add_argument("--set-output-mode", type=parse_output_mode, help="set output mode: internal/1 or external/2")
    parser.add_argument("--get-exposure-time", action="store_true",
                        help="read EXPOSURE_TIME selector 0x07 and its device limits")
    parser.add_argument("--set-exposure-time-us", "--set-exposure-time", dest="set_exposure_time_us",
                        type=parse_u32, help="set EXPOSURE_TIME selector 0x07 to a fixed exposure time in us")
    parser.add_argument("--set-exposure-range-us", nargs=2, type=parse_u32,
                        metavar=("MIN_US", "MAX_US"),
                        help="set EXPOSURE_TIME selector 0x07 range using 8-byte max/min format")
    parser.add_argument("--get-system-gain", action="store_true",
                        help="read SYSTEM_GAIN selector 0x08 and its device limits")
    parser.add_argument("--set-system-gain", type=parse_u32,
                        help="set SYSTEM_GAIN selector 0x08 as a 22.10 fixed-point uint32")
    parser.add_argument("--get-bitrate", "--get-bitrate-kbps", dest="get_bitrate", action="store_true",
                        help="read selector 0x09 bitrate (V6 RC frame; old 4-byte devices are supported)")
    parser.add_argument("--set-bitrate-kbps", "--set-bitrate", dest="set_bitrate_kbps", type=parse_u32,
                        help="set selector 0x09 bit_rate in Kbps (V6 RC frame by default)")
    parser.add_argument("--legacy-bitrate", action="store_true",
                        help="use the pre-V6 4-byte selector 0x09 bitrate payload for --set-bitrate")
    parser.add_argument("--get-rc-config", action="store_true",
                        help="issue RC GET_CONFIG on selector 0x09 and print the decoded 60-byte response")
    parser.add_argument("--get-rc-capability", action="store_true",
                        help="issue RC GET_CAPABILITY on selector 0x09")
    parser.add_argument("--set-rc-config", action="store_true",
                        help="send a staged RC SET_CONFIG; add --rc-field NAME=VALUE (repeatable)")
    parser.add_argument("--rc-commit", action="store_true",
                        help="commit a staged RC configuration")
    parser.add_argument("--rc-abort", action="store_true",
                        help="discard a staged RC configuration")
    parser.add_argument("--rc-read-page", action="store_true",
                        help="issue the RC READ_PAGE command (page/transaction defaults to 0)")
    parser.add_argument("--rc-stream-id", "--stream-id", dest="rc_stream_id", type=parse_u8, default=0,
                        help="RC stream_id, default 0")
    parser.add_argument("--rc-codec", type=parse_rc_codec, default=RC_CODEC_AUTO,
                        help="RC codec: auto/h264/h265/mjpeg/svac3 or numeric value")
    parser.add_argument("--rc-mode", type=parse_rc_mode, default=RC_MODE_AUTO,
                        help="RC mode: auto/cbr/vbr/avbr/cvbr/qvbr/abr/fixqp/qpmap/rangeqp")
    parser.add_argument("--rc-transaction-id", type=parse_u16, default=0,
                        help="RC transaction_id/page, default 0")
    parser.add_argument("--rc-field", action="append", default=[], metavar="NAME=VALUE",
                        help="RC uint32 parameter TLV; repeat for multiple fields")
    parser.add_argument("--rc-apply-now", action="store_true",
                        help="apply --set-rc-config immediately instead of staging it")
    parser.add_argument("--rc-staged", action="store_true",
                        help="stage --set-bitrate-kbps instead of applying it immediately")
    parser.add_argument("--get-cpu-temperature", action="store_true",
                        help="read CPU_TEMPERATURE selector 0x0a in degrees Celsius")
    parser.add_argument("--get-system-time", action="store_true",
                        help="read SYSTEM_TIME selector 0x0c (device wall clock and MPP PTS, both Unix us)")
    parser.add_argument("--set-system-time-us", type=parse_u64, metavar="UNIX_US",
                        help="set SYSTEM_TIME selector 0x0c in Unix us and rebase MPP PTS onto the same time base")
    parser.add_argument("--set-system-time-now", action="store_true",
                        help="set SYSTEM_TIME selector 0x0c to the host current time")
    parser.add_argument("--get-imu-config", action="store_true",
                        help="issue IMU GET_CONFIG on selector 0x0b")
    parser.add_argument("--get-imu-capability", action="store_true",
                        help="issue IMU GET_CAPABILITY on selector 0x0b")
    parser.add_argument("--set-imu-config", action="store_true",
                        help="send a staged IMU SET_CONFIG; add --imu-field NAME=VALUE")
    parser.add_argument("--imu-commit", action="store_true", help="commit a staged IMU configuration")
    parser.add_argument("--imu-abort", action="store_true", help="discard a staged IMU configuration")
    parser.add_argument("--imu-read-page", action="store_true",
                        help="issue the IMU READ_PAGE command (page defaults to 0)")
    parser.add_argument("--imu-transaction-id", type=parse_u16, default=0,
                        help="IMU transaction id, or READ_PAGE index 0/1; default 0")
    parser.add_argument("--imu-field", action="append", default=[], type=parse_imu_field_assignment,
                        metavar="NAME=VALUE",
                        help="IMU field in Hz/mdps/mg, UI order 1/2/3, BW 0..7/14/15, or on/off; at most seven")
    parser.add_argument("--imu-apply-now", action="store_true",
                        help="apply --set-imu-config immediately instead of staging it")
    parser.add_argument("--recovery", action="store_true", help="trigger RECOVERY selector 0x01")
    parser.add_argument("--dry-run", action="store_true", help="show recovery payload without sending it")
    parser.add_argument("--recovery-value", type=parse_int, help="uint32 little-endian recovery value, default 1")
    parser.add_argument("--recovery-payload", help="raw 4-byte recovery payload hex, default 01000000")
    parser.add_argument("--calib-info", action="store_true", help="read CALIB_INFO selector 0x02")
    parser.add_argument("--calib-status", action="store_true", help="read CALIB_STATUS selector 0x05")

    parser.add_argument("--chunk-size", type=int, default=ZXCZ_XU_TRANSFER_DATA_MAX,
                        help="calibration read chunk size, range 1..48, default 48")
    parser.add_argument("--session-id", type=parse_int, default=0,
                        help="READ_CHUNK session_id echoed by the device")
    parser.add_argument("--max-blob-size", type=int, default=8192, help="maximum accepted blob size, default 8192")
    parser.add_argument("--out", default="stereo_calibration.bin", help="calibration binary output path")
    parser.add_argument("--json-out", default="", help="calibration JSON output path")
    parser.add_argument("--yaml-out", default="", help="extract schema v2 Kalibr YAML to this path after parse/read")
    parser.add_argument("--no-json-out", action="store_true", help="do not write parsed calibration JSON")
    parser.add_argument("--strict-parse", action="store_true",
                        help="require the known schema v1 stereo-double payload; reject schema v2")
    parser.add_argument("--parse-file", default="", help="parse an existing calibration blob without device access")
    parser.add_argument("--validate-protocol", action="store_true",
                        help="with calibration read, also probe documented selector metadata")
    parser.add_argument("--expected-file", default="", help="optional expected calibration blob for byte comparison")
    parser.add_argument("--expected-md5", default="", help="optional expected MD5 for output comparison")
    parser.add_argument("--unified", action="store_true", help="use selector 0x0f for business operations")
    parser.add_argument("--volatile", action="store_true", help="with --unified, apply without persisting")
    parser.add_argument("--get-sn", action="store_true", help="read the unified device SN")
    parser.add_argument("--set-sn", metavar="SN", help="persist the shared device/calibration/USB SN")
    parser.add_argument("--get-firmware-info", action="store_true", help="read firmware version fields")
    parser.add_argument("--get-device-info", action="store_true", help="read product name and SN")
    parser.add_argument("--get-hardware-info", action="store_true", help="read hardware information")
    parser.add_argument("--get-protocol-info", action="store_true", help="read unified protocol capabilities")
    parser.add_argument("--unified-caps", type=parse_u16, metavar="OBJECT", help="query unified object capabilities")
    parser.add_argument("--usb-time-sync", action="store_true", help="sample USB time mapping through selector 0x0f")
    parser.add_argument("--sync-samples", type=int, default=30, metavar="N", help="USB time-sync sample count (default: 30)")
    return parser


def validate_args(args):
    if not 1 <= args.sync_samples <= 1000:
        raise UvcXuError("--sync-samples must be in 1..1000")
    if args.sync_samples != 30 and not args.usb_time_sync:
        raise UvcXuError("--sync-samples requires --usb-time-sync")
    if args.volatile and (not args.unified or args.set_sn is not None):
        raise UvcXuError("--volatile requires --unified; SN writes are always persistent")
    if args.unified and (args.rc_commit or args.rc_abort or args.rc_read_page or
                         args.imu_commit or args.imu_abort or args.imu_read_page or args.rc_staged):
        raise UvcXuError("unified CLI writes stage and commit automatically; use the Python client for sessions")
    if args.timeout_ms <= 0:
        raise UvcXuError("--timeout-ms must be positive")
    if args.chunk_size <= 0 or args.chunk_size > ZXCZ_XU_TRANSFER_DATA_MAX:
        raise UvcXuError("--chunk-size must be in range 1..{}".format(ZXCZ_XU_TRANSFER_DATA_MAX))
    if args.session_id < 0 or args.session_id > 0xFFFFFFFF:
        raise UvcXuError("--session-id must fit uint32")
    if args.node_id is not None and (args.node_id < 0 or args.node_id > 0xFFFFFFFF):
        raise UvcXuError("--node-id must fit uint32")
    if args.max_blob_size <= 0:
        raise UvcXuError("--max-blob-size must be positive")
    if args.dry_run and not args.recovery:
        raise UvcXuError("--dry-run is only valid with --recovery")
    if args.rc_apply_now and args.rc_staged:
        raise UvcXuError("--rc-apply-now and --rc-staged are mutually exclusive")
    rc_operations = (
        args.get_bitrate or args.set_bitrate_kbps is not None or args.get_rc_config or
        args.get_rc_capability or args.set_rc_config or args.rc_commit or args.rc_abort or args.rc_read_page
    )
    if args.legacy_bitrate and args.get_bitrate:
        raise UvcXuError("--legacy-bitrate is only valid with --set-bitrate-kbps; reads are auto-detected")
    if args.legacy_bitrate and args.set_bitrate_kbps is None:
        raise UvcXuError("--legacy-bitrate is only valid with --set-bitrate-kbps")
    if (args.rc_field or args.rc_apply_now or args.rc_staged) and not rc_operations:
        raise UvcXuError("RC options require a selector 0x09 operation")
    if args.set_rc_config and not args.rc_field:
        raise UvcXuError("--set-rc-config requires at least one --rc-field NAME=VALUE")
    if args.rc_field and not args.set_rc_config:
        raise UvcXuError("--rc-field requires --set-rc-config")
    if args.rc_read_page and args.rc_transaction_id != 0:
        raise UvcXuError("the current firmware implements READ_PAGE with page 0 only")
    imu_operations = (args.get_imu_config or args.get_imu_capability or args.set_imu_config or
                      args.imu_commit or args.imu_abort or args.imu_read_page)
    if (args.imu_field or args.imu_apply_now or args.imu_transaction_id != 0) and not imu_operations:
        raise UvcXuError("IMU options require a selector 0x0b operation")
    if args.set_imu_config and not args.imu_field:
        raise UvcXuError("--set-imu-config requires at least one --imu-field NAME=VALUE")
    if args.imu_field and not args.set_imu_config:
        raise UvcXuError("--imu-field requires --set-imu-config")
    if args.imu_apply_now and not args.set_imu_config:
        raise UvcXuError("--imu-apply-now requires --set-imu-config")
    if args.imu_read_page and args.imu_transaction_id not in (0, 1):
        raise UvcXuError("IMU READ_PAGE supports page 0 (base config) and page 1 (AAF/UI filters)")
    if args.yaml_out and (
            args.probe or args.get_output_mode or args.set_output_mode is not None or
            args.get_exposure_time or args.set_exposure_time_us is not None or
            args.set_exposure_range_us is not None or
            args.get_system_gain or args.set_system_gain is not None or
            args.get_bitrate or args.set_bitrate_kbps is not None or
            args.get_rc_config or args.get_rc_capability or args.set_rc_config or
            args.rc_commit or args.rc_abort or args.rc_read_page or
            args.get_cpu_temperature or args.get_system_time or
            args.set_system_time_us is not None or args.set_system_time_now or
            args.get_imu_config or args.get_imu_capability or args.set_imu_config or
            args.imu_commit or args.imu_abort or args.imu_read_page or
            args.recovery or args.calib_info or args.calib_status):
        raise UvcXuError("--yaml-out is only valid with calibration read or parse")


def unified_decode_fields(obj, fields, capability=False, diagnostics=False):
    """Decode TLVs using the object and operation, leaving raw fields intact."""
    import zxcz_uvc_unified_protocol as ux

    decoded = {}

    def number(key, size=4, signed=False):
        value = fields.get(key, b"")
        return int.from_bytes(value, "little", signed=signed) if len(value) == size else None

    def numbers(schema):
        for key, name, size in schema:
            value = number(key, size)
            if value is not None:
                decoded[name] = value

    def enum_name(names, value):
        return names.get(value, "UNKNOWN({})".format(value))

    for key, name in ((ux.APPLIED, "applied"), (ux.PERSISTED, "persisted"),
                      (ux.REENUMERATE, "needs_reenumeration")):
        value = number(key, 1)
        if value is not None:
            decoded[name] = bool(value) if value in (0, 1) else value

    if capability:
        numbers(((ux.CAP_MAX_DATA, "max_data_bytes", 4),
                 (ux.CAP_NATIVE_LEN, "native_control_length_bytes", 2),
                 (ux.CAP_MAX_FIELDS, "max_u32_fields_per_write", 4)))
        operations = number(ux.CAP_OPS)
        if operations is not None:
            decoded["supported_operations"] = [name for op, name in ux.OPCODE_NAMES.items()
                                                 if operations & (1 << op)]
        requirements = number(ux.CAP_REQUIREMENTS)
        if requirements is not None:
            names = ("stop_stream", "media_ready", "persist_required", "calibration_authorization")
            decoded["requirements"] = [name for bit, name in enumerate(names) if requirements & (1 << bit)]
        for key, name in ((ux.CAP_MIN, "minimum"), (ux.CAP_MAX, "maximum"),
                          (ux.CAP_DEFAULT, "default"), (ux.CAP_STEP, "step")):
            if key not in fields:
                continue
            value = fields[key]
            size = {ux.OUTPUT_MODE: 1, ux.EXPOSURE: 4, ux.GAIN: 4,
                    ux.TEMPERATURE: 4, ux.SYSTEM_TIME: 8}.get(obj)
            lengths = (4, 8) if obj == ux.EXPOSURE else (16,) if obj == ux.SYSTEM_TIME else (size,)
            if key == ux.CAP_STEP and obj == ux.OUTPUT_MODE and len(value) == 1:
                decoded[name] = {"output_mode_increment": value[0]}
            elif key == ux.CAP_STEP and obj == ux.GAIN and len(value) == 4:
                decoded[name] = {"gain_increment": int.from_bytes(value, "little") / 1024.0}
            elif size is not None and len(value) in lengths:
                native = {index + 1: value[offset:offset + size]
                          for index, offset in enumerate(range(0, len(value), size))}
                decoded[name] = unified_decode_fields(obj, native)
            else:
                decoded[name] = {"raw_hex": value.hex()}
        if obj == ux.RC:
            for key, name, names, size in (
                    (RC_TLV_CAP_CODEC_MASK, "supported_codecs", RC_CODEC_NAMES, 1),
                    (RC_TLV_CAP_MODE_MASK, "supported_modes", RC_MODE_NAMES, 2)):
                mask = number(key, size)
                if mask is not None:
                    decoded[name] = [label for value, label in names.items() if mask & (1 << value)]
            numbers(((RC_TLV_CAP_STREAM_COUNT, "stream_count", 1),
                     (RC_TLV_CAP_BITRATE_MIN, "bitrate_min_kbps", 4),
                     (RC_TLV_CAP_BITRATE_MAX, "bitrate_max_kbps", 4),
                     (RC_TLV_CAP_BITRATE_DEFAULT, "bitrate_default_kbps", 4)))
        elif obj == ux.IMU:
            for key, name, values in (
                    (IMU_TLV_CAP_FIELD_MASK, "supported_fields", IMU_FIELD_NAMES),
                    (IMU_TLV_CAP_ODR_MASK, "supported_odr_hz", IMU_ODR_VALUES_HZ),
                    (IMU_TLV_CAP_GYRO_FSR_MASK, "supported_gyro_fsr_dps", IMU_GYRO_FSR_VALUES_DPS),
                    (IMU_TLV_CAP_ACCEL_FSR_MASK, "supported_accel_fsr_g", IMU_ACCEL_FSR_VALUES_G)):
                mask = number(key)
                if mask is not None:
                    decoded[name] = [value for bit, value in enumerate(values) if mask & (1 << bit)]
        elif obj == ux.USB_TIME_SYNC:
            source = number(ux.SYNC_CLOCK_SOURCE)
            if source is not None:
                decoded["clock_source"] = enum_name({1: "MPP_PTS"}, source)
            numbers(((ux.SYNC_TICK_HZ, "tick_hz", 4), (ux.SYNC_TIMESTAMP_BITS, "timestamp_bits", 4)))
        return decoded

    if diagnostics and obj == ux.CALIBRATION:
        states = dict(enumerate(("IDLE", "RECEIVING", "READY", "ERROR")))
        statuses = dict(enumerate(("OK", "BUSY", "INVALID_STATE", "VERSION_UNSUPPORTED", "LENGTH_ERROR",
                                   "CRC_ERROR", "FLASH_WRITE_ERROR", "ACTIVATE_ERROR")))
        if len(fields.get(1, b"")) == 8:
            state, status, detail, received = struct.unpack("<BBHI", fields[1])
            decoded["store_status"] = {"state": enum_name(states, state), "status_code": status,
                                       "status_name": enum_name(statuses, status), "detail_code": detail,
                                       "received_length_bytes": received}
        if len(fields.get(2, b"")) == 16:
            flags, state, version, nonce, window, authorized = struct.unpack("<BBHIII", fields[2])
            decoded["authorization"] = {"write_unlocked": bool(flags & 1),
                                        "session_authorized": bool(flags & 2), "state": enum_name(states, state),
                                        "protocol_version": version, "unlock_nonce": nonce,
                                        "remaining_window_ms": window, "authorized_session_id": authorized}
        return decoded

    if obj == ux.RC:
        names = {"bit_rate": "bit_rate_kbps", "max_bit_rate": "max_bit_rate_kbps",
                 "target_bit_rate": "target_bit_rate_kbps", "gop": "gop_frames", "stats_time": "stats_time_s",
                 "src_frame_rate": "src_frame_rate_fps", "dst_frame_rate": "dst_frame_rate_fps",
                 "max_i_proportion": "max_i_proportion_percent", "min_i_proportion": "min_i_proportion_percent",
                 "motion_sensitivity": "motion_sensitivity_percent", "short_term_stats_time": "short_term_stats_time_s",
                 "long_term_stats_time": "long_term_stats_time_min", "long_term_max_bit_rate": "long_term_max_bit_rate_kbps",
                 "long_term_min_bit_rate": "long_term_min_bit_rate_kbps"}
        numbers((key, names.get(name, name), 4) for name, key in RC_FIELD_TLVS.items())
        for key, name, names in ((0x100, "codec", RC_CODEC_NAMES), (0x101, "rc_mode", RC_MODE_NAMES)):
            value = number(key, 1)
            if value is not None:
                decoded[name] = enum_name(names, value)
    elif obj == ux.IMU:
        for name, key in IMU_FIELD_TLVS.items():
            value = number(key)
            if value is None:
                continue
            if name == "gyro_fsr_mdps":
                decoded["gyro_fsr_dps"] = value / 1000.0
            elif name == "accel_fsr_mg":
                decoded["accel_fsr_g"] = value / 1000.0
            elif name in ("low_latency_filter", "gyro_notch_filter", "aaf"):
                decoded[name + "_enabled"] = bool(value) if value in (0, 1) else value
            elif name == "ui_filter_bw":
                decoded["ui_filter_bw_code"] = value
                decoded["ui_filter_bw"] = "BW{}".format(value)
            else:
                decoded[name] = value
    elif obj in (ux.DEVICE_INFO, ux.SN, ux.FIRMWARE, ux.HARDWARE):
        names = {ux.DEVICE_INFO: {1: "product_name", 2: "sn"}, ux.SN: {1: "sn"},
                 ux.FIRMWARE: {1: "version_code", 2: "version_name", 3: "build_type", 4: "iq_version"},
                 ux.HARDWARE: {ux.HW_CHIP_MODEL: "chip_model", ux.HW_VERSION: "hardware_version",
                               ux.HW_CHIP_UID: "chip_uid"}}[obj]
        decoded.update((name, fields[key].decode("utf-8", errors="replace"))
                       for key, name in names.items() if key in fields)
        if obj == ux.HARDWARE:
            for key, name in ((ux.HW_CHIP_ID, "chip_id"), (ux.HW_CUSTOM_CODE, "custom_code")):
                value = number(key)
                if value is not None:
                    decoded[name] = "0x{:08x}".format(value)
    elif obj == ux.PROTOCOL:
        numbers(((1, "protocol_version", 4), (2, "frame_size_bytes", 4), (3, "max_transfer_bytes", 4),
                 (5, "replay_window_requests", 4), (6, "session_timeout_ms", 4)))
        if 4 in fields and len(fields[4]) % 2 == 0:
            decoded["supported_objects"] = [{"id": "0x{:04x}".format(value),
                                              "name": ux.OBJECT_NAMES.get(value, "UNKNOWN")}
                                             for (value,) in struct.iter_unpack("<H", fields[4])]
    elif obj == ux.OUTPUT_MODE:
        value = number(1, 1)
        if value is not None:
            decoded["output_mode"] = enum_name({1: "INTERNAL", 2: "EXTERNAL"}, value)
    elif obj == ux.EXPOSURE:
        numbers(((1, "max_exposure_us", 4), (2, "min_exposure_us", 4)))
    elif obj == ux.GAIN:
        value = number(1)
        if value is not None:
            decoded["gain_mode"] = "AUTO" if value == 0xFFFFFFFF else "FIXED"
            if value != 0xFFFFFFFF:
                decoded["gain_multiplier"] = value / 1024.0
    elif obj == ux.TEMPERATURE:
        value = number(1, signed=True)
        if value is not None:
            decoded["temperature_c"] = value
    elif obj == ux.SYSTEM_TIME:
        numbers(((1, "system_time_us", 8), (2, "mpp_pts_us", 8)))
    elif obj == ux.CALIBRATION:
        numbers(((1, "schema_version", 2), (2, "calibration_version", 2),
                 (3, "blob_crc32", 4), (4, "blob_length_bytes", 4), (5, "store_status_code", 1)))
    return decoded


def unified_fields_output(obj, fields, capability=False, diagnostics=False, result=False, target=0):
    import zxcz_uvc_unified_protocol as ux

    strings = not (capability or diagnostics or result) and obj in (ux.DEVICE_INFO, ux.FIRMWARE, ux.HARDWARE)
    if strings and obj == ux.HARDWARE:
        strings = (ux.HW_CHIP_MODEL, ux.HW_VERSION, ux.HW_CHIP_UID)
    return {"object_id": "0x{:04x}".format(obj), "object_name": ux.OBJECT_NAMES.get(obj, "UNKNOWN"),
            "target_id": target, "result" if result else "fields": ux.json_fields(fields, strings=strings),
            "decoded": unified_decode_fields(obj, fields, capability=capability, diagnostics=diagnostics)}


def run_unified_operation(backend, args, operation):
    import zxcz_uvc_unified_protocol as ux
    client = ux.UnifiedXuClient(backend, args.unit_id)
    client.probe()
    persist = not args.volatile
    objects = {"output-get": ux.OUTPUT_MODE, "exposure-get": ux.EXPOSURE, "system-gain-get": ux.GAIN,
               "bitrate-get": ux.RC, "rc-config-get": ux.RC, "rc-capability-get": ux.RC,
               "cpu-temperature-get": ux.TEMPERATURE, "system-time-get": ux.SYSTEM_TIME,
               "imu-config-get": ux.IMU, "imu-capability-get": ux.IMU,
               "device-info": ux.DEVICE_INFO, "firmware-info": ux.FIRMWARE,
               "hardware-info": ux.HARDWARE, "protocol-info": ux.PROTOCOL, "calib-info": ux.CALIBRATION}
    if operation == "sn-get":
        result = {"sn": client.get_sn()}
    elif operation == "sn-set":
        result = unified_fields_output(ux.SN, client.set_sn(args.set_sn), result=True)
        result["sn"] = args.set_sn
    elif operation == "unified-caps":
        result = unified_fields_output(args.unified_caps, client.get(args.unified_caps, capability=True),
                                       capability=True)
    elif operation == "usb-time-sync":
        from dataclasses import asdict
        samples = client.collect_time_sync(args.sync_samples)
        best = min(samples, key=lambda sample: sample.delay_us)
        result = {"clock": "MPP_PTS", "host_clock": "CLOCK_MONOTONIC_RAW" if hasattr(time, "CLOCK_MONOTONIC_RAW")
                  else "perf_counter", "clock_epoch": best.clock_epoch, "sample_count": len(samples),
                  "best_sample": dict(asdict(best), offset_us=best.offset_us, delay_us=best.delay_us),
                  "mapping": asdict(ux.estimate_time_mapping(samples))}
    elif operation in objects:
        obj = objects[operation]
        target = args.rc_stream_id if obj == ux.RC else 0
        capability = operation.endswith("capability-get")
        fields = client.get(obj, target=target, capability=capability)
        result = unified_fields_output(obj, fields, target=target, capability=capability)
        if operation == "cpu-temperature-get":
            result["temperature_c"] = int.from_bytes(fields[1], "little", signed=True)
    elif operation in ("output-set", "exposure-set", "exposure-range-set", "system-gain-set", "system-time-set"):
        if operation == "output-set":
            obj, fields = ux.OUTPUT_MODE, {1: bytes([args.set_output_mode])}
        elif operation.startswith("exposure"):
            obj = ux.EXPOSURE
            if operation == "exposure-set":
                fields = {1: struct.pack("<I", args.set_exposure_time_us)}
            else:
                minimum, maximum = args.set_exposure_range_us
                fields = {1: struct.pack("<I", maximum), 2: struct.pack("<I", minimum)}
        elif operation == "system-gain-set":
            obj, fields = ux.GAIN, {1: struct.pack("<I", args.set_system_gain)}
        else:
            obj = ux.SYSTEM_TIME
            fields = {1: struct.pack("<Q", args.set_system_time_us if args.set_system_time_us is not None else time.time_ns() // 1000)}
            persist = False
        result = unified_fields_output(obj, client.set(obj, fields, persist=persist), result=True)
    elif operation in ("rc-config-set", "bitrate-set", "imu-config-set"):
        if operation == "imu-config-set":
            values = imu_parse_field_values(args.imu_field)
            fields = {IMU_FIELD_TLVS[name]: struct.pack("<I", value) for name, value in values.items()}
            obj, target = ux.IMU, 0
        else:
            values = rc_parse_field_values(args.rc_field) if operation == "rc-config-set" else {"bit_rate": args.set_bitrate_kbps}
            fields = {RC_FIELD_TLVS[name]: struct.pack("<I", value) for name, value in values.items()}
            mode = args.rc_mode
            if not mode:
                mode = client.get(ux.RC, target=args.rc_stream_id)[0x101][0]
            fields.update({0x100: bytes([args.rc_codec]), 0x101: bytes([mode])})
            obj, target = ux.RC, args.rc_stream_id
        result = unified_fields_output(obj, client.set(obj, fields, target=target, persist=persist),
                                       result=True, target=target)
    elif operation == "calib-status":
        fields = ux.parse_tlvs(client.command(ux.GET_STATUS, ux.CALIBRATION)["payload"])
        result = unified_fields_output(ux.CALIBRATION, fields, diagnostics=True)
    elif operation == "recovery":
        if args.dry_run:
            result = {"selector": 15, "object": ux.RECOVERY, "opcode": ux.EXECUTE, "dry_run": True}
        else:
            client.command(ux.EXECUTE, ux.RECOVERY)
            result = {"triggered": True}
    elif operation == "calib-read":
        return run_calib_read(backend, args)
    else:
        raise UvcXuError("operation {} is not available through unified XU".format(operation))
    result.update(ok=True, operation=operation, selector=15, backend=backend.name)
    return result, 0


def run_device_operation(args, operation):
    backend = build_backend(args)
    if args.list:
        print_target_list(backend.list_targets())
        return None, 0

    try:
        if (getattr(args, "unified", False) and operation != "probe") or operation in (
                "sn-get", "sn-set", "firmware-info", "device-info", "hardware-info", "protocol-info", "unified-caps", "usb-time-sync"):
            return run_unified_operation(backend, args, operation)
        if operation == "probe":
            return {"ok": True, "operation": operation, "backend": backend.name, "selectors": run_probe(backend, args)}, 0
        if operation == "output-get":
            result = read_output_mode(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "output-set":
            result = set_output_mode(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "exposure-get":
            result = read_exposure_range_control(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "exposure-set":
            result = set_exposure_max_compat(backend, args, args.set_exposure_time_us)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "exposure-range-set":
            min_us, max_us = args.set_exposure_range_us
            result = set_exposure_range(backend, args, min_us, max_us)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "system-gain-get":
            result = read_u32_control(backend, args, SELECTOR_SYSTEM_GAIN)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "system-gain-set":
            result = set_u32_control(backend, args, SELECTOR_SYSTEM_GAIN, args.set_system_gain)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "bitrate-get":
            result = rc_result_bitrate(read_rc_config(backend, args))
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "bitrate-set":
            result = set_bitrate_control(backend, args, args.set_bitrate_kbps)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-config-get":
            result = read_rc_config(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-capability-get":
            result = read_rc_capability(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-config-set":
            fields = rc_parse_field_values(args.rc_field)
            result = set_rc_config(backend, args, fields, apply_now=args.rc_apply_now)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-commit":
            result = rc_command(backend, args, RC_CMD_COMMIT)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-abort":
            result = rc_command(backend, args, RC_CMD_ABORT)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "rc-read-page":
            result = rc_command(backend, args, RC_CMD_READ_PAGE)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "cpu-temperature-get":
            result = read_cpu_temperature(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "system-time-get":
            result = read_system_time(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "system-time-set":
            if args.set_system_time_us is not None:
                requested_us = int(args.set_system_time_us)
                source = "argument"
            else:
                requested_us = int(time.time_ns() // 1000)
                source = "host-now"
            result = set_system_time(backend, args, requested_us)
            result.update({"ok": True, "operation": operation, "backend": backend.name, "set_source": source})
            return result, 0
        if operation == "imu-config-get":
            result = read_imu_config(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "imu-capability-get":
            result = read_imu_capability(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "imu-config-set":
            result = set_imu_config(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "imu-commit":
            result = imu_command(backend, args, IMU_CMD_COMMIT)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "imu-abort":
            result = imu_command(backend, args, IMU_CMD_ABORT)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "imu-read-page":
            result = read_imu_page(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "recovery":
            result = trigger_recovery(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "calib-info":
            result = read_calib_info(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "calib-status":
            result = read_calib_status(backend, args)
            result.update({"ok": True, "operation": operation, "backend": backend.name})
            return result, 0
        if operation == "calib-read":
            return run_calib_read(backend, args)
        raise UvcXuError("unsupported operation: {}".format(operation))
    finally:
        backend.close()


def main(argv=None):
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    validate_args(args)
    operation = determine_operation(args)

    if operation == "calib-parse":
        result, rc = run_calib_parse(args)
    else:
        result, rc = run_device_operation(args, operation)

    if result is not None:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    return rc


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        error = {"ok": False, "error": str(exc)}
        if getattr(exc, "response", None) is not None:
            error["response"] = {key: value for key, value in exc.response.items() if key != "payload"}
        print(json.dumps(error, ensure_ascii=False, indent=2), file=sys.stderr)
        sys.exit(1)
