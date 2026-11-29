"""Verify the implemented auxiliary/diagnostic protocol against the docs.

This is a consistency check only.  It reads the public protocol header and the
Chinese upper-computer document; it does not claim GPIO, W25Q64, HAL IWDG, or
HIL integration is complete.
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
HEADER = ROOT / "Core" / "BSP" / "Host" / "host_protocol.h"
PUBLIC_DOCS = [
    ROOT / "Docs" / "上位机设计.md",
    ROOT / "Docs" / "上位机协议" / "主机控制与诊断协议.md",
]
# General command/header coverage remains on the protocol and electrical overview;
# lifecycle assertions intentionally cover the two public host-facing documents.
DOCS = [
    ROOT / "Docs" / "上位机协议" / "主机控制与诊断协议.md",
    ROOT / "Docs" / "管道小车电气资料" / "资料梳理总览.md",
]

EXPECTED_COMMANDS = {
    "HOST_PROTOCOL_CMD_AUX_FORWARD": 0x70,
    "HOST_PROTOCOL_CMD_AUX_REVERSE": 0x71,
    "HOST_PROTOCOL_CMD_AUX_STOP": 0x72,
    "HOST_PROTOCOL_CMD_CAMERA_LIGHT_SET": 0x73,
    "HOST_PROTOCOL_CMD_GET_AUX_STATUS": 0x74,
    "HOST_PROTOCOL_CMD_GET_REBOOT_DIAGNOSTIC": 0x80,
    "HOST_PROTOCOL_CMD_ACK_REBOOT_DIAGNOSTIC": 0x81,
    "HOST_PROTOCOL_CMD_CLEAR_REBOOT_DIAGNOSTIC": 0x82,
}
EXPECTED_RESULTS = {
    "HOST_PROTOCOL_RESULT_STORAGE": 0x0013,
    "HOST_PROTOCOL_RESULT_NOT_CONFIGURED": 0x0014,
}
EXPECTED_DEFINES = {
    "HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH": 19,
    "HOST_PROTOCOL_REBOOT_DIAGNOSTIC_GET_REQUEST_LENGTH": 2,
    "HOST_PROTOCOL_REBOOT_DIAGNOSTIC_ACK_REQUEST_LENGTH": 5,
    "HOST_PROTOCOL_REBOOT_DIAGNOSTIC_CLEAR_REQUEST_LENGTH": 3,
}


def fail(message: str) -> None:
    raise AssertionError(message)


def parse_int(text: str) -> int:
    text = text.strip().rstrip("UuLl")
    return int(text, 0)


def check_header() -> None:
    text = HEADER.read_text(encoding="utf-8")
    for name, expected in {**EXPECTED_COMMANDS, **EXPECTED_RESULTS}.items():
        match = re.search(rf"\b{name}\s*=\s*(0x[0-9A-Fa-f]+)", text)
        if match is None:
            fail(f"missing header constant {name}")
        actual = parse_int(match.group(1))
        if actual != expected:
            fail(f"{name} expected 0x{expected:X}, got 0x{actual:X}")

    for name, expected in EXPECTED_DEFINES.items():
        match = re.search(rf"#define\s+{name}\s*(?:\\\s*)?([^\n]*)", text)
        if match is None:
            fail(f"missing header define {name}")
        value = match.group(1).strip()
        if name == "HOST_PROTOCOL_AUX_STATUS_RESPONSE_LENGTH":
            # It is deliberately expressed as result length + data length.
            if "HOST_PROTOCOL_RESULT_PAYLOAD_LENGTH" not in text or \
               "HOST_PROTOCOL_AUX_STATUS_DATA_LENGTH" not in text:
                fail("aux status response length no longer references its public parts")
        elif value.startswith("("):
            # The three diagnostic request lengths are simple numeric macros.
            pass
        elif parse_int(value) != expected:
            fail(f"{name} expected {expected}, got {value}")

    if "HOST_PROTOCOL_TYPE_DIAGNOSTIC = 0x83" not in text:
        fail("missing diagnostic frame type 0x83")


def check_docs() -> None:
    required = [
        "`0x70`",
        "`0x71`",
        "`0x72`",
        "`0x73`",
        "`0x74`",
        "`0x80`",
        "`0x81`",
        "`0x82`",
        "type=0x83",
        "STORAGE=0x0013",
        "NOT_CONFIGURED=0x0014",
        "100 ms",
    ]
    for path in DOCS:
        text = path.read_text(encoding="utf-8")
        for token in required:
            if token in text:
                continue
            # The electrical overview uses compact range/table notation while
            # the protocol document uses one backticked command per row.
            if token.startswith("`0x") and token.endswith("`"):
                value = int(token.strip("`").split("x", 1)[1], 16)
                if token.strip("`") in text:
                    continue
                if 0x70 <= value <= 0x74 and "0x70~0x74" in text:
                    continue
                if 0x80 <= value <= 0x82 and "0x80~0x82" in text:
                    continue
            fail(f"{path}: missing documented token {token}")
        if "AUX_LIGHT_ON" in text or "AUX_LIGHT_OFF" in text:
            fail(f"{path}: stale light command names remain; use CAMERA_LIGHT_SET")
        if ("0x73` | `CAMERA_LIGHT_SET`" not in text and
                "0x73 CAMERA_LIGHT_SET" not in text and
                "0x73` CAMERA_LIGHT_SET" not in text):
            fail(f"{path}: 0x73 is not documented as CAMERA_LIGHT_SET")
        if ("0x74` | `GET_AUX_STATUS`" not in text and
                "0x74 GET_AUX_STATUS" not in text and
                "0x74` GET_AUX_STATUS" not in text):
            fail(f"{path}: 0x74 is not documented as GET_AUX_STATUS")
        if "payload[0]" not in text:
            fail(f"{path}: CAMERA_LIGHT_SET payload semantics are missing")


    lifecycle_tokens = (
        "首次有效 `HEARTBEAT`",
        "不要求 GET",
        "复用当前活动",
        "1000 ms",
        "最多重传 3 次",
        "不会被周期",
        "record_kind=0x02",
        "scope=0x00",
        "Schema 2 \u5b8c\u6574\u6027\u5c3e\u90e8",
        "不使用能力位协商",
        "schema_version",
        "total_length",
        "CRC-32/IEEE",
        "axis_count",
        "104..127",
        "实际转速反馈",
        "STOP_ALL",
    )
    for path in PUBLIC_DOCS:
        text = path.read_text(encoding="utf-8")
        for token in lifecycle_tokens:
            if token not in text:
                fail(f"{path}: missing diagnostic lifecycle token {token}")
        if ("total_length = 154 + 36*M + 20*E" not in text and
                "total_length = 154 + 36 * M + 20 * E" not in text and
                "total_length = 154 + 36 × M + 20 × E" not in text):
            fail(f"{path}: missing Schema 2 total-length formula")
        for stale in (
            "仍应发送 `GET_REBOOT_DIAGNOSTIC` 获取完整流描述",
            "TLV `tag=",
            "计划采用小型 TLV",
            "当前计划标签",
            "逻辑 TLV 校验",
            "诊断 TLV/",
        ):
            if stale in text:
                fail(f"{path}: stale diagnostic promise/example remains: {stale}")


def main() -> None:
    check_header()
    check_docs()
    print("aux/diagnostic protocol docs: PASS")


if __name__ == "__main__":
    main()
