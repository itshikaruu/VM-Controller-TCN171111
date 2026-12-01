"""
Vending Machine Drive Board RS232 SDK (Python + PySerial).

Implements the complete 6-byte request / 5-byte (or 18-byte) response protocol
for vending machine drive boards (9600 baud, 8N1).
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, Optional, Protocol

import serial


# ---------------------------------------------------------------------------
# Protocol constants & enumerations
# ---------------------------------------------------------------------------

DEFAULT_BAUDRATE = 9600
DEFAULT_BYTESIZE = serial.EIGHTBITS
DEFAULT_PARITY = serial.PARITY_NONE
DEFAULT_STOPBITS = serial.STOPBITS_ONE

SLOT_MIN = 1
SLOT_MAX = 80
ENQUIRY_SLOT_OFFSET = 0x78  # 0x79 = slot 1, 0xC8 = slot 80

PARAM_DEFAULT_AA = 0xAA
PARAM_DEFAULT_55 = 0x55

# Timeouts in seconds (per SDK response time specifications)
TIMEOUT_DEFAULT = 1.0      # 1000 ms
TIMEOUT_DISPENSE = 6.0     # 6000 ms
TIMEOUT_SLOT_RESET = 60.0  # 1 minute (according to slot number)


class CommandCode(IntEnum):
    """D3 instruction codes from the SDK."""
    SELF_DIAGNOSE = 0x64
    SLOT_RESET = 0x65
    SET_SLOT_BELT = 0x68
    SET_SLOT_SPIRAL = 0x74
    SET_ALL_SLOTS_SPIRAL = 0x75
    SET_ALL_SLOTS_BELT = 0x76
    # 0x79..0xC8 = Enquiry Slot 1..80
    SET_SLOT_SINGLE = 0xC9
    SET_SLOT_DOUBLE = 0xCA
    SET_ALL_SLOTS_SINGLE = 0xCB
    TEMP_CONTROL_ENABLE = 0xCC
    TEMP_CONTROL_MODE = 0xCD
    TEMP_TARGET_SET = 0xCE
    TEMP_RETURN_SET = 0xCF
    TEMP_COMPENSATION_SET = 0xD0
    COMPRESSOR_DEFROST_TIME = 0xD1
    COMPRESSOR_WORKING_TIME = 0xD2
    COMPRESSOR_DOWNTIME = 0xD3
    GLASS_HEAT = 0xD4
    TEMP_READ = 0xDC
    LIGHT_CONTROL = 0xDD
    DOOR_STATUS_READ = 0xDF
    READ_ALL_PARAMETERS = 0xE5


class FaultStatus(IntEnum):
    """R2 fault status byte."""
    NORMAL = 0x5D
    EXCEPTION = 0x5C


class TempControlModeCommand(IntEnum):
    """D5 parameter for instruction 0xCD (Set refrigerating or heating)."""
    HEATING = 0x00
    REFRIGERATING = 0x01


class ReportedTempMode(IntEnum):
    """Byte4 in 0xE5 (Read all parameters) response."""
    NONE = 0
    REFRIGERATING = 1
    HEATING = 2


MOTOR_MOS_FAULT_MAP: dict[int, str] = {
    0: "Motor dan MOS tube normal",
    1: "PMOS short circuit",
    2: "NMOS short circuit",
    3: "Motor circuit fault",
    4: "Motor open circuit",
    5: "Motor rotation timeout",
}

DROP_SENSOR_FAULT_MAP: dict[int, str] = {
    0: "Drop sensor normal",
    1: "Drop sensor output saat tidak ada transmisi",
    2: "Tidak ada output sinyal saat drop sensor dinonaktifkan/error",
    3: "Drop sensor mengeluarkan sinyal saat dispense produk",
}


class VendingProtocolError(Exception):
    """Raised on invalid parameters, serial timeout, or checksum mismatch."""


# ---------------------------------------------------------------------------
# Byte / signed integer helpers
# ---------------------------------------------------------------------------

def to_uint8(value: int) -> int:
    """Convert signed/unsigned integer (-128..255) to uint8 byte (0..255)."""
    if -128 <= value < 0:
        return value & 0xFF
    if 0 <= value <= 0xFF:
        return value
    raise ValueError(f"Nilai byte di luar rentang (-128..255): {value}")


def to_int8(byte_val: int) -> int:
    """Convert uint8 byte (0..255) to signed int8 (-128..127)."""
    byte_val &= 0xFF
    return byte_val if byte_val < 128 else byte_val - 256


def validate_slot(slot: int) -> int:
    """Validate slot number in range 1..80."""
    if not (SLOT_MIN <= slot <= SLOT_MAX):
        raise ValueError(f"Nomor slot harus {SLOT_MIN}..{SLOT_MAX}, bukan {slot}")
    return slot


def build_frame(board_id: int, d3: int, d5: int) -> bytes:
    """
    Build a 6-byte Upper Computer -> Drive Board frame.
    Checking rule: D1+D2=0xFF, D3+D4=0xFF, D5+D6=0xFF.
    """
    d1 = board_id & 0xFF
    d2 = 0xFF - d1
    d3_b = d3 & 0xFF
    d4 = 0xFF - d3_b
    d5_b = to_uint8(d5)
    d6 = 0xFF - d5_b
    return bytes((d1, d2, d3_b, d4, d5_b, d6))


def calc_checksum(data: bytes) -> int:
    """Calculate modulo-256 sum checksum."""
    return sum(data) & 0xFF


def format_hex(data: bytes) -> str:
    """Format bytes as uppercase space-separated hex string."""
    return " ".join(f"{b:02X}" for b in data)


def interpret_temperature(raw_signed: int) -> str:
    """Return human-readable interpretation for temperature probe readings."""
    if raw_signed == -21:
        return "Probe tidak terpasang (-21 / 0xEB)"
    if raw_signed == 101:
        return "Probe short circuit (101 / 0x65)"
    return f"{raw_signed} °C"


# ---------------------------------------------------------------------------
# Response dataclasses
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class FaultParseCode:
    raw: int
    motor_code: int
    drop_sensor_code: int
    motor_message: str
    drop_sensor_message: str

    @classmethod
    def from_byte(cls, r3: int) -> "FaultParseCode":
        motor_code = (r3 >> 4) & 0x0F
        drop_code = r3 & 0x0F
        return cls(
            raw=r3,
            motor_code=motor_code,
            drop_sensor_code=drop_code,
            motor_message=MOTOR_MOS_FAULT_MAP.get(motor_code, f"Undefined (Y={motor_code})"),
            drop_sensor_message=DROP_SENSOR_FAULT_MAP.get(drop_code, f"Undefined (Z={drop_code})"),
        )


@dataclass(frozen=True)
class StandardResponse:
    raw: bytes
    board_id: int
    status_code: int
    fault: FaultParseCode
    dispense_zone_bit: int
    checksum: int

    @property
    def is_normal(self) -> bool:
        return self.status_code == FaultStatus.NORMAL

    @property
    def product_dispensed_detected(self) -> bool:
        return self.dispense_zone_bit == 0xAA

    @classmethod
    def parse(cls, data: bytes) -> "StandardResponse":
        if len(data) != 5:
            raise VendingProtocolError(
                f"Respons standar harus 5 byte, diterima {len(data)} byte: {format_hex(data)}"
            )
        expected = calc_checksum(data[:4])
        if data[4] != expected:
            raise VendingProtocolError(
                f"Checksum respons tidak valid: diterima 0x{data[4]:02X}, "
                f"seharusnya 0x{expected:02X} ({format_hex(data)})"
            )
        return cls(
            raw=data,
            board_id=data[0],
            status_code=data[1],
            fault=FaultParseCode.from_byte(data[2]),
            dispense_zone_bit=data[3],
            checksum=data[4],
        )


@dataclass(frozen=True)
class TemperatureReading:
    raw_response: StandardResponse
    temp1: int
    temp2: int

    @property
    def temp1_text(self) -> str:
        return interpret_temperature(self.temp1)

    @property
    def temp2_text(self) -> str:
        return interpret_temperature(self.temp2)


@dataclass(frozen=True)
class DoorStatusReading:
    raw_response: StandardResponse
    is_open: bool

    @property
    def status_text(self) -> str:
        return "Terbuka (Open)" if self.is_open else "Tertutup (Close)"


@dataclass(frozen=True)
class AllParametersResponse:
    raw: bytes
    board_id: int
    fixed_flag: int
    temp_control_enabled: bool
    temp_mode: ReportedTempMode
    target_temp: int
    temp1: int
    temp2: int
    temp_return_diff: int
    defrost_time_min: int
    working_time_min: int
    fan_downtime_min: int
    compressor_working: bool
    fan_working: bool
    heater_strip_working: bool
    glass_heating_working: bool
    lighting_working: bool
    door_open: bool
    checksum: int

    @classmethod
    def parse(cls, data: bytes) -> "AllParametersResponse":
        if len(data) != 18:
            raise VendingProtocolError(
                f"Respons Read All Parameters harus 18 byte, diterima {len(data)} byte: {format_hex(data)}"
            )
        expected = calc_checksum(data[:17])
        if data[17] != expected:
            raise VendingProtocolError(
                f"Checksum 18-byte tidak valid: diterima 0x{data[17]:02X}, "
                f"seharusnya 0x{expected:02X} ({format_hex(data)})"
            )
        try:
            mode = ReportedTempMode(data[3])
        except ValueError:
            mode = ReportedTempMode.NONE

        return cls(
            raw=data,
            board_id=data[0],
            fixed_flag=data[1],
            temp_control_enabled=(data[2] == 1),
            temp_mode=mode,
            target_temp=to_int8(data[4]),
            temp1=to_int8(data[5]),
            temp2=to_int8(data[6]),
            temp_return_diff=data[7],
            defrost_time_min=data[8],
            working_time_min=data[9],
            fan_downtime_min=data[10],
            compressor_working=(data[11] == 1),
            fan_working=(data[12] == 1),
            heater_strip_working=(data[13] == 1),
            glass_heating_working=(data[14] == 1),
            lighting_working=(data[15] == 1),
            door_open=(data[16] == 1),
            checksum=data[17],
        )


@dataclass(frozen=True)
class SlotTestItem:
    slot: int
    ok: bool
    response: Optional[StandardResponse]
    error: Optional[str] = None


@dataclass(frozen=True)
class SlotBatchTestResult:
    mode: str
    start_slot: int
    end_slot: int
    items: list[SlotTestItem]
    cancelled: bool = False

    @property
    def total(self) -> int:
        return len(self.items)

    @property
    def passed_slots(self) -> list[int]:
        return [item.slot for item in self.items if item.ok]

    @property
    def failed_slots(self) -> list[int]:
        return [item.slot for item in self.items if not item.ok]

    @property
    def all_ok(self) -> bool:
        return not self.cancelled and all(item.ok for item in self.items)


# ---------------------------------------------------------------------------
# Transport abstraction (PySerial or custom/simulator transport)
# ---------------------------------------------------------------------------

class SerialTransport(Protocol):
    @property
    def is_open(self) -> bool: ...
    @property
    def timeout(self) -> Optional[float]: ...
    @timeout.setter
    def timeout(self, value: Optional[float]) -> None: ...
    def reset_input_buffer(self) -> None: ...
    def write(self, data: bytes) -> int: ...
    def flush(self) -> None: ...
    def read(self, size: int = 1) -> bytes: ...
    def close(self) -> None: ...


# ---------------------------------------------------------------------------
# Main Drive Board Controller Class
# ---------------------------------------------------------------------------

LogCallback = Callable[[str, bytes, str], None]


class VendingDriveBoard:
    """
    Controller for Vending Machine Drive Board over RS232 (PySerial).

    All 14 instruction groups from the SDK are implemented as methods.
    """

    def __init__(
        self,
        port: Optional[str] = None,
        board_id: int = 0,
        baudrate: int = DEFAULT_BAUDRATE,
        transport: Optional[SerialTransport] = None,
        on_traffic: Optional[LogCallback] = None,
    ) -> None:
        self.port = port
        self.board_id = board_id & 0xFF
        self.baudrate = baudrate
        self._transport: Optional[SerialTransport] = transport
        self._lock = threading.Lock()
        self.on_traffic = on_traffic

    @property
    def is_connected(self) -> bool:
        return self._transport is not None and bool(self._transport.is_open)

    def connect(self, port: Optional[str] = None, baudrate: Optional[int] = None) -> None:
        """Open the RS232 serial port using PySerial (9600, 8N1)."""
        if port is not None:
            self.port = port
        if baudrate is not None:
            self.baudrate = baudrate
        if not self.port:
            raise VendingProtocolError("Serial port belum dipilih.")
        if self.is_connected:
            self.disconnect()

        self._transport = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=DEFAULT_BYTESIZE,
            parity=DEFAULT_PARITY,
            stopbits=DEFAULT_STOPBITS,
            timeout=TIMEOUT_DEFAULT,
        )

    def attach_transport(self, transport: SerialTransport) -> None:
        """Attach a custom/mock serial transport (useful for simulation & tests)."""
        if self.is_connected:
            self.disconnect()
        self._transport = transport

    def disconnect(self) -> None:
        """Close the active serial connection."""
        with self._lock:
            if self._transport is not None:
                try:
                    self._transport.close()
                finally:
                    self._transport = None

    def _log(self, direction: str, data: bytes, note: str = "") -> None:
        if self.on_traffic is not None:
            self.on_traffic(direction, data, note)

    def _read_exact(self, size: int, timeout_s: float) -> bytes:
        assert self._transport is not None
        self._transport.timeout = timeout_s
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            self._transport.timeout = remaining
            chunk = self._transport.read(size - len(buf))
            if chunk:
                buf.extend(chunk)
            else:
                # PySerial returns b"" after timeout elapsed
                break
        return bytes(buf)

    def exchange(
        self,
        d3: int,
        d5: int,
        expected_len: int = 5,
        timeout_s: float = TIMEOUT_DEFAULT,
        board_id: Optional[int] = None,
        description: str = "",
    ) -> bytes:
        """Send a 6-byte command frame and read expected response bytes."""
        bid = self.board_id if board_id is None else (board_id & 0xFF)
        frame = build_frame(bid, d3, d5)

        with self._lock:
            if not self.is_connected or self._transport is None:
                raise VendingProtocolError("Drive board belum terhubung ke port serial.")

            self._transport.reset_input_buffer()
            self._log("TX", frame, description)
            self._transport.write(frame)
            self._transport.flush()

            raw_resp = self._read_exact(expected_len, timeout_s)
            self._log("RX", raw_resp, description)

        if len(raw_resp) == 0:
            raise VendingProtocolError(
                f"Timeout ({timeout_s:.1f}s): tidak ada respons dari Drive Board #{bid}."
            )
        if len(raw_resp) != expected_len:
            raise VendingProtocolError(
                f"Respons tidak lengkap: diharapkan {expected_len} byte, "
                f"diterima {len(raw_resp)} byte ({format_hex(raw_resp)})."
            )
        return raw_resp

    def _send_standard(
        self,
        d3: int,
        d5: int,
        timeout_s: float = TIMEOUT_DEFAULT,
        board_id: Optional[int] = None,
        description: str = "",
    ) -> StandardResponse:
        raw = self.exchange(
            d3=d3,
            d5=d5,
            expected_len=5,
            timeout_s=timeout_s,
            board_id=board_id,
            description=description,
        )
        return StandardResponse.parse(raw)

    # -----------------------------------------------------------------------
    # 1. Dispense Product (0x01 ~ 0x50)
    # -----------------------------------------------------------------------
    def dispense_product(
        self,
        slot: int,
        use_drop_sensor: bool = True,
        board_id: Optional[int] = None,
    ) -> StandardResponse:
        """
        SDK #1: Dispense product from slot 1..80.
        D5 = 0xAA (with drop sensor) or 0x55 (without drop sensor).
        Response timeout: 6000 ms.
        """
        validate_slot(slot)
        d5 = PARAM_DEFAULT_AA if use_drop_sensor else PARAM_DEFAULT_55
        sensor_txt = "dengan drop sensor" if use_drop_sensor else "tanpa drop sensor"
        return self._send_standard(
            d3=slot,
            d5=d5,
            timeout_s=TIMEOUT_DISPENSE,
            board_id=board_id,
            description=f"Dispense Slot {slot} ({sensor_txt})",
        )

    # -----------------------------------------------------------------------
    # 2. Self Diagnose (0x64)
    # -----------------------------------------------------------------------
    def self_diagnose(
        self,
        detect_drop_sensor: bool = True,
        board_id: Optional[int] = None,
    ) -> StandardResponse:
        """
        SDK #2: Self-diagnose all MOS tubes and optionally drop sensor.
        D5 = 0xAA (detect MOS + drop sensor) or 0x55 (detect MOS only).
        """
        d5 = PARAM_DEFAULT_AA if detect_drop_sensor else PARAM_DEFAULT_55
        note = "Self Diagnose (MOS + Drop Sensor)" if detect_drop_sensor else "Self Diagnose (MOS only)"
        return self._send_standard(
            d3=CommandCode.SELF_DIAGNOSE,
            d5=d5,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=note,
        )

    # -----------------------------------------------------------------------
    # 3. Slot Reset (0x65)
    # -----------------------------------------------------------------------
    def slot_reset(self, board_id: Optional[int] = None) -> StandardResponse:
        """
        SDK #3: Reset all slots (all slots take a turn).
        Response timeout: 1 minute (60s).
        """
        return self._send_standard(
            d3=CommandCode.SLOT_RESET,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_SLOT_RESET,
            board_id=board_id,
            description="Slot Reset (semua slot)",
        )

    # -----------------------------------------------------------------------
    # 4. Set Slot Mode (0x68, 0x74, 0x75, 0x76)
    # -----------------------------------------------------------------------
    def set_slot_belt(self, slot: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #4A: Set one slot (1..80) as belt slot (0x68)."""
        validate_slot(slot)
        return self._send_standard(
            d3=CommandCode.SET_SLOT_BELT,
            d5=slot,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Slot {slot} -> Belt",
        )

    def set_slot_spiral(self, slot: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #4B: Set one slot (1..80) as spiral slot (0x74)."""
        validate_slot(slot)
        return self._send_standard(
            d3=CommandCode.SET_SLOT_SPIRAL,
            d5=slot,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Slot {slot} -> Spiral",
        )

    def set_all_slots_spiral(self, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #4C: Set all slots as spiral slot (0x75)."""
        return self._send_standard(
            d3=CommandCode.SET_ALL_SLOTS_SPIRAL,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Set All Slots -> Spiral",
        )

    def set_all_slots_belt(self, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #4D: Set all slots as belt slot (0x76)."""
        return self._send_standard(
            d3=CommandCode.SET_ALL_SLOTS_BELT,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Set All Slots -> Belt",
        )

    # -----------------------------------------------------------------------
    # 5. Combine and Split Slot (0xC9, 0xCA, 0xCB)
    # -----------------------------------------------------------------------
    def set_slot_single(self, slot: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #5A: Split/set slot pair starting at `slot` as single slots (0xC9)."""
        validate_slot(slot)
        return self._send_standard(
            d3=CommandCode.SET_SLOT_SINGLE,
            d5=slot,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Split Slot {slot} -> Single",
        )

    def set_slot_double(self, slot: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #5B: Combine slot `slot` & `slot+1` as double slot (0xCA)."""
        validate_slot(slot)
        return self._send_standard(
            d3=CommandCode.SET_SLOT_DOUBLE,
            d5=slot,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Combine Slot {slot} -> Double",
        )

    def set_all_slots_single(self, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #5C: Set all slots as single slot (0xCB)."""
        return self._send_standard(
            d3=CommandCode.SET_ALL_SLOTS_SINGLE,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Set All Slots -> Single",
        )

    # -----------------------------------------------------------------------
    # 6. Enquiry Slot (0x79 ~ 0xC8)
    # -----------------------------------------------------------------------
    def enquiry_slot(self, slot: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #6: Check if slot (1..80) exists normally (0x78 + slot)."""
        validate_slot(slot)
        cmd = ENQUIRY_SLOT_OFFSET + slot
        return self._send_standard(
            d3=cmd,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Enquiry Slot {slot} (0x{cmd:02X})",
        )

    # -----------------------------------------------------------------------
    # 7. Temperature Setting (0xCF, 0xD0)
    # -----------------------------------------------------------------------
    def set_temperature_return(self, return_diff: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #7A: Set temperature return difference / hysteresis in °C (0xCF, typically 1..10)."""
        if not (1 <= return_diff <= 10):
            raise ValueError(f"Temperature return harus 1..10 °C, bukan {return_diff}")
        return self._send_standard(
            d3=CommandCode.TEMP_RETURN_SET,
            d5=return_diff,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Temp Return = {return_diff} °C",
        )

    def set_temperature_compensation(self, compensation: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #7B: Set temperature compensation in °C (0xD0, signed int8)."""
        if not (-20 <= compensation <= 20):
            raise ValueError(f"Temperature compensation harus -20..20 °C, bukan {compensation}")
        return self._send_standard(
            d3=CommandCode.TEMP_COMPENSATION_SET,
            d5=compensation,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Temp Compensation = {compensation} °C",
        )

    # -----------------------------------------------------------------------
    # 8. Temperature Control (0xCC, 0xCD, 0xCE)
    # -----------------------------------------------------------------------
    def set_temperature_control_enabled(
        self,
        enabled: bool,
        board_id: Optional[int] = None,
    ) -> StandardResponse:
        """SDK #8A: Enable (0x01) or disable (0x00) temperature control (0xCC)."""
        d5 = 0x01 if enabled else 0x00
        return self._send_standard(
            d3=CommandCode.TEMP_CONTROL_ENABLE,
            d5=d5,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Temp Control = {'ON' if enabled else 'OFF'}",
        )

    def set_temperature_mode(
        self,
        mode: TempControlModeCommand,
        board_id: Optional[int] = None,
    ) -> StandardResponse:
        """SDK #8B: Set heating (0x00) or refrigerating (0x01) mode (0xCD)."""
        mode_enum = TempControlModeCommand(mode)
        label = "Heating" if mode_enum == TempControlModeCommand.HEATING else "Refrigerating"
        return self._send_standard(
            d3=CommandCode.TEMP_CONTROL_MODE,
            d5=int(mode_enum),
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Temp Mode = {label}",
        )

    def set_target_temperature(self, target_temp: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #8C: Set target temperature in °C (-10..100) (0xCE)."""
        if not (-10 <= target_temp <= 100):
            raise ValueError(f"Target temperature harus -10..100 °C, bukan {target_temp}")
        return self._send_standard(
            d3=CommandCode.TEMP_TARGET_SET,
            d5=target_temp,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Target Temp = {target_temp} °C",
        )

    def configure_temperature_control(
        self,
        enabled: bool,
        mode: TempControlModeCommand,
        target_temp: int,
        board_id: Optional[int] = None,
    ) -> tuple[StandardResponse, StandardResponse, StandardResponse]:
        """
        SDK #8 Sequence: Send 0xCC -> 0xCD -> 0xCE in order as required by the SDK
        when configuring refrigeration/heating (power-fail saving).
        """
        r1 = self.set_temperature_control_enabled(enabled, board_id=board_id)
        r2 = self.set_temperature_mode(mode, board_id=board_id)
        r3 = self.set_target_temperature(target_temp, board_id=board_id)
        return (r1, r2, r3)

    # -----------------------------------------------------------------------
    # 9. Temperature Read (0xDC)
    # -----------------------------------------------------------------------
    def read_temperature(self, board_id: Optional[int] = None) -> TemperatureReading:
        """
        SDK #9: Read Temperature 1 (R3) and Standby Temperature 2 (R4) as signed int8.
        -21 (0xEB) = no probe, 101 (0x65) = short circuit, -20..100 = normal.
        """
        resp = self._send_standard(
            d3=CommandCode.TEMP_READ,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Read Temperature",
        )
        return TemperatureReading(
            raw_response=resp,
            temp1=to_int8(resp.raw[2]),
            temp2=to_int8(resp.raw[3]),
        )

    # -----------------------------------------------------------------------
    # 10. Set Compressor Refrigeration & Defrost Time (0xD1, 0xD2, 0xD3)
    # -----------------------------------------------------------------------
    def set_compressor_defrost_time(self, minutes: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #10A: Set compressor defrost time in minutes (0xD1, SDK range 10..60)."""
        if not (1 <= minutes <= 255):
            raise ValueError(f"Defrost time harus 1..255 menit, bukan {minutes}")
        return self._send_standard(
            d3=CommandCode.COMPRESSOR_DEFROST_TIME,
            d5=minutes,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Defrost Time = {minutes} menit",
        )

    def set_compressor_working_time(self, minutes: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #10B: Set compressor working time in minutes (0xD2, SDK range 30..240)."""
        if not (1 <= minutes <= 255):
            raise ValueError(f"Working time harus 1..255 menit, bukan {minutes}")
        return self._send_standard(
            d3=CommandCode.COMPRESSOR_WORKING_TIME,
            d5=minutes,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Compressor Working Time = {minutes} menit",
        )

    def set_compressor_downtime(self, minutes: int, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #10C: Set fan/compressor downtime in minutes (0xD3, SDK range 60..180)."""
        if not (1 <= minutes <= 255):
            raise ValueError(f"Downtime harus 1..255 menit, bukan {minutes}")
        return self._send_standard(
            d3=CommandCode.COMPRESSOR_DOWNTIME,
            d5=minutes,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Set Compressor Downtime = {minutes} menit",
        )

    # -----------------------------------------------------------------------
    # 11. Heating Glass (0xD4)
    # -----------------------------------------------------------------------
    def set_heating_glass(self, enabled: bool, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #11: Enable (0x01) or disable (0x00) glass heating (0xD4)."""
        d5 = 0x01 if enabled else 0x00
        return self._send_standard(
            d3=CommandCode.GLASS_HEAT,
            d5=d5,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Heating Glass = {'ON' if enabled else 'OFF'}",
        )

    # -----------------------------------------------------------------------
    # 12. Light Control (0xDD)
    # -----------------------------------------------------------------------
    def set_light(self, enabled: bool, board_id: Optional[int] = None) -> StandardResponse:
        """SDK #12: Turn ON (0xAA) or OFF (0x55) lighting (0xDD)."""
        d5 = PARAM_DEFAULT_AA if enabled else PARAM_DEFAULT_55
        return self._send_standard(
            d3=CommandCode.LIGHT_CONTROL,
            d5=d5,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description=f"Light = {'ON' if enabled else 'OFF'}",
        )

    # -----------------------------------------------------------------------
    # 13. Door Status Read (0xDF)
    # -----------------------------------------------------------------------
    def read_door_status(self, board_id: Optional[int] = None) -> DoorStatusReading:
        """SDK #13: Read door status (R3: 0x00 = close, 0x01 = open) (0xDF)."""
        resp = self._send_standard(
            d3=CommandCode.DOOR_STATUS_READ,
            d5=PARAM_DEFAULT_55,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Read Door Status",
        )
        return DoorStatusReading(raw_response=resp, is_open=(resp.raw[2] == 0x01))

    # -----------------------------------------------------------------------
    # 14. Read All Parameters (0xE5)
    # -----------------------------------------------------------------------
    def read_all_parameters(self, board_id: Optional[int] = None) -> AllParametersResponse:
        """SDK #14: Read all 18 parameter & status bytes (0xE5)."""
        raw = self.exchange(
            d3=CommandCode.READ_ALL_PARAMETERS,
            d5=PARAM_DEFAULT_55,
            expected_len=18,
            timeout_s=TIMEOUT_DEFAULT,
            board_id=board_id,
            description="Read All Parameters",
        )
        return AllParametersResponse.parse(raw)

    # -----------------------------------------------------------------------
    # Batch Slot Testing (Test 1 Row / Range / All Slots)
    # -----------------------------------------------------------------------
    def test_slot_range(
        self,
        start_slot: int,
        end_slot: int,
        mode: str = "enquiry",
        use_drop_sensor: bool = True,
        delay_s: float = 0.05,
        board_id: Optional[int] = None,
        on_progress: Optional[Callable[[SlotTestItem, int, int], None]] = None,
        stop_event: Optional[threading.Event] = None,
    ) -> SlotBatchTestResult:
        """
        Test a contiguous range of slots (`start_slot`..`end_slot`, within 1..80).

        mode:
          - "enquiry": uses Enquiry Slot (0x79~0xC8) to verify circuit/existence without rotating motor.
          - "dispense": uses Dispense Product (0x01~0x50) to spin each slot motor individually.
        """
        validate_slot(start_slot)
        validate_slot(end_slot)
        if start_slot > end_slot:
            raise ValueError(f"start_slot ({start_slot}) tidak boleh lebih besar dari end_slot ({end_slot})")
        if mode not in ("enquiry", "dispense"):
            raise ValueError(f"Mode test tidak valid: {mode!r} (gunakan 'enquiry' atau 'dispense')")

        total = end_slot - start_slot + 1
        items: list[SlotTestItem] = []
        cancelled = False

        for idx, slot in enumerate(range(start_slot, end_slot + 1), start=1):
            if stop_event is not None and stop_event.is_set():
                cancelled = True
                break

            try:
                if mode == "enquiry":
                    resp = self.enquiry_slot(slot, board_id=board_id)
                else:
                    resp = self.dispense_product(
                        slot,
                        use_drop_sensor=use_drop_sensor,
                        board_id=board_id,
                    )
                item = SlotTestItem(slot=slot, ok=resp.is_normal, response=resp)
            except VendingProtocolError as exc:
                item = SlotTestItem(slot=slot, ok=False, response=None, error=str(exc))

            items.append(item)
            if on_progress is not None:
                on_progress(item, idx, total)

            if delay_s > 0 and idx < total:
                if stop_event is not None:
                    if stop_event.wait(delay_s):
                        cancelled = True
                        break
                else:
                    time.sleep(delay_s)

        return SlotBatchTestResult(
            mode=mode,
            start_slot=start_slot,
            end_slot=end_slot,
            items=items,
            cancelled=cancelled,
        )

    def test_slot_row(
        self,
        row: int,
        slots_per_row: int = 10,
        mode: str = "enquiry",
        use_drop_sensor: bool = True,
        delay_s: float = 0.05,
        board_id: Optional[int] = None,
        on_progress: Optional[Callable[[SlotTestItem, int, int], None]] = None,
        stop_event: Optional[threading.Event] = None,
    ) -> SlotBatchTestResult:
        """
        Test 1 row of slots (default 10 slots/row: Row 1 = 1..10, Row 2 = 11..20, ..., Row 8 = 71..80).
        """
        if row < 1 or slots_per_row < 1:
            raise ValueError("Nomor baris dan slots_per_row harus >= 1")
        start_slot = (row - 1) * slots_per_row + 1
        if start_slot > SLOT_MAX:
            raise ValueError(f"Baris {row} melebihi batas maksimum {SLOT_MAX} slot")
        end_slot = min(SLOT_MAX, row * slots_per_row)
        return self.test_slot_range(
            start_slot=start_slot,
            end_slot=end_slot,
            mode=mode,
            use_drop_sensor=use_drop_sensor,
            delay_s=delay_s,
            board_id=board_id,
            on_progress=on_progress,
            stop_event=stop_event,
        )

    def test_all_slots(
        self,
        mode: str = "enquiry",
        use_drop_sensor: bool = True,
        delay_s: float = 0.05,
        board_id: Optional[int] = None,
        on_progress: Optional[Callable[[SlotTestItem, int, int], None]] = None,
        stop_event: Optional[threading.Event] = None,
    ) -> SlotBatchTestResult:
        """Test all 80 slots (1..80) sequentially."""
        return self.test_slot_range(
            start_slot=SLOT_MIN,
            end_slot=SLOT_MAX,
            mode=mode,
            use_drop_sensor=use_drop_sensor,
            delay_s=delay_s,
            board_id=board_id,
            on_progress=on_progress,
            stop_event=stop_event,
        )

    # -----------------------------------------------------------------------
    # Raw command helper
    # -----------------------------------------------------------------------
    def send_raw_instruction(
        self,
        d3: int,
        d5: int,
        expected_len: int = 5,
        timeout_s: float = TIMEOUT_DEFAULT,
        board_id: Optional[int] = None,
    ) -> bytes:
        """Send an arbitrary D3/D5 instruction pair with automatic complement & checksum."""
        return self.exchange(
            d3=d3,
            d5=d5,
            expected_len=expected_len,
            timeout_s=timeout_s,
            board_id=board_id,
            description=f"Raw Command D3=0x{d3:02X} D5=0x{to_uint8(d5):02X}",
        )
