"""
Virtual Vending Machine Drive Board Simulator (SerialTransport compatible).

Allows testing the full SDK, GUI, and CLI without physical RS232 hardware.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from vending_sdk import (
    ENQUIRY_SLOT_OFFSET,
    CommandCode,
    FaultStatus,
    ReportedTempMode,
    SLOT_MAX,
    SLOT_MIN,
    calc_checksum,
    to_int8,
    to_uint8,
)


@dataclass
class VirtualBoardState:
    board_id: int = 0
    temp_control_enabled: bool = True
    temp_mode: ReportedTempMode = ReportedTempMode.REFRIGERATING
    target_temp: int = 5
    temp1: int = 6
    temp2: int = 8
    temp_return_diff: int = 2
    temp_compensation: int = 0
    defrost_time_min: int = 20
    working_time_min: int = 120
    fan_downtime_min: int = 120
    compressor_working: bool = True
    fan_working: bool = True
    heater_strip_working: bool = False
    glass_heating_working: bool = False
    lighting_working: bool = True
    door_open: bool = False
    slot_modes: dict[int, str] = field(
        default_factory=lambda: {s: "spiral" for s in range(SLOT_MIN, SLOT_MAX + 1)}
    )
    double_slots: set[int] = field(default_factory=set)
    faulty_slots: dict[int, int] = field(default_factory=dict)  # slot -> R3 fault code


class SimulatedDriveBoardTransport:
    """In-memory SerialTransport emulating a Vending Machine Drive Board."""

    def __init__(self, state: Optional[VirtualBoardState] = None) -> None:
        self.state = state or VirtualBoardState()
        self._is_open = True
        self._timeout: Optional[float] = 1.0
        self._rx_buffer = bytearray()

    @property
    def is_open(self) -> bool:
        return self._is_open

    @property
    def timeout(self) -> Optional[float]:
        return self._timeout

    @timeout.setter
    def timeout(self, value: Optional[float]) -> None:
        self._timeout = value

    def reset_input_buffer(self) -> None:
        self._rx_buffer.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self._is_open = False
        self._rx_buffer.clear()

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self._rx_buffer[:size])
        del self._rx_buffer[:size]
        return chunk

    def write(self, data: bytes) -> int:
        if not self._is_open:
            raise RuntimeError("Simulated port is closed")
        if len(data) != 6:
            return len(data)
        if ((data[0] + data[1]) & 0xFF) != 0xFF:
            return len(data)
        if ((data[2] + data[3]) & 0xFF) != 0xFF:
            return len(data)
        if ((data[4] + data[5]) & 0xFF) != 0xFF:
            return len(data)

        resp = self._handle_frame(data)
        self._rx_buffer.extend(resp)
        return len(data)

    @staticmethod
    def _build_5byte(board_id: int, r2: int, r3: int, r4: int) -> bytes:
        body = bytes((board_id & 0xFF, r2 & 0xFF, r3 & 0xFF, r4 & 0xFF))
        return body + bytes((calc_checksum(body),))

    def _build_18byte(self) -> bytes:
        st = self.state
        body = bytes((
            st.board_id & 0xFF,
            FaultStatus.NORMAL,
            1 if st.temp_control_enabled else 0,
            int(st.temp_mode),
            to_uint8(st.target_temp),
            to_uint8(st.temp1),
            to_uint8(st.temp2),
            st.temp_return_diff & 0xFF,
            st.defrost_time_min & 0xFF,
            st.working_time_min & 0xFF,
            st.fan_downtime_min & 0xFF,
            1 if st.compressor_working else 0,
            1 if st.fan_working else 0,
            1 if st.heater_strip_working else 0,
            1 if st.glass_heating_working else 0,
            1 if st.lighting_working else 0,
            1 if st.door_open else 0,
        ))
        return body + bytes((calc_checksum(body),))

    def _handle_frame(self, frame: bytes) -> bytes:
        board_id = frame[0]
        d3 = frame[2]
        d5 = frame[4]
        st = self.state

        # 1. Dispense product (0x01 ~ 0x50)
        if SLOT_MIN <= d3 <= SLOT_MAX:
            if d3 in st.faulty_slots:
                return self._build_5byte(board_id, FaultStatus.EXCEPTION, st.faulty_slots[d3], 0x00)
            r4 = 0xAA if d5 == 0xAA else 0x00
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, r4)

        # 6. Enquiry slot (0x79 ~ 0xC8)
        if (ENQUIRY_SLOT_OFFSET + SLOT_MIN) <= d3 <= (ENQUIRY_SLOT_OFFSET + SLOT_MAX):
            slot = d3 - ENQUIRY_SLOT_OFFSET
            if slot in st.faulty_slots:
                return self._build_5byte(board_id, FaultStatus.EXCEPTION, st.faulty_slots[slot], 0x00)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 2. Self diagnose
        if d3 == CommandCode.SELF_DIAGNOSE:
            if st.faulty_slots:
                first_fault = next(iter(st.faulty_slots.values()))
                return self._build_5byte(board_id, FaultStatus.EXCEPTION, first_fault, 0x00)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 3. Slot reset
        if d3 == CommandCode.SLOT_RESET:
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 4. Set slot mode
        if d3 == CommandCode.SET_SLOT_BELT and SLOT_MIN <= d5 <= SLOT_MAX:
            st.slot_modes[d5] = "belt"
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.SET_SLOT_SPIRAL and SLOT_MIN <= d5 <= SLOT_MAX:
            st.slot_modes[d5] = "spiral"
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.SET_ALL_SLOTS_SPIRAL:
            for s in st.slot_modes:
                st.slot_modes[s] = "spiral"
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.SET_ALL_SLOTS_BELT:
            for s in st.slot_modes:
                st.slot_modes[s] = "belt"
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 5. Combine / Split slot
        if d3 == CommandCode.SET_SLOT_SINGLE and SLOT_MIN <= d5 <= SLOT_MAX:
            st.double_slots.discard(d5)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.SET_SLOT_DOUBLE and SLOT_MIN <= d5 <= SLOT_MAX:
            st.double_slots.add(d5)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.SET_ALL_SLOTS_SINGLE:
            st.double_slots.clear()
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 7. Temperature setting
        if d3 == CommandCode.TEMP_RETURN_SET:
            st.temp_return_diff = d5
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.TEMP_COMPENSATION_SET:
            st.temp_compensation = to_int8(d5)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 8. Temperature control
        if d3 == CommandCode.TEMP_CONTROL_ENABLE:
            st.temp_control_enabled = (d5 == 0x01)
            if not st.temp_control_enabled:
                st.compressor_working = False
                st.heater_strip_working = False
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.TEMP_CONTROL_MODE:
            if d5 == 0x00:
                st.temp_mode = ReportedTempMode.HEATING
                st.compressor_working = False
                st.heater_strip_working = st.temp_control_enabled
            else:
                st.temp_mode = ReportedTempMode.REFRIGERATING
                st.compressor_working = st.temp_control_enabled
                st.heater_strip_working = False
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.TEMP_TARGET_SET:
            st.target_temp = to_int8(d5)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 9. Temperature read
        if d3 == CommandCode.TEMP_READ:
            return self._build_5byte(
                board_id,
                FaultStatus.NORMAL,
                to_uint8(st.temp1),
                to_uint8(st.temp2),
            )

        # 10. Compressor timers
        if d3 == CommandCode.COMPRESSOR_DEFROST_TIME:
            st.defrost_time_min = d5
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.COMPRESSOR_WORKING_TIME:
            st.working_time_min = d5
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)
        if d3 == CommandCode.COMPRESSOR_DOWNTIME:
            st.fan_downtime_min = d5
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 11. Heating glass
        if d3 == CommandCode.GLASS_HEAT:
            st.glass_heating_working = (d5 == 0x01)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 12. Lighting control
        if d3 == CommandCode.LIGHT_CONTROL:
            st.lighting_working = (d5 == 0xAA)
            return self._build_5byte(board_id, FaultStatus.NORMAL, 0x00, 0x00)

        # 13. Door status read
        if d3 == CommandCode.DOOR_STATUS_READ:
            return self._build_5byte(
                board_id,
                FaultStatus.NORMAL,
                0x01 if st.door_open else 0x00,
                0x00,
            )

        # 14. Read all parameters
        if d3 == CommandCode.READ_ALL_PARAMETERS:
            return self._build_18byte()

        return self._build_5byte(board_id, FaultStatus.EXCEPTION, 0x00, 0x00)
