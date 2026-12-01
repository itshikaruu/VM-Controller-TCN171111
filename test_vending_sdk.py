"""
Unit tests for Vending Machine Drive Board SDK & Simulator.

Memverifikasi seluruh contoh frame byte-per-byte dari dokumen SDK PDF
serta round-trip komunikasi untuk semua 14 instruksi.
"""

from __future__ import annotations

import threading
import unittest

from simulator import SimulatedDriveBoardTransport, VirtualBoardState
from vending_sdk import (
    AllParametersResponse,
    ReportedTempMode,
    StandardResponse,
    TempControlModeCommand,
    VendingDriveBoard,
    VendingProtocolError,
    build_frame,
    calc_checksum,
    to_int8,
    to_uint8,
)


class RecordingTransport(SimulatedDriveBoardTransport):
    """Simulator that records all TX frames sent by VendingDriveBoard."""

    def __init__(self, state: VirtualBoardState | None = None) -> None:
        super().__init__(state)
        self.tx_frames: list[bytes] = []

    def write(self, data: bytes) -> int:
        self.tx_frames.append(bytes(data))
        return super().write(data)


class TestSDKProtocolFrames(unittest.TestCase):
    def test_sdk_pdf_exact_tx_frames(self) -> None:
        # 1. Dispense product examples
        self.assertEqual(build_frame(0, 0x01, 0x55), bytes.fromhex("00 FF 01 FE 55 AA"))
        self.assertEqual(build_frame(1, 0x02, 0xAA), bytes.fromhex("01 FE 02 FD AA 55"))

        # 2. Self-diagnose examples
        self.assertEqual(build_frame(0, 0x64, 0xAA), bytes.fromhex("00 FF 64 9B AA 55"))
        self.assertEqual(build_frame(1, 0x64, 0x55), bytes.fromhex("01 FE 64 9B 55 AA"))

        # 3. Slot Reset
        self.assertEqual(build_frame(0, 0x65, 0x55), bytes.fromhex("00 FF 65 9A 55 AA"))

        # 4. Set Slot Mode
        self.assertEqual(build_frame(0, 0x68, 0x01), bytes.fromhex("00 FF 68 97 01 FE"))
        self.assertEqual(build_frame(0, 0x74, 0x02), bytes.fromhex("00 FF 74 8B 02 FD"))
        self.assertEqual(build_frame(0, 0x75, 0x55), bytes.fromhex("00 FF 75 8A 55 AA"))
        self.assertEqual(build_frame(0, 0x76, 0x55), bytes.fromhex("00 FF 76 89 55 AA"))

        # 5. Combine or Split Slot
        self.assertEqual(build_frame(0, 0xC9, 0x01), bytes.fromhex("00 FF C9 36 01 FE"))
        self.assertEqual(build_frame(0, 0xCA, 0x03), bytes.fromhex("00 FF CA 35 03 FC"))
        self.assertEqual(build_frame(0, 0xCB, 0x55), bytes.fromhex("00 FF CB 34 55 AA"))

        # 6. Enquiry Slot
        self.assertEqual(build_frame(0, 0x79, 0x55), bytes.fromhex("00 FF 79 86 55 AA"))
        self.assertEqual(build_frame(1, 0x7A, 0x55), bytes.fromhex("01 FE 7A 85 55 AA"))

        # 7. Temperature Setting
        self.assertEqual(build_frame(0, 0xCF, 0x02), bytes.fromhex("00 FF CF 30 02 FD"))
        self.assertEqual(build_frame(0, 0xD0, 0x01), bytes.fromhex("00 FF D0 2F 01 FE"))

        # 8. Temperature Control
        self.assertEqual(build_frame(0, 0xCC, 0x00), bytes.fromhex("00 FF CC 33 00 FF"))
        self.assertEqual(build_frame(0, 0xCC, 0x01), bytes.fromhex("00 FF CC 33 01 FE"))
        self.assertEqual(build_frame(0, 0xCD, 0x00), bytes.fromhex("00 FF CD 32 00 FF"))
        self.assertEqual(build_frame(0, 0xCD, 0x01), bytes.fromhex("00 FF CD 32 01 FE"))
        self.assertEqual(build_frame(0, 0xCE, 0x05), bytes.fromhex("00 FF CE 31 05 FA"))

        # 9. Temperature Read
        self.assertEqual(build_frame(0, 0xDC, 0x55), bytes.fromhex("00 FF DC 23 55 AA"))

        # 10. Compressor Defrost / Working / Downtime
        self.assertEqual(build_frame(0, 0xD1, 0x14), bytes.fromhex("00 FF D1 2E 14 EB"))
        self.assertEqual(build_frame(0, 0xD2, 0x78), bytes.fromhex("00 FF D2 2D 78 87"))
        self.assertEqual(build_frame(0, 0xD3, 0x78), bytes.fromhex("00 FF D3 2C 78 87"))

        # 11. Heating Glass
        self.assertEqual(build_frame(0, 0xD4, 0x01), bytes.fromhex("00 FF D4 2B 01 FE"))
        self.assertEqual(build_frame(0, 0xD4, 0x00), bytes.fromhex("00 FF D4 2B 00 FF"))

        # 12. Lighting Control
        self.assertEqual(build_frame(0, 0xDD, 0xAA), bytes.fromhex("00 FF DD 22 AA 55"))
        self.assertEqual(build_frame(0, 0xDD, 0x55), bytes.fromhex("00 FF DD 22 55 AA"))

        # 13. Read Door Status
        self.assertEqual(build_frame(0, 0xDF, 0x55), bytes.fromhex("00 FF DF 20 55 AA"))

        # 14. Read All Parameters
        self.assertEqual(build_frame(0, 0xE5, 0x55), bytes.fromhex("00 FF E5 1A 55 AA"))

    def test_standard_response_parsing_and_overflow_checksum(self) -> None:
        # SDK Eg 2: 00 5D 00 AA 07 -> 0x00 + 0x5D + 0x00 + 0xAA = 0x107 -> overflow checksum 0x07
        resp = StandardResponse.parse(bytes.fromhex("00 5D 00 AA 07"))
        self.assertTrue(resp.is_normal)
        self.assertTrue(resp.product_dispensed_detected)
        self.assertEqual(resp.fault.motor_code, 0)
        self.assertEqual(resp.fault.drop_sensor_code, 0)

        # SDK Eg 3: 00 5C 40 00 9C -> Motor Open circuit (Y=4)
        resp_motor = StandardResponse.parse(bytes.fromhex("00 5C 40 00 9C"))
        self.assertFalse(resp_motor.is_normal)
        self.assertEqual(resp_motor.fault.motor_code, 4)

        # SDK Eg 4: 00 5C 02 00 5E -> Drop sensor fault (Z=2)
        resp_drop = StandardResponse.parse(bytes.fromhex("00 5C 02 00 5E"))
        self.assertFalse(resp_drop.is_normal)
        self.assertEqual(resp_drop.fault.drop_sensor_code, 2)

        # Bad checksum must raise
        with self.assertRaises(VendingProtocolError):
            StandardResponse.parse(bytes.fromhex("00 5D 00 AA 08"))

    def test_signed_temperature_conversion(self) -> None:
        self.assertEqual(to_int8(0xEB), -21)  # probe not connected
        self.assertEqual(to_int8(0x65), 101)  # probe short circuit
        self.assertEqual(to_int8(0xEC), -20)
        self.assertEqual(to_int8(0x06), 6)
        self.assertEqual(to_uint8(-10), 0xF6)
        self.assertEqual(to_int8(0xF6), -10)

    def test_18byte_all_parameters_parsing(self) -> None:
        payload = bytes([
            0x00, 0x5D, 0x01, 0x01, to_uint8(-5), 0x06, 0x08,
            0x02, 20, 120, 120, 1, 1, 0, 1, 1, 0,
        ])
        frame = payload + bytes([calc_checksum(payload)])
        parsed = AllParametersResponse.parse(frame)
        self.assertEqual(parsed.target_temp, -5)
        self.assertEqual(parsed.temp1, 6)
        self.assertEqual(parsed.temp2, 8)
        self.assertEqual(parsed.temp_mode, ReportedTempMode.REFRIGERATING)
        self.assertTrue(parsed.compressor_working)
        self.assertFalse(parsed.door_open)


class TestAll14CommandsEndToEnd(unittest.TestCase):
    def setUp(self) -> None:
        self.state = VirtualBoardState(board_id=0, temp1=-21, temp2=101, door_open=True)
        self.transport = RecordingTransport(self.state)
        self.board = VendingDriveBoard(board_id=0, transport=self.transport)

    def test_all_14_commands(self) -> None:
        # 1. Dispense
        r = self.board.dispense_product(1, use_drop_sensor=False)
        self.assertTrue(r.is_normal)
        self.assertFalse(r.product_dispensed_detected)
        self.assertEqual(self.transport.tx_frames[-1], bytes.fromhex("00 FF 01 FE 55 AA"))

        r_drop = self.board.dispense_product(2, use_drop_sensor=True, board_id=1)
        self.assertTrue(r_drop.product_dispensed_detected)
        self.assertEqual(self.transport.tx_frames[-1], bytes.fromhex("01 FE 02 FD AA 55"))

        # 2. Self Diagnose
        self.assertTrue(self.board.self_diagnose(detect_drop_sensor=True).is_normal)
        self.assertEqual(self.transport.tx_frames[-1], bytes.fromhex("00 FF 64 9B AA 55"))

        # 3. Slot Reset
        self.assertTrue(self.board.slot_reset().is_normal)
        self.assertEqual(self.transport.tx_frames[-1], bytes.fromhex("00 FF 65 9A 55 AA"))

        # 4. Set Slot Mode
        self.board.set_slot_belt(1)
        self.assertEqual(self.state.slot_modes[1], "belt")
        self.board.set_slot_spiral(2)
        self.assertEqual(self.state.slot_modes[2], "spiral")
        self.board.set_all_slots_belt()
        self.assertEqual(self.state.slot_modes[80], "belt")
        self.board.set_all_slots_spiral()
        self.assertEqual(self.state.slot_modes[80], "spiral")

        # 5. Combine / Split Slot
        self.board.set_slot_double(3)
        self.assertIn(3, self.state.double_slots)
        self.board.set_slot_single(3)
        self.assertNotIn(3, self.state.double_slots)
        self.board.set_slot_double(5)
        self.board.set_all_slots_single()
        self.assertEqual(len(self.state.double_slots), 0)

        # 6. Enquiry Slot
        self.state.faulty_slots[10] = 0x40
        self.assertTrue(self.board.enquiry_slot(1).is_normal)
        bad = self.board.enquiry_slot(10)
        self.assertFalse(bad.is_normal)
        self.assertEqual(bad.fault.motor_code, 4)

        # 7. Temperature Setting
        self.board.set_temperature_return(3)
        self.board.set_temperature_compensation(-2)
        self.assertEqual(self.state.temp_return_diff, 3)
        self.assertEqual(self.state.temp_compensation, -2)

        # 8. Temperature Control Sequence
        r1, r2, r3 = self.board.configure_temperature_control(
            enabled=True,
            mode=TempControlModeCommand.REFRIGERATING,
            target_temp=5,
        )
        self.assertTrue(all(x.is_normal for x in (r1, r2, r3)))
        self.assertEqual(self.state.target_temp, 5)
        self.assertEqual(self.state.temp_mode, ReportedTempMode.REFRIGERATING)

        # 9. Temperature Read
        t = self.board.read_temperature()
        self.assertEqual(t.temp1, -21)
        self.assertEqual(t.temp2, 101)

        # 10. Compressor Timers
        self.board.set_compressor_defrost_time(25)
        self.board.set_compressor_working_time(150)
        self.board.set_compressor_downtime(90)
        self.assertEqual(self.state.defrost_time_min, 25)
        self.assertEqual(self.state.working_time_min, 150)
        self.assertEqual(self.state.fan_downtime_min, 90)

        # 11. Heating Glass
        self.board.set_heating_glass(True)
        self.assertTrue(self.state.glass_heating_working)
        self.board.set_heating_glass(False)
        self.assertFalse(self.state.glass_heating_working)

        # 12. Light Control
        self.board.set_light(False)
        self.assertFalse(self.state.lighting_working)
        self.board.set_light(True)
        self.assertTrue(self.state.lighting_working)

        # 13. Door Status Read
        door = self.board.read_door_status()
        self.assertTrue(door.is_open)

        # 14. Read All Parameters
        all_p = self.board.read_all_parameters()
        self.assertEqual(all_p.defrost_time_min, 25)
        self.assertEqual(all_p.working_time_min, 150)
        self.assertEqual(all_p.fan_downtime_min, 90)
        self.assertTrue(all_p.lighting_working)
        self.assertTrue(all_p.door_open)

    def test_batch_slot_row_and_all_slots(self) -> None:
        # Row 1 = slot 1..10 with one faulty slot (slot 5)
        self.state.faulty_slots[5] = 0x40
        progress_slots: list[int] = []

        row_res = self.board.test_slot_row(
            row=1,
            slots_per_row=10,
            mode="enquiry",
            delay_s=0.0,
            on_progress=lambda item, idx, total: progress_slots.append(item.slot),
        )
        self.assertEqual(row_res.start_slot, 1)
        self.assertEqual(row_res.end_slot, 10)
        self.assertEqual(row_res.total, 10)
        self.assertEqual(progress_slots, list(range(1, 11)))
        self.assertEqual(row_res.failed_slots, [5])
        self.assertFalse(row_res.all_ok)

        # Row 2 = slot 11..20 using dispense mode
        row2_res = self.board.test_slot_row(
            row=2,
            slots_per_row=10,
            mode="dispense",
            use_drop_sensor=True,
            delay_s=0.0,
        )
        self.assertEqual(row2_res.start_slot, 11)
        self.assertEqual(row2_res.end_slot, 20)
        self.assertTrue(row2_res.all_ok)
        self.assertTrue(all(item.response and item.response.product_dispensed_detected for item in row2_res.items))

        # Test all 80 slots
        self.state.faulty_slots[77] = 0x02
        all_res = self.board.test_all_slots(mode="enquiry", delay_s=0.0)
        self.assertEqual(all_res.start_slot, 1)
        self.assertEqual(all_res.end_slot, 80)
        self.assertEqual(all_res.total, 80)
        self.assertEqual(all_res.failed_slots, [5, 77])
        self.assertEqual(len(all_res.passed_slots), 78)

        # Cancellation via stop_event
        stop = threading.Event()

        def stop_after_three(item, idx, total):
            if idx == 3:
                stop.set()

        cancel_res = self.board.test_all_slots(
            mode="enquiry",
            delay_s=0.0,
            on_progress=stop_after_three,
            stop_event=stop,
        )
        self.assertTrue(cancel_res.cancelled)
        self.assertEqual(cancel_res.total, 3)
        self.assertFalse(cancel_res.all_ok)


if __name__ == "__main__":
    unittest.main()
