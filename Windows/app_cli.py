"""
Command-Line Interface (CLI) for Vending Machine Drive Board SDK.

Mendukung seluruh 14 fitur SDK melalui argumen CLI maupun mode simulasi (--sim).
"""

from __future__ import annotations

import argparse
import sys

import serial.tools.list_ports

from simulator import SimulatedDriveBoardTransport, VirtualBoardState
from vending_sdk import (
    SlotBatchTestResult,
    SlotTestItem,
    StandardResponse,
    TempControlModeCommand,
    VendingDriveBoard,
    format_hex,
    interpret_temperature,
)


def _print_traffic(direction: str, data: bytes, note: str) -> None:
    print(f"[{direction}] {note}: {format_hex(data) if data else '<empty>'}")


def _print_standard(resp: StandardResponse) -> None:
    status = "NORMAL (0x5D)" if resp.is_normal else "EXCEPTION (0x5C)"
    print(f"Status        : {status}")
    print(f"Board ID      : {resp.board_id}")
    print(f"Motor / MOS   : {resp.fault.motor_message} (Y={resp.fault.motor_code})")
    print(f"Drop Sensor   : {resp.fault.drop_sensor_message} (Z={resp.fault.drop_sensor_code})")
    print(f"Dispense Bit  : 0x{resp.dispense_zone_bit:02X} "
          f"({'Produk terdeteksi' if resp.product_dispensed_detected else 'Tidak terdeteksi'})")


def _print_batch_progress(item: SlotTestItem, idx: int, total: int) -> None:
    detail = "OK" if item.ok else (item.error or f"FAULT 0x{item.response.fault.raw:02X}" if item.response else "FAIL")
    print(f"  [{idx}/{total}] Slot {item.slot:02d}: {detail}")


def _print_batch_summary(res: SlotBatchTestResult) -> None:
    print(f"Ringkasan Test ({res.mode}, Slot {res.start_slot}-{res.end_slot}):")
    print(f"  Total Diuji : {res.total}")
    print(f"  Lulus       : {len(res.passed_slots)}")
    print(f"  Gagal       : {len(res.failed_slots)} {res.failed_slots if res.failed_slots else ''}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Vending Machine DriveBoard CLI Controller (RS232 + PySerial)"
    )
    parser.add_argument("--port", help="Port serial RS232 (mis. COM3 atau /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=9600, help="Baudrate (default: 9600)")
    parser.add_argument("--board-id", type=int, default=0, help="Drive Board ID 0..255 (default: 0)")
    parser.add_argument("--sim", action="store_true", help="Gunakan simulator internal tanpa hardware")
    parser.add_argument("-v", "--verbose", action="store_true", help="Tampilkan traffic TX/RX hex")

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", help="Tampilkan daftar port serial tersedia")

    # 1. Dispense
    p_disp = sub.add_parser("dispense", help="1. Dispense produk pada slot 1..80")
    p_disp.add_argument("slot", type=int, help="Nomor slot (1..80)")
    p_disp.add_argument("--no-sensor", action="store_true", help="Tanpa drop sensor (0x55)")

    # 2. Self diagnose
    p_diag = sub.add_parser("diagnose", help="2. Self diagnose MOS & drop sensor")
    p_diag.add_argument("--no-sensor", action="store_true", help="Jangan deteksi drop sensor (0x55)")

    # 3. Slot reset
    sub.add_parser("slot-reset", help="3. Reset seluruh slot (timeout 60 detik)")

    # 4. Set slot mode
    p_mode = sub.add_parser("slot-mode", help="4. Set mode slot (belt / spiral)")
    p_mode.add_argument("mode", choices=["belt", "spiral"], help="Mode slot")
    p_mode.add_argument("--slot", type=int, help="Nomor slot (1..80). Kosongkan untuk semua slot")

    # 5. Combine / split slot
    p_comb = sub.add_parser("slot-combine", help="5. Combine/Split slot (single / double)")
    p_comb.add_argument("layout", choices=["single", "double"], help="Layout slot")
    p_comb.add_argument("--slot", type=int, help="Nomor slot (1..80). Kosongkan untuk semua single")

    # 6. Enquiry slot
    p_enq = sub.add_parser("enquiry-slot", help="6. Cek status slot 1..80")
    p_enq.add_argument("slot", type=int, help="Nomor slot (1..80)")

    # 7. Temperature setting
    p_tret = sub.add_parser("temp-return", help="7A. Set temperature return (1..10 °C)")
    p_tret.add_argument("value", type=int)
    p_tcomp = sub.add_parser("temp-comp", help="7B. Set temperature compensation (-20..20 °C)")
    p_tcomp.add_argument("value", type=int)

    # 8. Temperature control
    p_tctrl = sub.add_parser("temp-control", help="8. Atur kontrol suhu (sequence 0xCC -> 0xCD -> 0xCE)")
    p_tctrl.add_argument("--enable", choices=["on", "off"], required=True)
    p_tctrl.add_argument("--mode", choices=["heating", "refrigerating"], required=True)
    p_tctrl.add_argument("--target", type=int, required=True, help="Target suhu (-10..100 °C)")

    # 9. Temperature read
    sub.add_parser("temp-read", help="9. Baca suhu Temp 1 & Temp 2")

    # 10. Compressor timers
    p_def = sub.add_parser("defrost-time", help="10A. Set compressor defrost time (menit)")
    p_def.add_argument("minutes", type=int)
    p_wrk = sub.add_parser("working-time", help="10B. Set compressor working time (menit)")
    p_wrk.add_argument("minutes", type=int)
    p_dwn = sub.add_parser("downtime", help="10C. Set fan/compressor downtime (menit)")
    p_dwn.add_argument("minutes", type=int)

    # 11. Glass heat
    p_gls = sub.add_parser("glass-heat", help="11. Kontrol heating glass")
    p_gls.add_argument("state", choices=["on", "off"])

    # 12. Light control
    p_lgt = sub.add_parser("light", help="12. Kontrol lampu")
    p_lgt.add_argument("state", choices=["on", "off"])

    # 13. Door status
    sub.add_parser("door-status", help="13. Baca status pintu")

    # 14. Read all parameters
    sub.add_parser("read-all", help="14. Baca seluruh 18 byte parameter & status")

    # Batch slot tests
    p_trow = sub.add_parser("test-row", help="Test 1 baris slot (default 10 slot/baris, mis. baris 1 = 1-10)")
    p_trow.add_argument("row", type=int, help="Nomor baris (1..8)")
    p_trow.add_argument("--slots-per-row", type=int, default=10, help="Jumlah slot per baris (default: 10)")
    p_trow.add_argument("--mode", choices=["enquiry", "dispense"], default="enquiry")
    p_trow.add_argument("--no-sensor", action="store_true", help="Tanpa drop sensor untuk mode dispense")
    p_trow.add_argument("--delay", type=float, default=0.05, help="Jeda antar slot dalam detik")

    p_tall = sub.add_parser("test-all", help="Test semua slot (atau rentang start..end)")
    p_tall.add_argument("--start", type=int, default=1, help="Slot awal (default: 1)")
    p_tall.add_argument("--end", type=int, default=80, help="Slot akhir (default: 80)")
    p_tall.add_argument("--mode", choices=["enquiry", "dispense"], default="enquiry")
    p_tall.add_argument("--no-sensor", action="store_true", help="Tanpa drop sensor untuk mode dispense")
    p_tall.add_argument("--delay", type=float, default=0.05, help="Jeda antar slot dalam detik")

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "ports":
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("Tidak ada port serial yang terdeteksi.")
        else:
            for p in ports:
                print(f"{p.device} - {p.description}")
        return 0

    board = VendingDriveBoard(
        port=args.port,
        board_id=args.board_id,
        baudrate=args.baud,
        on_traffic=_print_traffic if args.verbose else None,
    )

    if args.sim:
        board.attach_transport(SimulatedDriveBoardTransport(VirtualBoardState(board_id=args.board_id)))
    else:
        if not args.port:
            parser.error("Harap sertakan --port COMx atau gunakan --sim untuk mode simulasi.")
        board.connect()

    try:
        cmd = args.command
        if cmd == "dispense":
            _print_standard(board.dispense_product(args.slot, use_drop_sensor=not args.no_sensor))
        elif cmd == "diagnose":
            _print_standard(board.self_diagnose(detect_drop_sensor=not args.no_sensor))
        elif cmd == "slot-reset":
            _print_standard(board.slot_reset())
        elif cmd == "slot-mode":
            if args.slot is not None:
                res = board.set_slot_belt(args.slot) if args.mode == "belt" else board.set_slot_spiral(args.slot)
            else:
                res = board.set_all_slots_belt() if args.mode == "belt" else board.set_all_slots_spiral()
            _print_standard(res)
        elif cmd == "slot-combine":
            if args.slot is not None:
                res = board.set_slot_single(args.slot) if args.layout == "single" else board.set_slot_double(args.slot)
            else:
                if args.layout == "double":
                    parser.error("--slot wajib diisi untuk mode double.")
                res = board.set_all_slots_single()
            _print_standard(res)
        elif cmd == "enquiry-slot":
            _print_standard(board.enquiry_slot(args.slot))
        elif cmd == "temp-return":
            _print_standard(board.set_temperature_return(args.value))
        elif cmd == "temp-comp":
            _print_standard(board.set_temperature_compensation(args.value))
        elif cmd == "temp-control":
            mode = TempControlModeCommand.HEATING if args.mode == "heating" else TempControlModeCommand.REFRIGERATING
            r1, r2, r3 = board.configure_temperature_control(
                enabled=(args.enable == "on"),
                mode=mode,
                target_temp=args.target,
            )
            print("Step 1 (Enable):"); _print_standard(r1)
            print("Step 2 (Mode)  :"); _print_standard(r2)
            print("Step 3 (Target):"); _print_standard(r3)
        elif cmd == "temp-read":
            t = board.read_temperature()
            print(f"Temp 1         : {t.temp1_text}")
            print(f"Temp 2 Standby : {t.temp2_text}")
        elif cmd == "defrost-time":
            _print_standard(board.set_compressor_defrost_time(args.minutes))
        elif cmd == "working-time":
            _print_standard(board.set_compressor_working_time(args.minutes))
        elif cmd == "downtime":
            _print_standard(board.set_compressor_downtime(args.minutes))
        elif cmd == "glass-heat":
            _print_standard(board.set_heating_glass(args.state == "on"))
        elif cmd == "light":
            _print_standard(board.set_light(args.state == "on"))
        elif cmd == "door-status":
            d = board.read_door_status()
            print(f"Status Pintu: {d.status_text}")
        elif cmd == "read-all":
            p = board.read_all_parameters()
            print(f"Board ID        : {p.board_id}")
            print(f"Temp Control    : {'ON' if p.temp_control_enabled else 'OFF'}")
            print(f"Temp Mode       : {p.temp_mode.name}")
            print(f"Target Temp     : {p.target_temp} °C")
            print(f"Temp 1          : {interpret_temperature(p.temp1)}")
            print(f"Temp 2          : {interpret_temperature(p.temp2)}")
            print(f"Return Diff     : {p.temp_return_diff} °C")
            print(f"Defrost Time    : {p.defrost_time_min} menit")
            print(f"Working Time    : {p.working_time_min} menit")
            print(f"Fan Downtime    : {p.fan_downtime_min} menit")
            print(f"Compressor      : {'Working' if p.compressor_working else 'Stop'}")
            print(f"Fan             : {'Working' if p.fan_working else 'Stop'}")
            print(f"Heater Strip    : {'Working' if p.heater_strip_working else 'Stop'}")
            print(f"Glass Heating   : {'Working' if p.glass_heating_working else 'Stop'}")
            print(f"Lighting        : {'Working' if p.lighting_working else 'Stop'}")
            print(f"Door Status     : {'Open' if p.door_open else 'Close'}")
        elif cmd == "test-row":
            res = board.test_slot_row(
                row=args.row,
                slots_per_row=args.slots_per_row,
                mode=args.mode,
                use_drop_sensor=not args.no_sensor,
                delay_s=args.delay,
                on_progress=_print_batch_progress,
            )
            _print_batch_summary(res)
            return 0 if res.all_ok else 1
        elif cmd == "test-all":
            res = board.test_slot_range(
                start_slot=args.start,
                end_slot=args.end,
                mode=args.mode,
                use_drop_sensor=not args.no_sensor,
                delay_s=args.delay,
                on_progress=_print_batch_progress,
            )
            _print_batch_summary(res)
            return 0 if res.all_ok else 1
    finally:
        board.disconnect()

    return 0


if __name__ == "__main__":
    sys.exit(main())
