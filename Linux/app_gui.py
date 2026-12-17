"""
Vending Machine Drive Board GUI Controller (Tkinter + PySerial).

Menyediakan antarmuka grafis lengkap untuk seluruh 14 fitur SDK Drive Board:
1. Dispense Product (1-80 slot, dengan/tanpa drop sensor)
2. Self Diagnose (MOS + Drop sensor)
3. Slot Reset (semua slot)
4. Set Slot Mode (Belt / Spiral per slot atau semua)
5. Combine & Split Slot (Single / Double per slot atau semua)
6. Enquiry Slot (1-80)
7. Temperature Setting (Return Diff & Compensation)
8. Temperature Control (Enable/Disable, Mode Heating/Refrigerating, Target Temp + Sequence)
9. Temperature Read (Temp 1 & Temp 2 + deteksi probe)
10. Compressor Defrost, Working & Downtime
11. Heating Glass (ON/OFF)
12. Light Control (ON/OFF)
13. Door Status Read
14. Read All Parameters (18-byte dashboard)
Plus Raw Hex Command Sender & Live TX/RX Monitor & Simulation Mode.
"""

from __future__ import annotations

import threading
import time
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk
from typing import Any, Callable, Optional

import serial.tools.list_ports

from simulator import SimulatedDriveBoardTransport, VirtualBoardState
from vending_sdk import (
    AllParametersResponse,
    DoorStatusReading,
    ReportedTempMode,
    SlotBatchTestResult,
    SlotTestItem,
    StandardResponse,
    TempControlModeCommand,
    TemperatureReading,
    VendingDriveBoard,
    format_hex,
    interpret_temperature,
)


class VendingControllerApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Vending Machine DriveBoard Controller (RS232 SDK)")
        self.root.geometry("1160x830")
        self.root.minsize(1000, 720)

        self.board = VendingDriveBoard(on_traffic=self._on_serial_traffic)
        self.sim_transport: Optional[SimulatedDriveBoardTransport] = None
        self._busy = False
        self._batch_stop_event = threading.Event()
        self.slot_test_status: dict[int, bool] = {}

        self._build_variables()
        self._build_ui()
        self._refresh_ports()
        self._update_connection_ui()

    # -----------------------------------------------------------------------
    # Tkinter Variables
    # -----------------------------------------------------------------------
    def _build_variables(self) -> None:
        self.var_port = tk.StringVar()
        self.var_baud = tk.IntVar(value=9600)
        self.var_board_id = tk.IntVar(value=0)
        self.var_sim_mode = tk.BooleanVar(value=False)
        self.var_conn_status = tk.StringVar(value="Disconnected")

        # Slot & Dispense
        self.var_slot = tk.IntVar(value=1)
        self.var_drop_sensor = tk.BooleanVar(value=True)
        self.var_diag_drop = tk.BooleanVar(value=True)
        self.var_test_row = tk.IntVar(value=1)
        self.var_test_mode = tk.StringVar(value="enquiry")
        self.var_slot_result = tk.StringVar(value="Siap.")

        # Temperature Control & Settings
        self.var_temp_ctrl_enable = tk.BooleanVar(value=True)
        self.var_temp_mode = tk.StringVar(value="refrigerating")
        self.var_target_temp = tk.IntVar(value=5)
        self.var_temp_return = tk.IntVar(value=2)
        self.var_temp_comp = tk.IntVar(value=0)
        self.var_temp1_read = tk.StringVar(value="-")
        self.var_temp2_read = tk.StringVar(value="-")

        # Compressor Timers
        self.var_defrost_min = tk.IntVar(value=20)
        self.var_working_min = tk.IntVar(value=120)
        self.var_downtime_min = tk.IntVar(value=120)

        # Peripherals
        self.var_door_status = tk.StringVar(value="-")

        # Raw Command
        self.var_raw_d3 = tk.StringVar(value="0xE5")
        self.var_raw_d5 = tk.StringVar(value="0x55")
        self.var_raw_len = tk.IntVar(value=18)

        # 18-byte All Parameters labels
        self.param_vars: dict[str, tk.StringVar] = {
            k: tk.StringVar(value="-")
            for k in (
                "board_id",
                "fixed_flag",
                "temp_ctrl",
                "temp_mode",
                "target_temp",
                "temp1",
                "temp2",
                "return_diff",
                "defrost_time",
                "working_time",
                "downtime",
                "compressor",
                "fan",
                "heater_strip",
                "glass_heat",
                "lighting",
                "door",
            )
        }

    # -----------------------------------------------------------------------
    # UI Construction
    # -----------------------------------------------------------------------
    def _build_ui(self) -> None:
        main = ttk.Frame(self.root, padding=8)
        main.pack(fill=tk.BOTH, expand=True)

        self._build_connection_bar(main)

        paned = ttk.PanedWindow(main, orient=tk.VERTICAL)
        paned.pack(fill=tk.BOTH, expand=True, pady=(6, 0))

        top_frame = ttk.Frame(paned)
        bottom_frame = ttk.Frame(paned)
        paned.add(top_frame, weight=3)
        paned.add(bottom_frame, weight=1)

        notebook = ttk.Notebook(top_frame)
        notebook.pack(fill=tk.BOTH, expand=True)

        tab_slots = ttk.Frame(notebook, padding=8)
        tab_temp = ttk.Frame(notebook, padding=8)
        tab_periph = ttk.Frame(notebook, padding=8)
        tab_raw = ttk.Frame(notebook, padding=8)

        notebook.add(tab_slots, text="1. Slot & Dispense (1-80)")
        notebook.add(tab_temp, text="2. Suhu & Kompresor")
        notebook.add(tab_periph, text="3. Periferal & All Parameters")
        notebook.add(tab_raw, text="4. Raw Command")

        self._build_tab_slots(tab_slots)
        self._build_tab_temperature(tab_temp)
        self._build_tab_peripherals(tab_periph)
        self._build_tab_raw(tab_raw)
        self._build_log_panel(bottom_frame)

    def _build_connection_bar(self, parent: ttk.Frame) -> None:
        lf = ttk.LabelFrame(parent, text="Koneksi Serial RS232 (9600, 8N1)", padding=6)
        lf.pack(fill=tk.X)

        ttk.Label(lf, text="Port:").pack(side=tk.LEFT, padx=(0, 4))
        self.cmb_port = ttk.Combobox(lf, textvariable=self.var_port, width=22, state="readonly")
        self.cmb_port.pack(side=tk.LEFT, padx=(0, 4))

        ttk.Button(lf, text="Refresh", command=self._refresh_ports, width=8).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(lf, text="Baudrate:").pack(side=tk.LEFT, padx=(0, 4))
        ttk.Entry(lf, textvariable=self.var_baud, width=8).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(lf, text="Board ID (0-255):").pack(side=tk.LEFT, padx=(0, 4))
        ttk.Spinbox(lf, from_=0, to=255, textvariable=self.var_board_id, width=5).pack(side=tk.LEFT, padx=(0, 10))

        self.chk_sim = ttk.Checkbutton(
            lf,
            text="Simulation Mode (Tanpa Hardware)",
            variable=self.var_sim_mode,
        )
        self.chk_sim.pack(side=tk.LEFT, padx=(0, 10))

        self.btn_connect = ttk.Button(lf, text="Connect", command=self._toggle_connection, width=12)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 10))

        self.lbl_status = ttk.Label(lf, textvariable=self.var_conn_status, font=("Segoe UI", 9, "bold"))
        self.lbl_status.pack(side=tk.RIGHT, padx=6)

    def _build_tab_slots(self, parent: ttk.Frame) -> None:
        left = ttk.LabelFrame(parent, text="Pilih Slot (1 - 80)", padding=8)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        grid_frame = ttk.Frame(left)
        grid_frame.pack(fill=tk.BOTH, expand=True)

        self.slot_buttons: dict[int, tk.Button] = {}
        for idx in range(80):
            slot_num = idx + 1
            r, c = divmod(idx, 10)
            btn = tk.Button(
                grid_frame,
                text=f"{slot_num:02d}",
                width=4,
                relief=tk.RAISED,
                command=lambda s=slot_num: self._select_slot(s),
            )
            btn.grid(row=r, column=c, padx=2, pady=2, sticky="nsew")
            self.slot_buttons[slot_num] = btn
        self._default_btn_bg = self.slot_buttons[1].cget("bg")
        self._default_btn_fg = self.slot_buttons[1].cget("fg")
        for c in range(10):
            grid_frame.columnconfigure(c, weight=1)
        for r in range(8):
            grid_frame.rowconfigure(r, weight=1)

        self._highlight_selected_slot(1)

        right = ttk.Frame(parent, width=360)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        # Dispense & Enquiry
        grp_disp = ttk.LabelFrame(right, text="1 & 6. Dispense & Enquiry Slot", padding=8)
        grp_disp.pack(fill=tk.X, pady=(0, 6))

        row1 = ttk.Frame(grp_disp)
        row1.pack(fill=tk.X, pady=2)
        ttk.Label(row1, text="Slot Terpilih:").pack(side=tk.LEFT)
        spin_slot = ttk.Spinbox(
            row1,
            from_=1,
            to=80,
            textvariable=self.var_slot,
            width=6,
            command=lambda: self._highlight_selected_slot(self.var_slot.get()),
        )
        spin_slot.pack(side=tk.LEFT, padx=6)
        ttk.Checkbutton(row1, text="Pakai Drop Sensor (0xAA)", variable=self.var_drop_sensor).pack(side=tk.LEFT)

        row2 = ttk.Frame(grp_disp)
        row2.pack(fill=tk.X, pady=4)
        ttk.Button(row2, text="Dispense Product", command=self._cmd_dispense).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(row2, text="Enquiry Slot", command=self._cmd_enquiry_slot).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # Slot Mode (4)
        grp_mode = ttk.LabelFrame(right, text="4. Set Slot Mode (Belt / Spiral)", padding=8)
        grp_mode.pack(fill=tk.X, pady=(0, 6))

        r_m1 = ttk.Frame(grp_mode)
        r_m1.pack(fill=tk.X, pady=2)
        ttk.Button(r_m1, text="Slot Ini -> Belt (0x68)", command=self._cmd_slot_belt).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(r_m1, text="Slot Ini -> Spiral (0x74)", command=self._cmd_slot_spiral).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        r_m2 = ttk.Frame(grp_mode)
        r_m2.pack(fill=tk.X, pady=2)
        ttk.Button(r_m2, text="Semua -> Belt (0x76)", command=self._cmd_all_belt).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(r_m2, text="Semua -> Spiral (0x75)", command=self._cmd_all_spiral).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # Combine / Split (5)
        grp_comb = ttk.LabelFrame(right, text="5. Combine & Split Slot", padding=8)
        grp_comb.pack(fill=tk.X, pady=(0, 6))

        r_c1 = ttk.Frame(grp_comb)
        r_c1.pack(fill=tk.X, pady=2)
        ttk.Button(r_c1, text="Single / Split (0xC9)", command=self._cmd_slot_single).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(r_c1, text="Double / Combine (0xCA)", command=self._cmd_slot_double).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        ttk.Button(grp_comb, text="Semua Slot -> Single (0xCB)", command=self._cmd_all_single).pack(
            fill=tk.X, pady=(2, 0)
        )

        # Self Diagnose & Reset (2 & 3)
        grp_diag = ttk.LabelFrame(right, text="2 & 3. Self Diagnose & Slot Reset", padding=6)
        grp_diag.pack(fill=tk.X, pady=(0, 6))

        ttk.Checkbutton(grp_diag, text="Deteksi Drop Sensor saat Diagnose", variable=self.var_diag_drop).pack(
            anchor=tk.W
        )
        r_d1 = ttk.Frame(grp_diag)
        r_d1.pack(fill=tk.X, pady=3)
        ttk.Button(r_d1, text="Self Diagnose (0x64)", command=self._cmd_self_diagnose).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(r_d1, text="Slot Reset (0x65)", command=self._cmd_slot_reset).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # Batch Test (1 Baris / Semua Slot)
        grp_batch = ttk.LabelFrame(right, text="Batch Test Slot (1 Baris / Semua 1-80)", padding=6)
        grp_batch.pack(fill=tk.X, pady=(0, 6))

        r_bm = ttk.Frame(grp_batch)
        r_bm.pack(fill=tk.X, pady=2)
        ttk.Label(r_bm, text="Metode:").pack(side=tk.LEFT)
        ttk.Radiobutton(
            r_bm, text="Enquiry (Cek Sirkuit)", variable=self.var_test_mode, value="enquiry"
        ).pack(side=tk.LEFT, padx=(4, 6))
        ttk.Radiobutton(
            r_bm, text="Dispense (Putar)", variable=self.var_test_mode, value="dispense"
        ).pack(side=tk.LEFT)

        r_br = ttk.Frame(grp_batch)
        r_br.pack(fill=tk.X, pady=3)
        ttk.Label(r_br, text="Baris (10 slot):").pack(side=tk.LEFT)
        ttk.Spinbox(r_br, from_=1, to=8, textvariable=self.var_test_row, width=4).pack(side=tk.LEFT, padx=4)
        ttk.Button(r_br, text="Test 1 Baris", command=self._cmd_test_row).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 4)
        )
        ttk.Button(r_br, text="Test All (1-80)", command=self._cmd_test_all).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        r_bc = ttk.Frame(grp_batch)
        r_bc.pack(fill=tk.X, pady=(2, 0))
        ttk.Button(r_bc, text="Stop Test", command=self._cmd_stop_batch_test).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(r_bc, text="Reset Warna Grid", command=self._reset_slot_colors).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # Result Banner
        grp_res = ttk.LabelFrame(right, text="Hasil Terakhir", padding=6)
        grp_res.pack(fill=tk.BOTH, expand=True)
        ttk.Label(grp_res, textvariable=self.var_slot_result, wraplength=330, justify=tk.LEFT).pack(
            anchor=tk.NW, fill=tk.X
        )

    def _build_tab_temperature(self, parent: ttk.Frame) -> None:
        top_row = ttk.Frame(parent)
        top_row.pack(fill=tk.X, pady=(0, 8))

        # 8. Temperature Control
        grp_ctrl = ttk.LabelFrame(top_row, text="8. Temperature Control (Urutan 0xCC -> 0xCD -> 0xCE)", padding=10)
        grp_ctrl.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        ttk.Checkbutton(
            grp_ctrl,
            text="Aktifkan Kontrol Suhu (0xCC: 0x01=ON, 0x00=OFF)",
            variable=self.var_temp_ctrl_enable,
        ).grid(row=0, column=0, columnspan=3, sticky=tk.W, pady=3)

        ttk.Label(grp_ctrl, text="Mode (0xCD):").grid(row=1, column=0, sticky=tk.W, pady=3)
        ttk.Radiobutton(
            grp_ctrl, text="Refrigerating (0x01)", variable=self.var_temp_mode, value="refrigerating"
        ).grid(row=1, column=1, sticky=tk.W, padx=4)
        ttk.Radiobutton(
            grp_ctrl, text="Heating (0x00)", variable=self.var_temp_mode, value="heating"
        ).grid(row=1, column=2, sticky=tk.W, padx=4)

        ttk.Label(grp_ctrl, text="Target Suhu °C (0xCE, -10..100):").grid(row=2, column=0, sticky=tk.W, pady=3)
        ttk.Spinbox(grp_ctrl, from_=-10, to=100, textvariable=self.var_target_temp, width=8).grid(
            row=2, column=1, sticky=tk.W, padx=4
        )

        btn_row = ttk.Frame(grp_ctrl)
        btn_row.grid(row=3, column=0, columnspan=3, sticky=tk.EW, pady=(8, 4))
        ttk.Button(
            btn_row,
            text="Kirim Sequence Lengkap (0xCC -> 0xCD -> 0xCE)",
            command=self._cmd_temp_sequence,
        ).pack(fill=tk.X)

        ind_row = ttk.Frame(grp_ctrl)
        ind_row.grid(row=4, column=0, columnspan=3, sticky=tk.EW)
        ttk.Button(ind_row, text="Set ON/OFF (0xCC)", command=self._cmd_temp_enable).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3)
        )
        ttk.Button(ind_row, text="Set Mode (0xCD)", command=self._cmd_temp_mode).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3)
        )
        ttk.Button(ind_row, text="Set Target (0xCE)", command=self._cmd_temp_target).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # 7 & 9. Temperature Setting & Read
        grp_set = ttk.LabelFrame(top_row, text="7 & 9. Pengaturan & Pembacaan Suhu", padding=10)
        grp_set.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        ttk.Label(grp_set, text="Temperature Return °C (0xCF, 1..10):").grid(row=0, column=0, sticky=tk.W, pady=4)
        ttk.Spinbox(grp_set, from_=1, to=10, textvariable=self.var_temp_return, width=8).grid(
            row=0, column=1, padx=6
        )
        ttk.Button(grp_set, text="Set Return", command=self._cmd_temp_return).grid(row=0, column=2, sticky=tk.EW)

        ttk.Label(grp_set, text="Temp Compensation °C (0xD0, -20..20):").grid(row=1, column=0, sticky=tk.W, pady=4)
        ttk.Spinbox(grp_set, from_=-20, to=20, textvariable=self.var_temp_comp, width=8).grid(
            row=1, column=1, padx=6
        )
        ttk.Button(grp_set, text="Set Comp", command=self._cmd_temp_comp).grid(row=1, column=2, sticky=tk.EW)

        ttk.Separator(grp_set, orient=tk.HORIZONTAL).grid(row=2, column=0, columnspan=3, sticky=tk.EW, pady=10)

        ttk.Button(grp_set, text="Read Temperature (0xDC)", command=self._cmd_read_temp).grid(
            row=3, column=0, columnspan=3, sticky=tk.EW, pady=(0, 6)
        )
        ttk.Label(grp_set, text="Temp 1:").grid(row=4, column=0, sticky=tk.W)
        ttk.Label(grp_set, textvariable=self.var_temp1_read, font=("Segoe UI", 10, "bold")).grid(
            row=4, column=1, columnspan=2, sticky=tk.W
        )
        ttk.Label(grp_set, text="Temp 2 (Standby):").grid(row=5, column=0, sticky=tk.W)
        ttk.Label(grp_set, textvariable=self.var_temp2_read, font=("Segoe UI", 10, "bold")).grid(
            row=5, column=1, columnspan=2, sticky=tk.W
        )

        # 10. Compressor Timers
        grp_comp = ttk.LabelFrame(parent, text="10. Timer Kompresor & Kipas (Menit)", padding=10)
        grp_comp.pack(fill=tk.X)

        ttk.Label(grp_comp, text="Defrost Time (0xD1, 10..60 mnt):").grid(row=0, column=0, sticky=tk.W, padx=(0, 6))
        ttk.Spinbox(grp_comp, from_=1, to=255, textvariable=self.var_defrost_min, width=8).grid(row=0, column=1, padx=4)
        ttk.Button(grp_comp, text="Set Defrost Time", command=self._cmd_defrost_time).grid(
            row=0, column=2, padx=(4, 16)
        )

        ttk.Label(grp_comp, text="Working Time (0xD2, 30..240 mnt):").grid(row=0, column=3, sticky=tk.W, padx=(0, 6))
        ttk.Spinbox(grp_comp, from_=1, to=255, textvariable=self.var_working_min, width=8).grid(row=0, column=4, padx=4)
        ttk.Button(grp_comp, text="Set Working Time", command=self._cmd_working_time).grid(
            row=0, column=5, padx=(4, 16)
        )

        ttk.Label(grp_comp, text="Fan Downtime (0xD3, 60..180 mnt):").grid(row=1, column=0, sticky=tk.W, pady=(8, 0))
        ttk.Spinbox(grp_comp, from_=1, to=255, textvariable=self.var_downtime_min, width=8).grid(
            row=1, column=1, padx=4, pady=(8, 0)
        )
        ttk.Button(grp_comp, text="Set Downtime", command=self._cmd_downtime).grid(
            row=1, column=2, padx=(4, 16), pady=(8, 0)
        )

    def _build_tab_peripherals(self, parent: ttk.Frame) -> None:
        ctrl_row = ttk.Frame(parent)
        ctrl_row.pack(fill=tk.X, pady=(0, 8))

        # 11. Heating Glass
        grp_glass = ttk.LabelFrame(ctrl_row, text="11. Heating Glass (0xD4)", padding=8)
        grp_glass.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))
        ttk.Button(grp_glass, text="Glass Heat ON (0x01)", command=lambda: self._cmd_glass_heat(True)).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(grp_glass, text="Glass Heat OFF (0x00)", command=lambda: self._cmd_glass_heat(False)).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # 12. Light Control
        grp_light = ttk.LabelFrame(ctrl_row, text="12. Lighting Control (0xDD)", padding=8)
        grp_light.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))
        ttk.Button(grp_light, text="Lampu ON (0xAA)", command=lambda: self._cmd_light(True)).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(grp_light, text="Lampu OFF (0x55)", command=lambda: self._cmd_light(False)).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # 13. Door Status
        grp_door = ttk.LabelFrame(ctrl_row, text="13. Door Status (0xDF)", padding=8)
        grp_door.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        ttk.Button(grp_door, text="Baca Status Pintu", command=self._cmd_door_status).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Label(grp_door, textvariable=self.var_door_status, font=("Segoe UI", 10, "bold")).pack(side=tk.LEFT)

        # 14. Read All Parameters
        grp_all = ttk.LabelFrame(parent, text="14. Read All Parameters (0xE5 -> 18 Bytes)", padding=10)
        grp_all.pack(fill=tk.BOTH, expand=True)

        ttk.Button(grp_all, text="Refresh All Parameters (0xE5)", command=self._cmd_read_all).pack(
            anchor=tk.W, pady=(0, 8)
        )

        grid = ttk.Frame(grp_all)
        grid.pack(fill=tk.BOTH, expand=True)

        fields = [
            ("Board / Group ID (Byte 1):", "board_id"),
            ("Fixed Flag (Byte 2):", "fixed_flag"),
            ("Temp Control (Byte 3):", "temp_ctrl"),
            ("Temp Mode (Byte 4):", "temp_mode"),
            ("Target Temp (Byte 5):", "target_temp"),
            ("Temp 1 (Byte 6):", "temp1"),
            ("Temp 2 (Byte 7):", "temp2"),
            ("Return Diff (Byte 8):", "return_diff"),
            ("Defrost Time (Byte 9):", "defrost_time"),
            ("Working Time (Byte 10):", "working_time"),
            ("Fan Downtime (Byte 11):", "downtime"),
            ("Compressor Status (Byte 12):", "compressor"),
            ("Fan Status (Byte 13):", "fan"),
            ("Heater Strip Status (Byte 14):", "heater_strip"),
            ("Glass Heating Status (Byte 15):", "glass_heat"),
            ("Lighting Status (Byte 16):", "lighting"),
            ("Door Status (Byte 17):", "door"),
        ]
        for idx, (label, key) in enumerate(fields):
            r = idx % 6
            c = (idx // 6) * 2
            ttk.Label(grid, text=label).grid(row=r, column=c, sticky=tk.W, padx=(0, 6), pady=3)
            ttk.Label(
                grid,
                textvariable=self.param_vars[key],
                font=("Segoe UI", 9, "bold"),
                width=22,
            ).grid(row=r, column=c + 1, sticky=tk.W, padx=(0, 18), pady=3)

    def _build_tab_raw(self, parent: ttk.Frame) -> None:
        lf = ttk.LabelFrame(parent, text="Kirim Instruksi Raw (D3 & D5 dalam Hex/Desimal)", padding=10)
        lf.pack(fill=tk.X)

        ttk.Label(lf, text="D3 (Instruction, misal 0xE5):").grid(row=0, column=0, sticky=tk.W, pady=4)
        ttk.Entry(lf, textvariable=self.var_raw_d3, width=14).grid(row=0, column=1, padx=6)

        ttk.Label(lf, text="D5 (Parameter, misal 0x55):").grid(row=0, column=2, sticky=tk.W, padx=(12, 0))
        ttk.Entry(lf, textvariable=self.var_raw_d5, width=14).grid(row=0, column=3, padx=6)

        ttk.Label(lf, text="Panjang Respons (byte):").grid(row=0, column=4, sticky=tk.W, padx=(12, 0))
        ttk.Spinbox(lf, from_=5, to=64, textvariable=self.var_raw_len, width=6).grid(row=0, column=5, padx=6)

        ttk.Button(lf, text="Kirim Frame", command=self._cmd_raw).grid(row=0, column=6, padx=10)

        ttk.Label(
            parent,
            text="Catatan: D1 (Board ID), D2 (0xFF-D1), D4 (0xFF-D3), dan D6 (0xFF-D5) dihitung otomatis oleh SDK.",
        ).pack(anchor=tk.W, pady=8)

    def _build_log_panel(self, parent: ttk.Frame) -> None:
        lf = ttk.LabelFrame(parent, text="Serial Monitor & Activity Log", padding=6)
        lf.pack(fill=tk.BOTH, expand=True)

        toolbar = ttk.Frame(lf)
        toolbar.pack(fill=tk.X, pady=(0, 4))
        ttk.Button(toolbar, text="Clear Log", command=self._clear_log).pack(side=tk.RIGHT)

        self.txt_log = scrolledtext.ScrolledText(lf, height=9, font=("Consolas", 9), state=tk.DISABLED)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    # -----------------------------------------------------------------------
    # Connection & Slot Selection Helpers
    # -----------------------------------------------------------------------
    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cmb_port["values"] = ports
        if ports and self.var_port.get() not in ports:
            self.var_port.set(ports[0])
        elif not ports:
            self.var_port.set("")

    def _toggle_connection(self) -> None:
        if self.board.is_connected:
            self.board.disconnect()
            self.sim_transport = None
            self._append_log("INFO: Koneksi ditutup.")
            self._update_connection_ui()
            return

        try:
            self.board.board_id = int(self.var_board_id.get()) & 0xFF
            if self.var_sim_mode.get():
                sim_state = VirtualBoardState(board_id=self.board.board_id)
                self.sim_transport = SimulatedDriveBoardTransport(sim_state)
                self.board.attach_transport(self.sim_transport)
                self._append_log(f"INFO: Terhubung ke Simulator Drive Board #{self.board.board_id}.")
            else:
                port = self.var_port.get().strip()
                if not port:
                    messagebox.showwarning("Port Kosong", "Pilih COM port terlebih dahulu atau aktifkan Simulation Mode.")
                    return
                baud = int(self.var_baud.get())
                self.board.connect(port=port, baudrate=baud)
                self._append_log(f"INFO: Terhubung ke {port} @ {baud} bps (8N1), Board #{self.board.board_id}.")
        except Exception as exc:
            messagebox.showerror("Koneksi Gagal", str(exc))
            self._append_log(f"ERROR Koneksi: {exc}")
        finally:
            self._update_connection_ui()

    def _update_connection_ui(self) -> None:
        if self.board.is_connected:
            mode = "SIMULATOR" if self.var_sim_mode.get() else self.var_port.get()
            self.var_conn_status.set(f"Connected ({mode})")
            self.btn_connect.config(text="Disconnect")
        else:
            self.var_conn_status.set("Disconnected")
            self.btn_connect.config(text="Connect")

    def _select_slot(self, slot: int) -> None:
        self.var_slot.set(slot)
        self._highlight_selected_slot(slot)

    def _highlight_selected_slot(self, slot: int) -> None:
        for num, btn in self.slot_buttons.items():
            if num == slot:
                btn.configure(bg="#1f6feb", fg="white")
            elif num in self.slot_test_status:
                if self.slot_test_status[num]:
                    btn.configure(bg="#2da44e", fg="white")
                else:
                    btn.configure(bg="#cf222e", fg="white")
            else:
                btn.configure(bg=self._default_btn_bg, fg=self._default_btn_fg)

    def _reset_slot_colors(self) -> None:
        self.slot_test_status.clear()
        self._highlight_selected_slot(int(self.var_slot.get()))

    def _on_batch_progress(self, item: SlotTestItem, idx: int, total: int) -> None:
        self.slot_test_status[item.slot] = item.ok
        self._highlight_selected_slot(int(self.var_slot.get()))
        status_txt = "OK" if item.ok else f"FAIL ({item.error or f'0x{item.response.fault.raw:02X}' if item.response else 'Err'})"
        self.var_slot_result.set(f"Testing {idx}/{total} -> Slot {item.slot}: {status_txt}")

    # -----------------------------------------------------------------------
    # Logging & Background Worker
    # -----------------------------------------------------------------------
    def _on_serial_traffic(self, direction: str, data: bytes, note: str) -> None:
        ts = time.strftime("%H:%M:%S")
        hex_str = format_hex(data) if data else "<empty>"
        msg = f"[{ts}] {direction} ({note}): {hex_str}"
        self.root.after(0, self._append_log, msg)

    def _append_log(self, text: str) -> None:
        self.txt_log.configure(state=tk.NORMAL)
        self.txt_log.insert(tk.END, text + "\n")
        self.txt_log.see(tk.END)
        self.txt_log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.txt_log.configure(state=tk.NORMAL)
        self.txt_log.delete("1.0", tk.END)
        self.txt_log.configure(state=tk.DISABLED)

    def _run_async(self, fn: Callable[[], Any], on_success: Callable[[Any], None]) -> None:
        if not self.board.is_connected:
            messagebox.showwarning("Belum Terhubung", "Silakan klik Connect terlebih dahulu.")
            return
        if self._busy:
            messagebox.showinfo("Sedang Memproses", "Tunggu perintah sebelumnya selesai.")
            return

        self.board.board_id = int(self.var_board_id.get()) & 0xFF
        self._busy = True

        def worker() -> None:
            try:
                result = fn()
            except Exception as exc:
                self.root.after(0, self._on_worker_error, exc)
            else:
                self.root.after(0, self._on_worker_done, result, on_success)

        threading.Thread(target=worker, daemon=True).start()

    def _on_worker_error(self, exc: Exception) -> None:
        self._busy = False
        self._append_log(f"ERROR: {exc}")
        messagebox.showerror("Error Komunikasi", str(exc))

    def _on_worker_done(self, result: Any, on_success: Callable[[Any], None]) -> None:
        self._busy = False
        on_success(result)

    def _format_std_summary(self, label: str, resp: StandardResponse) -> str:
        status = "NORMAL (0x5D)" if resp.is_normal else "EXCEPTION (0x5C)"
        disp = "Produk terdeteksi jatuh (0xAA)" if resp.product_dispensed_detected else "Tidak ada deteksi jatuh (0x00)"
        return (
            f"{label}: {status}\n"
            f"Motor/MOS: {resp.fault.motor_message} (Y={resp.fault.motor_code})\n"
            f"Drop Sensor: {resp.fault.drop_sensor_message} (Z={resp.fault.drop_sensor_code})\n"
            f"Dispense Bit: {disp}"
        )

    # -----------------------------------------------------------------------
    # Command Handlers (All 14 SDK Instructions)
    # -----------------------------------------------------------------------
    def _cmd_dispense(self) -> None:
        slot = int(self.var_slot.get())
        use_drop = bool(self.var_drop_sensor.get())
        self._run_async(
            lambda: self.board.dispense_product(slot, use_drop_sensor=use_drop),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Dispense Slot {slot}", r)),
        )

    def _cmd_enquiry_slot(self) -> None:
        slot = int(self.var_slot.get())
        self._run_async(
            lambda: self.board.enquiry_slot(slot),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Enquiry Slot {slot}", r)),
        )

    def _cmd_slot_belt(self) -> None:
        slot = int(self.var_slot.get())
        self._run_async(
            lambda: self.board.set_slot_belt(slot),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Set Slot {slot} Belt", r)),
        )

    def _cmd_slot_spiral(self) -> None:
        slot = int(self.var_slot.get())
        self._run_async(
            lambda: self.board.set_slot_spiral(slot),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Set Slot {slot} Spiral", r)),
        )

    def _cmd_all_belt(self) -> None:
        self._run_async(
            lambda: self.board.set_all_slots_belt(),
            lambda r: self.var_slot_result.set(self._format_std_summary("Semua Slot Belt", r)),
        )

    def _cmd_all_spiral(self) -> None:
        self._run_async(
            lambda: self.board.set_all_slots_spiral(),
            lambda r: self.var_slot_result.set(self._format_std_summary("Semua Slot Spiral", r)),
        )

    def _cmd_slot_single(self) -> None:
        slot = int(self.var_slot.get())
        self._run_async(
            lambda: self.board.set_slot_single(slot),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Split Slot {slot} Single", r)),
        )

    def _cmd_slot_double(self) -> None:
        slot = int(self.var_slot.get())
        self._run_async(
            lambda: self.board.set_slot_double(slot),
            lambda r: self.var_slot_result.set(self._format_std_summary(f"Combine Slot {slot} Double", r)),
        )

    def _cmd_all_single(self) -> None:
        self._run_async(
            lambda: self.board.set_all_slots_single(),
            lambda r: self.var_slot_result.set(self._format_std_summary("Semua Slot Single", r)),
        )

    def _cmd_self_diagnose(self) -> None:
        detect_drop = bool(self.var_diag_drop.get())
        self._run_async(
            lambda: self.board.self_diagnose(detect_drop_sensor=detect_drop),
            lambda r: self.var_slot_result.set(self._format_std_summary("Self Diagnose", r)),
        )

    def _cmd_slot_reset(self) -> None:
        self.var_slot_result.set("Menjalankan Slot Reset (timeout hingga 60 detik)...")
        self._run_async(
            lambda: self.board.slot_reset(),
            lambda r: self.var_slot_result.set(self._format_std_summary("Slot Reset", r)),
        )

    def _format_batch_summary(self, title: str, res: SlotBatchTestResult) -> str:
        failed_str = ", ".join(str(s) for s in res.failed_slots) if res.failed_slots else "Tidak ada"
        state_txt = "DIBATALKAN" if res.cancelled else ("SEMUA OK" if res.all_ok else "ADA GAGAL")
        return (
            f"{title} ({res.mode}): {state_txt}\n"
            f"Slot {res.start_slot}-{res.end_slot} | Diuji: {res.total}\n"
            f"Lulus: {len(res.passed_slots)} | Gagal: {len(res.failed_slots)} ({failed_str})"
        )

    def _cmd_test_row(self) -> None:
        row = int(self.var_test_row.get())
        mode = self.var_test_mode.get()
        use_drop = bool(self.var_drop_sensor.get())
        self._batch_stop_event.clear()
        self._reset_slot_colors()

        def on_prog(item: SlotTestItem, idx: int, total: int) -> None:
            self.root.after(0, self._on_batch_progress, item, idx, total)

        def on_done(res: SlotBatchTestResult) -> None:
            summary = self._format_batch_summary(f"Test Baris {row}", res)
            self.var_slot_result.set(summary)
            self._append_log("BATCH: " + summary.replace("\n", " | "))

        self._run_async(
            lambda: self.board.test_slot_row(
                row=row,
                slots_per_row=10,
                mode=mode,
                use_drop_sensor=use_drop,
                on_progress=on_prog,
                stop_event=self._batch_stop_event,
            ),
            on_done,
        )

    def _cmd_test_all(self) -> None:
        mode = self.var_test_mode.get()
        use_drop = bool(self.var_drop_sensor.get())
        self._batch_stop_event.clear()
        self._reset_slot_colors()

        def on_prog(item: SlotTestItem, idx: int, total: int) -> None:
            self.root.after(0, self._on_batch_progress, item, idx, total)

        def on_done(res: SlotBatchTestResult) -> None:
            summary = self._format_batch_summary("Test Semua Slot", res)
            self.var_slot_result.set(summary)
            self._append_log("BATCH: " + summary.replace("\n", " | "))

        self._run_async(
            lambda: self.board.test_all_slots(
                mode=mode,
                use_drop_sensor=use_drop,
                on_progress=on_prog,
                stop_event=self._batch_stop_event,
            ),
            on_done,
        )

    def _cmd_stop_batch_test(self) -> None:
        self._batch_stop_event.set()
        self._append_log("INFO: Menghentikan batch test...")

    def _get_selected_temp_mode(self) -> TempControlModeCommand:
        if self.var_temp_mode.get() == "heating":
            return TempControlModeCommand.HEATING
        return TempControlModeCommand.REFRIGERATING

    def _cmd_temp_enable(self) -> None:
        en = bool(self.var_temp_ctrl_enable.get())
        self._run_async(
            lambda: self.board.set_temperature_control_enabled(en),
            lambda r: self._append_log(f"STATUS: Temp Control ON/OFF -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_temp_mode(self) -> None:
        mode = self._get_selected_temp_mode()
        self._run_async(
            lambda: self.board.set_temperature_mode(mode),
            lambda r: self._append_log(f"STATUS: Set Mode -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_temp_target(self) -> None:
        target = int(self.var_target_temp.get())
        self._run_async(
            lambda: self.board.set_target_temperature(target),
            lambda r: self._append_log(f"STATUS: Target Temp {target}°C -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_temp_sequence(self) -> None:
        en = bool(self.var_temp_ctrl_enable.get())
        mode = self._get_selected_temp_mode()
        target = int(self.var_target_temp.get())
        self._run_async(
            lambda: self.board.configure_temperature_control(en, mode, target),
            lambda res: self._append_log(
                "STATUS: Sequence Kontrol Suhu -> "
                + ("Sukses semua (3/3)" if all(x.is_normal for x in res) else "Ada perintah gagal")
            ),
        )

    def _cmd_temp_return(self) -> None:
        val = int(self.var_temp_return.get())
        self._run_async(
            lambda: self.board.set_temperature_return(val),
            lambda r: self._append_log(f"STATUS: Temp Return {val}°C -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_temp_comp(self) -> None:
        val = int(self.var_temp_comp.get())
        self._run_async(
            lambda: self.board.set_temperature_compensation(val),
            lambda r: self._append_log(f"STATUS: Temp Compensation {val}°C -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_read_temp(self) -> None:
        def on_ok(reading: TemperatureReading) -> None:
            self.var_temp1_read.set(reading.temp1_text)
            self.var_temp2_read.set(reading.temp2_text)
            self._append_log(f"SUHU: Temp1={reading.temp1_text}, Temp2={reading.temp2_text}")

        self._run_async(lambda: self.board.read_temperature(), on_ok)

    def _cmd_defrost_time(self) -> None:
        m = int(self.var_defrost_min.get())
        self._run_async(
            lambda: self.board.set_compressor_defrost_time(m),
            lambda r: self._append_log(f"STATUS: Defrost {m} mnt -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_working_time(self) -> None:
        m = int(self.var_working_min.get())
        self._run_async(
            lambda: self.board.set_compressor_working_time(m),
            lambda r: self._append_log(f"STATUS: Working Time {m} mnt -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_downtime(self) -> None:
        m = int(self.var_downtime_min.get())
        self._run_async(
            lambda: self.board.set_compressor_downtime(m),
            lambda r: self._append_log(f"STATUS: Downtime {m} mnt -> {'Sukses' if r.is_normal else 'Gagal'}"),
        )

    def _cmd_glass_heat(self, enable: bool) -> None:
        self._run_async(
            lambda: self.board.set_heating_glass(enable),
            lambda r: self._append_log(
                f"STATUS: Heating Glass {'ON' if enable else 'OFF'} -> {'Sukses' if r.is_normal else 'Gagal'}"
            ),
        )

    def _cmd_light(self, enable: bool) -> None:
        self._run_async(
            lambda: self.board.set_light(enable),
            lambda r: self._append_log(
                f"STATUS: Light {'ON' if enable else 'OFF'} -> {'Sukses' if r.is_normal else 'Gagal'}"
            ),
        )

    def _cmd_door_status(self) -> None:
        def on_ok(res: DoorStatusReading) -> None:
            self.var_door_status.set(res.status_text)
            self._append_log(f"PINTU: {res.status_text}")

        self._run_async(lambda: self.board.read_door_status(), on_ok)

    def _cmd_read_all(self) -> None:
        mode_map = {
            ReportedTempMode.NONE: "None (0)",
            ReportedTempMode.REFRIGERATING: "Refrigerating (1)",
            ReportedTempMode.HEATING: "Heating (2)",
        }

        def on_ok(p: AllParametersResponse) -> None:
            self.param_vars["board_id"].set(str(p.board_id))
            self.param_vars["fixed_flag"].set(f"0x{p.fixed_flag:02X}")
            self.param_vars["temp_ctrl"].set("Aktif (1)" if p.temp_control_enabled else "Nonaktif (0)")
            self.param_vars["temp_mode"].set(mode_map.get(p.temp_mode, str(p.temp_mode)))
            self.param_vars["target_temp"].set(f"{p.target_temp} °C")
            self.param_vars["temp1"].set(interpret_temperature(p.temp1))
            self.param_vars["temp2"].set(interpret_temperature(p.temp2))
            self.param_vars["return_diff"].set(f"{p.temp_return_diff} °C")
            self.param_vars["defrost_time"].set(f"{p.defrost_time_min} menit")
            self.param_vars["working_time"].set(f"{p.working_time_min} menit")
            self.param_vars["downtime"].set(f"{p.fan_downtime_min} menit")
            self.param_vars["compressor"].set("Working (1)" if p.compressor_working else "Stop (0)")
            self.param_vars["fan"].set("Working (1)" if p.fan_working else "Stop (0)")
            self.param_vars["heater_strip"].set("Working (1)" if p.heater_strip_working else "Stop (0)")
            self.param_vars["glass_heat"].set("Working (1)" if p.glass_heating_working else "Stop (0)")
            self.param_vars["lighting"].set("Working (1)" if p.lighting_working else "Stop (0)")
            self.param_vars["door"].set("Open (1)" if p.door_open else "Close (0)")
            self._append_log("INFO: Read All Parameters berhasil diperbarui.")

        self._run_async(lambda: self.board.read_all_parameters(), on_ok)

    def _cmd_raw(self) -> None:
        try:
            d3 = int(self.var_raw_d3.get().strip(), 0)
            d5 = int(self.var_raw_d5.get().strip(), 0)
            exp_len = int(self.var_raw_len.get())
        except ValueError as exc:
            messagebox.showerror("Input Tidak Valid", f"Format angka D3/D5 salah: {exc}")
            return

        self._run_async(
            lambda: self.board.send_raw_instruction(d3, d5, expected_len=exp_len),
            lambda raw: self._append_log(f"RAW RX ({len(raw)}B): {format_hex(raw)}"),
        )


def main() -> None:
    root = tk.Tk()
    VendingControllerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
