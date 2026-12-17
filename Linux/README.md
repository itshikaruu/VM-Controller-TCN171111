# Vending Machine DriveBoard Controller (Python + PySerial)

Aplikasi Python lengkap berbasis `pyserial` untuk mengontrol Drive Board Vending Machine melalui RS232 (`9600 bps`, `8N1`) sesuai spesifikasi SDK (seluruh 14 grup instruksi).

## Struktur Proyek

- `vending_sdk.py` — Modul SDK inti (`VendingDriveBoard`, pembangun frame 6-byte, parser respons 5-byte & 18-byte, validasi checksum, kode error `0xYZ`, pembacaan suhu signed).
- `app_gui.py` — Aplikasi desktop Tkinter dengan visualisasi slot 1–80, panel kontrol suhu & kompresor, dashboard 18-byte Read All Parameters, raw hex sender, Serial Monitor TX/RX, dan Simulation Mode.
- `app_cli.py` — Antarmuka Command Line (CLI) untuk otomasi atau penggunaan via terminal.
- `simulator.py` — Simulator Drive Board internal untuk pengujian tanpa hardware fisik.
- `test_vending_sdk.py` — Unit test untuk memverifikasi seluruh frame SDK dan round-trip komunikasi.

## Instalasi

```bash
pip install -r requirements.txt
```

## Menjalankan Aplikasi GUI

```bash
python app_gui.py
```

- Pilih port serial (misal `COM3`), atur `Board ID` (default `0`), lalu klik **Connect**.
- Jika belum terhubung ke mesin fisik, centang **Simulation Mode (Tanpa Hardware)** lalu klik **Connect** untuk mencoba semua fitur secara virtual.

## Menjalankan via CLI

```bash
# Daftar port serial
python app_cli.py ports

# Contoh dengan simulator (--sim) atau port asli (--port COM3)
python app_cli.py --sim -v dispense 1
python app_cli.py --sim -v diagnose
python app_cli.py --sim -v slot-reset
python app_cli.py --sim -v slot-mode belt --slot 1
python app_cli.py --sim -v slot-combine double --slot 3
python app_cli.py --sim -v enquiry-slot 2
python app_cli.py --sim -v temp-control --enable on --mode refrigerating --target 5
python app_cli.py --sim -v temp-read
python app_cli.py --sim -v glass-heat on
python app_cli.py --sim -v light on
python app_cli.py --sim -v door-status
python app_cli.py --sim -v read-all

# Batch test 1 baris slot (mis. baris 1 = slot 1-10) dan semua slot (1-80)
python app_cli.py --sim test-row 1 --mode enquiry
python app_cli.py --sim test-row 1 --mode dispense
python app_cli.py --sim test-all --mode enquiry
```

## Menjalankan Unit Test

```bash
python -m unittest test_vending_sdk.py -v
```
