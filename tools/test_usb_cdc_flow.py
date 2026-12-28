"""Automated end-to-end Wireless USB CDC-ACM data-flow & DTR/RTS/baud test."""

import os
import re
import subprocess
import sys
import threading
import time

import serial


def find_cdc_port(vid_pid="VID_303A&PID_8301", timeout_s=15.0):
    deadline = time.time() + timeout_s
    ps = (
        f"Get-CimInstance Win32_PnPEntity | "
        f"Where-Object {{ $_.DeviceID -match '{vid_pid}' -and $_.Status -eq 'OK' }} | "
        f"Select-Object -ExpandProperty Name"
    )
    while time.time() < deadline:
        res = subprocess.run(
            ["powershell", "-NoProfile", "-Command", ps],
            capture_output=True,
            text=True,
        )
        m = re.search(r"(COM\d+)", res.stdout)
        if m:
            return m.group(1)
        time.sleep(0.5)
    return None


class LogCollector:
    def __init__(self, ser):
        self.ser = ser
        self.lines = []
        self._stop = False
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _run(self):
        buf = b""
        while not self._stop:
            try:
                chunk = self.ser.read(1024)
            except Exception:
                break
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    txt = line.decode("utf-8", errors="replace").strip()
                    if txt:
                        self.lines.append(txt)

    def clear(self):
        self.lines.clear()

    def stop(self):
        self._stop = True
        self._t.join(timeout=1.0)


def exact_echo_test(cdc, name, payload, timeout_s=10.0):
    cdc.reset_input_buffer()
    t0 = time.perf_counter()
    sent = cdc.write(payload)
    cdc.flush()
    got = bytearray()
    deadline = time.time() + timeout_s
    while len(got) < len(payload) and time.time() < deadline:
        chunk = cdc.read(min(4096, len(payload) - len(got)))
        if chunk:
            got.extend(chunk)
    dt = time.perf_counter() - t0
    ok = (bytes(got) == payload) and (sent == len(payload))
    rate = (len(payload) / 1024.0) / dt if dt > 0 else 0.0
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: len={len(payload)} got={len(got)} "
          f"time={dt:.3f}s rtt_rate={rate:.2f} KiB/s")
    if not ok:
        for i in range(min(len(got), len(payload))):
            if got[i] != payload[i]:
                print(f"     first diff @{i}: got=0x{got[i]:02X} exp=0x{payload[i]:02X}")
                break
    return ok


def open_console(port):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def main():
    rx_port = "COM5"
    tx_port = "COM6"
    all_ok = True

    print(f"=== 1. Switching TX ({tx_port}) to USB ISP mode ===")
    tx_ser = open_console(tx_port)
    tx_ser.write(b"\r\nMODE ISP\r\n")
    tx_ser.flush()
    time.sleep(0.6)
    tx_ser.close()

    cdc_port = find_cdc_port("VID_303A&PID_8301", timeout_s=15.0)
    if not cdc_port:
        print("FAIL: Windows did not enumerate VID_303A&PID_8301 COM port!")
        sys.exit(2)
    print(f"  Enumerated wireless CDC port: {cdc_port}")

    print(f"=== 2. Enabling software LOOPBACK on RX ({rx_port}) ===")
    rx_ser = open_console(rx_port)
    rx_ser.timeout = 0.1
    rx_log = LogCollector(rx_ser)
    rx_ser.write(b"\r\nLOOPBACK ON\r\n")
    rx_ser.flush()
    time.sleep(0.5)

    try:
        cdc = serial.Serial()
        cdc.port = cdc_port
        cdc.baudrate = 115200
        cdc.timeout = 0.2
        cdc.dtr = False
        cdc.rts = False
        cdc.open()
        time.sleep(0.4)

        print("=== 3. DTR / RTS Atomic State Test (RTS before DTR per Windows usbser.sys) ===")
        rx_log.clear()
        # Port opened with (0, 0), so deduped firmware emits the 4 state transitions below
        seq = [(False, True), (True, False), (True, True), (False, False)]
        for dtr, rts in seq:
            # Windows usbser.sys latches RTS and flushes SET_CONTROL_LINE_STATE on DTR update
            cdc.rts = rts
            time.sleep(0.03)
            cdc.dtr = dtr
            time.sleep(0.25)
        time.sleep(0.3)
        ls_events = []
        for ln in rx_log.lines:
            m = re.search(r"\[CDC_RX_CTRL\] LINE_STATE dtr=(\d) rts=(\d)", ln)
            if m:
                ls_events.append((int(m.group(1)), int(m.group(2))))
        print(f"  Observed RX LINE_STATE events: {ls_events}")
        expected = [(0, 1), (1, 0), (1, 1), (0, 0)]
        dtr_rts_ok = (ls_events == expected)
        print(f"  [{'PASS' if dtr_rts_ok else 'FAIL'}] Exact atomic DTR/RTS sequence matched: {expected}")
        all_ok &= dtr_rts_ok

        print("=== 4. Baud Rate / Line Coding Barrier Test ===")
        bauds = [115200, 460800, 921600, 1500000, 115200]
        seen_bauds = []
        rx_log.clear()
        for b in bauds:
            cdc.baudrate = b
            time.sleep(0.2)
            tag = f"BAUD_{b}_OK\n".encode()
            ok = exact_echo_test(cdc, f"baud={b}", tag, timeout_s=4.0)
            all_ok &= ok
        time.sleep(0.3)
        for ln in rx_log.lines:
            m = re.search(r"\[CDC_RX_CTRL\] LINE_CODING baud=(\d+)", ln)
            if m:
                seen_bauds.append(int(m.group(1)))
        print(f"  Observed RX LINE_CODING bauds: {seen_bauds}")
        baud_ok = all(b in seen_bauds for b in [460800, 921600, 1500000, 115200])
        print(f"  [{'PASS' if baud_ok else 'FAIL'}] All baud changes received on RX")
        all_ok &= baud_ok

        print("=== 5. Serial Data Integrity & Throughput Test ===")
        all_ok &= exact_echo_test(cdc, "1B ping-pong", b"Z", timeout_s=4.0)
        all_ok &= exact_echo_test(cdc, "ASCII string", b"ESP32S3-WirelessProbe-CDC-Test-1234567890\r\n", timeout_s=4.0)
        all_ok &= exact_echo_test(cdc, "Binary 0x00..0xFF (256B)", bytes(range(256)), timeout_s=4.0)
        all_ok &= exact_echo_test(cdc, "Exact FS MPS (64B ZLP)", os.urandom(64), timeout_s=4.0)
        all_ok &= exact_echo_test(cdc, "Exact ESP-NOW chunk (1024B)", os.urandom(1024), timeout_s=6.0)
        all_ok &= exact_echo_test(cdc, "Continuous stream (16 KiB)", os.urandom(16384), timeout_s=20.0)

        cdc.close()
    finally:
        rx_ser.write(b"\r\nLOOPBACK OFF\r\nSTATUS\r\n")
        rx_ser.flush()
        time.sleep(0.4)
        for ln in rx_log.lines:
            if "[CMD]" in ln:
                print(f"  RX {ln}")
        rx_log.stop()
        rx_ser.close()

    print(f"=== 6. Restoring TX ({tx_port}) back to DAP/JTAG mode ===")
    tx_ser = open_console(tx_port)
    tx_ser.write(b"\r\nMODE DAP\r\n")
    tx_ser.flush()
    time.sleep(0.6)
    tx_ser.close()
    # Check PnP directly (DAP is WinUSB, not COM)
    ps_dap = "Get-CimInstance Win32_PnPEntity | Where-Object { $_.DeviceID -match 'VID_0D28&PID_0204' -and $_.Status -eq 'OK' } | Select-Object -ExpandProperty DeviceID"
    for _ in range(20):
        res = subprocess.run(["powershell", "-NoProfile", "-Command", ps_dap], capture_output=True, text=True)
        if "VID_0D28&PID_0204" in res.stdout:
            print(f"  Restored DAP WinUSB: {res.stdout.strip()}")
            break
        time.sleep(0.5)

    print(f"\nOVERALL RESULT: {'ALL TESTS PASSED' if all_ok else 'FAILED'}")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
