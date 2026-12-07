#!/usr/bin/env python3
"""
AL.Robot 6-axis F/T sensor (FTR series, RS485) reader for Windows/Linux.

Protocol reconstructed from AL-View (FT6STANDARD251124) by static analysis.
NOT yet verified on real hardware -- run `--info` and `--raw` first.

Wire:   1,000,000 bps, 8N1, request/response (PC polls; sensor never streams)
Frame:  55 | dst | src | len | payload(len) | CRC16 hi | CRC16 lo | AA
        request : dst = sensor ID (default 0x10), src = 0x01, len = 9
                  payload = cmd, p0..p3, 4-char ASCII tag
        CRC16   : over bytes [1 .. end of payload], init 0,
                  per byte: crc ^= b; 8x { crc = (crc>>1) ^ 0x1021 if crc&1 else crc>>1 }
                  (right-shift with 0x1021 -- not a standard CRC variant)
F/T response (34 bytes, cmd 0x0D):
        [4]=0x0D, [5]=status (bit4 = sensor fail, low nibble = rolling index),
        [6]=temperature, [7..30] = Fx Fy Fz Tx Ty Tz as float32 little-endian (N, N·m),
        [31..32]=CRC (big-endian), [33]=0xAA

Usage (Windows: `python`, port like COM6 / Linux: `python3`, port like /dev/ttyUSB0):
    python alrobot_ft.py --list                    # show serial ports
    python alrobot_ft.py --raw                     # auto-pick port if only one; hex dump of one F/T reply
    python alrobot_ft.py --port COM6 --info
    python alrobot_ft.py --port COM6 --scan
    python alrobot_ft.py --port COM6 --rate 500    # stream with software bias
    python alrobot_ft.py --selftest                # offline frame/CRC check
Close AL-View first: only one program can open the port.
Linux: the user needs to be in the 'dialout' group, and FTDI adapters need latency_timer = 1
(done automatically if allowed, otherwise a hint is printed; see setup_ubuntu.sh).
"""
import argparse
import struct
import sys
import time

HDR, TAIL = 0x55, 0xAA
SRC_PC = 0x01
DEFAULT_ID = 0x10

# cmd: (ascii tag, expected reply length)  -- from AL-View
CMDS = {
    "model":   (0x01, b"RDMN", None),  # Read Model Name (reply length unknown)
    "serial":  (0x05, b"RDSN", None),  # Read Serial Number (reply length unknown)
    "fw":      (0x09, b"RDFV", 16),    # Read FW Version, ASCII in bytes [5..12]
    "present": (0x0A, b"PRES", 8),     # Device Present, sensor ID in byte [2]
    "reset":   (0x0B, b"REST", None),  # Device Reset
    "ft":      (0x0D, b"RDTQ", 34),    # Read F/T Data Output
    "status":  (0x14, b"RDST", None),  # Read Current Status
    "overload":(0x12, b"RDOV", None),  # Read Count of Overload Occurrence
    # 0x11 "ZERO" (Set Bias)  -> writes FLASH, deliberately not exposed here
    # 0x0C "CHBR" (Change Baud Rate?) -> exists in AL-View but unused; params unknown
    # 0x15 "WRID" (Write Target ID)   -> not exposed
}


def crc16(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x1021) if (crc & 1) else (crc >> 1)
            crc &= 0xFFFF
    return crc


def build_request(sensor_id: int, cmd: int, tag: bytes, params=b"\x00\x00\x00\x00") -> bytes:
    body = bytes([sensor_id & 0xFF, SRC_PC, 0x09, cmd]) + params[:4].ljust(4, b"\x00") + tag[:4]
    c = crc16(body)
    return bytes([HDR]) + body + bytes([c >> 8, c & 0xFF, TAIL])


def check_reply(buf: bytes, cmd: int):
    """Return None if OK, else a reason string."""
    n = len(buf)
    if n < 8:
        return f"short ({n} B)"
    if buf[0] != HDR:
        return "bad header"
    if buf[-1] != TAIL:
        return "bad tail"
    if buf[4] != cmd:
        return f"cmd echo 0x{buf[4]:02X} != 0x{cmd:02X}"
    want = (buf[-3] << 8) | buf[-2]
    got = crc16(buf[1:-3])
    if want != got:
        return f"crc 0x{got:04X} != 0x{want:04X}"
    return None


def parse_ft(buf: bytes):
    status = buf[5]
    return {
        "fail": bool(status & 0x10),
        "index": status & 0x0F,
        "temp": buf[6],
        "ft": struct.unpack_from("<6f", buf, 7),  # Fx Fy Fz [N], Tx Ty Tz [N·m]
    }


def list_ports():
    from serial.tools import list_ports as lp
    return sorted(lp.comports(), key=lambda p: p.device)


def pick_port(port=None):
    """Return `port` if given; otherwise the only USB serial port present."""
    if port:
        return port
    usb = [p for p in list_ports() if p.vid is not None]
    if len(usb) == 1:
        print(f"using {usb[0].device} ({usb[0].description})")
        return usb[0].device
    print("Pass --port. Serial ports found:" if usb else "No USB serial port found. Is the box powered and plugged in?")
    for p in list_ports():
        print(f"  {p.device:15s} {p.description}  [{p.hwid}]")
    raise SystemExit(1)


SYSFS_USB_SERIAL = "/sys/bus/usb-serial/devices"


def linux_low_latency(ser, port):
    """FTDI adapters (Windows calls them 'USB Serial Port') hold short replies for up to
       latency_timer ms (Linux default 16). A reply takes 0.3 ms at 1 Mbps, so 16 ms would cap
       the sensor at ~60 Hz instead of ~500 Hz. Ask for 1 ms."""
    import os
    try:
        ser.set_low_latency_mode(True)          # ASYNC_LOW_LATENCY (ftdi_sio -> 1 ms)
    except Exception:
        pass
    dev = os.path.basename(os.path.realpath(port))
    path = f"{SYSFS_USB_SERIAL}/{dev}/latency_timer"
    try:
        val = int(open(path).read())
    except (OSError, ValueError):
        return                                  # not an FTDI-style adapter: nothing to do
    if val <= 1:
        return
    try:
        with open(path, "w") as f:
            f.write("1")
    except OSError:
        print(f"WARNING: {path} = {val} ms -> sensor limited to ~{1000 // (val + 1)} Hz.\n"
              f"  now:       echo 1 | sudo tee {path}\n"
              f"  permanent: sudo bash setup_ubuntu.sh   (installs a udev rule)")


class FTSensor:
    def __init__(self, port: str = None, sensor_id: int = DEFAULT_ID, timeout: float = 0.02):
        import serial  # pip install pyserial
        port = pick_port(port)
        try:
            self.ser = serial.Serial(port, 1_000_000, bytesize=8, parity="N", stopbits=1,
                                     timeout=timeout)
        except serial.SerialException as e:
            hint = ("-> wrong port name, or AL-View/another program is holding it"
                    if not sys.platform.startswith("linux") else
                    "-> wrong port, another program has it open, or no permission "
                    "(sudo usermod -aG dialout $USER, then log out and in)")
            raise SystemExit(f"cannot open {port}: {e}\n{hint}")
        if sys.platform.startswith("linux"):
            linux_low_latency(self.ser, port)
        self.id = sensor_id
        self.bias = (0.0,) * 6
        self.err = 0

    def close(self):
        self.ser.close()

    def transact(self, name: str, resp_len: int = None, sensor_id: int = None):
        cmd, tag, default_len = CMDS[name]
        resp_len = resp_len or default_len
        self.ser.reset_input_buffer()
        self.ser.write(build_request(self.id if sensor_id is None else sensor_id, cmd, tag))
        if resp_len is None:  # unknown length: read whatever arrives
            time.sleep(0.02)
            return self.ser.read(self.ser.in_waiting or 1)
        return self.ser.read(resp_len)

    def read_ft(self):
        """One poll. Returns dict or None on error."""
        buf = self.transact("ft")
        why = check_reply(buf, 0x0D)
        if why or len(buf) != 34:
            self.err += 1
            return None
        d = parse_ft(buf)
        d["ft"] = tuple(v - b for v, b in zip(d["ft"], self.bias))
        return d

    def set_bias(self, n: int = 200):
        """Software zero (RAM only). Use instead of the sensor's ZERO command (flash write)."""
        acc, k = [0.0] * 6, 0
        self.bias = (0.0,) * 6
        while k < n:
            d = self.read_ft()
            if d:
                acc = [a + v for a, v in zip(acc, d["ft"])]
                k += 1
        self.bias = tuple(a / n for a in acc)
        return self.bias

    def scan(self, ids=range(1, 256)):
        found = []
        for i in ids:
            buf = self.transact("present", sensor_id=i)
            if not check_reply(buf, 0x0A):
                found.append(buf[2])
        return found


def selftest():
    req = build_request(0x10, 0x0D, b"RDTQ")
    assert len(req) == 16 and req[0] == HDR and req[-1] == TAIL
    # fake F/T reply built with the same rules, then parsed back
    vals = (1.5, -2.25, 10.0, 0.125, -0.5, 0.0)
    payload = bytes([0x0D, 0x13, 27]) + struct.pack("<6f", *vals)
    body = bytes([SRC_PC, 0x10, len(payload)]) + payload
    c = crc16(body)
    rep = bytes([HDR]) + body + bytes([c >> 8, c & 0xFF, TAIL])
    assert len(rep) == 34, len(rep)
    assert check_reply(rep, 0x0D) is None
    d = parse_ft(rep)
    assert d["ft"] == vals and d["index"] == 3 and d["fail"] and d["temp"] == 27
    print("RDTQ request:", req.hex(" ").upper())
    for name in ("model", "fw", "present"):
        cmd, tag, _ = CMDS[name]
        print(f"{name:8s}:", build_request(0x10, cmd, tag).hex(" ").upper())
    print("selftest OK (internal consistency only, not checked against hardware)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="COM6 (Windows) or /dev/ttyUSB0 (Linux); auto if omitted")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--id", type=lambda s: int(s, 0), default=DEFAULT_ID)
    ap.add_argument("--rate", type=float, default=200.0, help="poll rate [Hz]")
    ap.add_argument("--info", action="store_true")
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--stats", type=float, metavar="SEC",
                    help="hands off; poll at --rate for SEC s, report rate/noise")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()

    if a.selftest:
        return selftest()
    if a.list:
        for p in list_ports():
            print(f"{p.device:15s} {p.description}  [{p.hwid}]")
        return

    s = FTSensor(a.port, a.id)
    try:
        if a.scan:
            print("found IDs:", s.scan())
            return
        if a.info:
            for name in ("present", "fw", "model", "serial"):
                buf = s.transact(name)
                print(f"{name:8s} <- {buf.hex(' ').upper()}  {buf[5:13]!r}")
            return
        if a.raw:
            buf = s.transact("ft")
            print(f"{len(buf)} B:", buf.hex(" ").upper(), "|", check_reply(buf, 0x0D) or "OK")
            if len(buf) == 34:
                print(parse_ft(buf))
            return

        if a.stats:
            period, samples, idx_changes, last_idx, polls = 1.0 / a.rate, [], 0, None, 0
            t0 = t_next = time.perf_counter()
            while time.perf_counter() - t0 < a.stats:
                d = s.read_ft()
                polls += 1
                if d:
                    samples.append(d["ft"])
                    if last_idx is not None and d["index"] != last_idx:
                        idx_changes += 1
                    last_idx = d["index"]
                t_next += period
                dt = t_next - time.perf_counter()
                if dt > 0:
                    time.sleep(dt)
                else:
                    t_next = time.perf_counter()
            el = time.perf_counter() - t0
            x = samples
            n = len(x)
            print(f"polls {polls} in {el:.2f} s -> {polls/el:.0f} Hz achieved "
                  f"(asked {a.rate:.0f}), errors {s.err}")
            if n > 1:
                fresh = idx_changes / (n - 1)
                print(f"new sample on {fresh*100:.0f}% of polls -> sensor update ≈ "
                      f"{fresh*polls/el:.0f} Hz (if ~100%, sensor may be faster than polling)")
                for k, name in enumerate(("Fx", "Fy", "Fz", "Tx", "Ty", "Tz")):
                    col = [v[k] for v in x]
                    m = sum(col) / n
                    sd = (sum((c - m) ** 2 for c in col) / (n - 1)) ** 0.5
                    unit = "N " if k < 3 else "Nm"
                    print(f"  {name}: mean {m:9.4f} {unit}  std {sd:.4f}  p-p {max(col)-min(col):.4f}")
            return

        print("software bias (keep hands off)...")
        print("bias:", ["%.3f" % b for b in s.set_bias()])
        period, t_next, n, t0 = 1.0 / a.rate, time.perf_counter(), 0, time.perf_counter()
        while True:
            d = s.read_ft()
            n += 1
            if d and n % max(1, int(a.rate / 10)) == 0:
                fx, fy, fz, tx, ty, tz = d["ft"]
                hz = n / (time.perf_counter() - t0)
                print(f"F[N] {fx:7.2f} {fy:7.2f} {fz:7.2f} | T[Nm] {tx:6.3f} {ty:6.3f} {tz:6.3f}"
                      f" | {d['temp']}C idx{d['index']} {'FAIL' if d['fail'] else ''}"
                      f" | {hz:5.0f} Hz err {s.err}")
            t_next += period
            dt = t_next - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
            else:
                t_next = time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        s.close()


if __name__ == "__main__":
    sys.exit(main())
