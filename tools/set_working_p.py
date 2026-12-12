"""Set HD-1910M working P (RAM register 50) on all 15 servos and read it back. Torque unchanged.
Run on the Pi host with the dashboard stopped:  ~/tof_venv/bin/python set_p.py 5   (no arg: read only)"""
import sys, serial
PORTS = {"/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015390-if00": [20, 21, 22, 23, 24],
         "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79016651-if00": [10, 11, 12, 13, 14],
         "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E115647-if00": [30, 31, 32, 33, 34]}
def pkt(sid, ins, params):
    body = [sid, len(params) + 2, ins] + params
    return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])
def txrx(p, req, n):
    p.reset_input_buffer(); p.write(req); p.flush()
    buf = p.read(len(req) + 6 + n)
    if buf[:len(req)] == req: buf = buf[len(req):]
    i = buf.find(b"\xff\xff")
    return None if i < 0 or len(buf) < i + 5 + n else buf[i:i + 6 + n]
def read1(p, sid, addr):
    r = txrx(p, pkt(sid, 0x02, [addr, 1]), 1)
    return None if r is None or r[4] != 0 else r[5]
value = int(sys.argv[1]) if len(sys.argv) > 1 else None
out = {}
for path, ids in PORTS.items():
    p = serial.Serial(path, 1000000, timeout=0.05)
    for sid in ids:
        if value is not None:
            txrx(p, pkt(sid, 0x03, [50, value]), 0)
        out[sid] = dict(P=read1(p, sid, 50), torque=read1(p, sid, 40))
    p.close()
print(out)
bad = [s for s, v in out.items() if value is not None and v["P"] != value]
sys.exit(f"P not {value} on {bad}" if bad else 0)
