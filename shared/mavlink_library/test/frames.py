#!/usr/bin/env python3
"""
Host test driver for the gimbal's C2000 MAVLink library (MAVLink1 + MAVLink2).

1. Makes test frames with pymavlink (MAVLink1, MAVLink2, trimmed MAVLink2, signed,
   bad CRC, unknown message id, line noise) and writes them to frames.txt.
2. Builds test_gimbal_mavlink2.c with gcc (WSL on Windows, or the local gcc) and runs it.
3. Checks every frame the C library reported, and parses every frame it sent with
   pymavlink, checking the MAVLink version it chose and the field values.

Needs pymavlink 2.4.x (ardupilotmega dialect). Runs on the PC only; no hardware.

Usage: python frames.py
"""
import os
import shutil
import struct
import subprocess
import sys

os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import ardupilotmega as mav  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.dirname(HERE)


class Buf(object):
    def __init__(self):
        self.data = b""

    def write(self, b):
        self.data += b


def _pack_v1(msg, sysid, compid, seq=0):
    """Pack a MAVLink1 frame by hand (the v20 dialect module always packs v2)."""
    full = msg.unpacker.pack(*_ordered_values(msg))
    hdr = struct.pack("<BBBBB", len(full), seq, sysid, compid, msg.id)
    crc = mav.x25crc(hdr + full)
    crc.accumulate(struct.pack("B", msg.crc_extra))
    return b"\xfe" + hdr + full + struct.pack("<H", crc.crc)


def _ordered_values(msg):
    vals = []
    for name in msg.ordered_fieldnames:
        v = getattr(msg, name)
        if isinstance(v, (list, tuple)):
            vals.extend(v)
        else:
            if isinstance(v, str):
                v = v.encode()
            vals.append(v)
    return vals


def v2(msg, sysid=1, compid=1, seq=0, signed=False):
    m = mav.MAVLink(Buf(), srcSystem=sysid, srcComponent=compid)
    m.seq = seq
    if signed:
        m.signing.secret_key = b"\x42" * 32
        m.signing.link_id = 1
        m.signing.timestamp = 1000
        m.signing.sign_outgoing = True
    return bytes(msg.pack(m))


def build_frames():
    hb = mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 81, 0, mav.MAV_STATE_ACTIVE, 3)
    gc = mav.MAVLink_gimbal_control_message(1, mav.MAV_COMP_ID_GIMBAL, 0.125, -0.5, 0.25)
    gc_trim = mav.MAVLink_gimbal_control_message(1, 0, 0.125, -0.5, 0.0)
    cl = mav.MAVLink_command_long_message(1, mav.MAV_COMP_ID_GIMBAL, 42501, 0, 1.5, 0, 0, 0, 0, 0, 0)
    pv = mav.MAVLink_play_tune_message(1, 1, b"MFT240L8C", b"")

    lines = []
    exp = []  # expected RX lines (prefix match), None means no RX for that line
    def add(comment, data, expect):
        lines.append("# " + comment)
        lines.append(data.hex())
        exp.append((comment, expect))

    add("v1 heartbeat", _pack_v1(hb, 1, 1, 0),
        ["RX magic=fe len=9 seq=0 sysid=1 compid=1 msgid=0 type=2 autopilot=3 status=4"])
    add("v1 gimbal_control", _pack_v1(gc, 1, 1, 1),
        ["RX magic=fe len=14 seq=1 sysid=1 compid=1 msgid=201 tsys=1 tcomp=154 x=0.1250 y=-0.5000 z=0.2500"])
    lines.append("SEND after-v1")
    add("v1 command_long with line noise first", b"\x00\x55\x03\x10\xaa" + _pack_v1(cl, 1, 1, 2),
        ["RX magic=fe len=33 seq=2 sysid=1 compid=1 msgid=76 cmd=42501 tsys=1 tcomp=154 conf=0 p1=1.500 p7=0.000"])
    add("v1 frame with a bad CRC", _bad_crc(_pack_v1(hb, 1, 1, 3)), [])
    add("v2 frame with an unknown message id (258)", v2(pv, seq=4), [])
    add("v2 heartbeat", v2(hb, seq=5),
        ["RX magic=fd len=9 seq=5 sysid=1 compid=1 msgid=0 type=2 autopilot=3 status=4"])
    add("v2 gimbal_control, trailing zeros trimmed", v2(gc_trim, seq=6),
        ["RX magic=fd len=13 seq=6 sysid=1 compid=1 msgid=201 tsys=1 tcomp=0 x=0.1250 y=-0.5000 z=0.0000"])
    add("v2 command_long, trailing zeros trimmed", v2(cl, seq=7),
        ["RX magic=fd len=32 seq=7 sysid=1 compid=1 msgid=76 cmd=42501 tsys=1 tcomp=154 conf=0 p1=1.500 p7=0.000"])
    add("v2 signed heartbeat", v2(hb, seq=8, signed=True),
        ["RX magic=fd len=9 seq=8 sysid=1 compid=1 msgid=0 type=2 autopilot=3 status=4"])
    add("v2 frame with a bad CRC", _bad_crc(v2(hb, seq=9)), [])
    add("two v2 frames back to back", v2(hb, seq=10) + v2(gc, seq=11),
        ["RX magic=fd len=9 seq=10", "RX magic=fd len=14 seq=11 sysid=1 compid=1 msgid=201 tsys=1 tcomp=154 x=0.1250 y=-0.5000 z=0.2500"])
    lines.append("SEND after-v2")
    add("v1 heartbeat after v2 (still accepted)", _pack_v1(hb, 1, 1, 12),
        ["RX magic=fe len=9 seq=12"])
    lines.append("SEND after-v1-again")
    return lines, exp


def _bad_crc(b):
    return b[:-1] + bytes([b[-1] ^ 0xFF])


def to_wsl(path):
    drive, rest = os.path.splitdrive(os.path.abspath(path))
    return "/mnt/" + drive[0].lower() + rest.replace("\\", "/")


def compile_and_run(frames_path):
    src = os.path.join(HERE, "test_gimbal_mavlink2.c")
    exe = os.path.join(HERE, "test_gimbal_mavlink2")
    args = ["gcc", "-std=gnu99", "-Wall", "-Wno-unused-function", "-Wno-address-of-packed-member",
            "-I", "SHIM", "-I", "LIB", "-I", "LIB/ardupilotmega", "-o", "EXE", "SRC"]
    conv = (lambda p: p)
    prefix = []
    if os.name == "nt" or not shutil.which("gcc"):
        conv = to_wsl
        prefix = ["wsl", "-e"]
    mapping = {"SHIM": conv(os.path.join(HERE, "shim")), "LIB": conv(LIB), "EXE": conv(exe), "SRC": conv(src)}
    cmd = []
    for a in args:
        for k, v in mapping.items():
            if a == k or a.startswith(k + "/"):
                a = v + a[len(k):]
        cmd.append(a)
    subprocess.check_call(prefix + cmd)
    out = subprocess.check_output(prefix + [conv(exe), conv(frames_path)])
    return out.decode().splitlines()


def check_sent(block, want_v2, name):
    """Parse the TX frames of one SEND block with pymavlink."""
    errors = []
    m = mav.MAVLink(Buf())
    m.robust_parsing = False
    msgs = []
    for line in block:
        raw = bytes.fromhex(line[3:])
        is_v2 = raw[0] == 0xFD
        if is_v2 != want_v2:
            errors.append("%s: sent %s, expected %s: %s" % (name, "v2" if is_v2 else "v1", "v2" if want_v2 else "v1", line))
        got = m.parse_buffer(raw) or []
        if len(got) != 1:
            errors.append("%s: pymavlink did not accept %s" % (name, line))
            continue
        msgs.append(got[0])
    if len(msgs) == 3:
        hb, r1, r0 = msgs
        if hb.get_type() != "HEARTBEAT" or hb.type != mav.MAV_TYPE_GIMBAL or hb.get_srcComponent() != mav.MAV_COMP_ID_GIMBAL:
            errors.append("%s: heartbeat fields wrong: %s" % (name, hb))
        for r, t in ((r1, 1), (r0, 0)):
            ok = (r.get_type() == "GIMBAL_REPORT" and r.target_system == t and r.target_component == t
                  and abs(r.delta_time - 0.01) < 1e-6 and abs(r.delta_velocity_z - 9.8) < 1e-5
                  and abs(r.joint_el + 0.25) < 1e-6 and r.joint_az == 0.0)
            if not ok:
                errors.append("%s: gimbal_report fields wrong: %s" % (name, r))
        if want_v2 and len(bytes.fromhex(block[2][3:])) != 10 + 36 + 2:
            errors.append("%s: v2 gimbal_report with zero tail was not trimmed to 36 bytes" % name)
    return errors


def main():
    lines, exp = build_frames()
    frames_path = os.path.join(HERE, "frames.txt")
    with open(frames_path, "w") as f:
        f.write("\n".join(lines) + "\n")
    out = compile_and_run(frames_path)

    errors = []
    # split output into SEND blocks and per-input-frame RX groups
    sends = {}
    groups = []
    cur_send = None
    cur_rx = []
    for line in out:
        if line.startswith("SEND "):
            cur_send = line[5:]
            sends[cur_send] = []
        elif line.startswith("TX "):
            sends[cur_send].append(line)
        elif line.startswith("RX "):
            cur_rx.append(line)
        elif line.startswith("END"):
            groups.append((cur_rx, line))
            cur_rx = []
    if len(groups) != len(exp):
        errors.append("expected %d input frames, the test reported %d" % (len(exp), len(groups)))
    for (comment, want), (got, end) in zip(exp, groups):
        if len(want) != len(got) or any(not g.startswith(w) for w, g in zip(want, got)):
            errors.append("%s:\n  want %s\n  got  %s" % (comment, want, got))
        else:
            print("ok   %-45s %s" % (comment, end))

    for name, want_v2 in (("before", False), ("after-v1", False), ("after-v2", True), ("after-v1-again", True)):
        e = check_sent(sends.get(name, []), want_v2, name)
        if not sends.get(name):
            e.append("%s: nothing sent" % name)
        if not e:
            print("ok   sent %s as %s" % (name, "MAVLink2" if want_v2 else "MAVLink1"))
        errors.extend(e)

    if errors:
        print("\nFAILED:")
        for e in errors:
            print(" - " + e)
        return 1
    print("\nall gimbal MAVLink library tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
