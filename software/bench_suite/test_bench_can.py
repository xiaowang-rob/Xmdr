"""Standalone tests. All builds, captures and reports live in temporary directories."""
from contextlib import redirect_stderr
from dataclasses import replace
import io
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import xhub_can_suite as s
from xdr_can_proto import (XdrAction as A, XdrMode as M, XdrCommand, XdrCanFrame,
                           pack_frame, unpack_frame, matches)


# Explicit wire records avoid compiler struct padding and Windows text-mode I/O.
ORACLE = r"""
#include "xdr_can.h"
#include <stdio.h>
#include <string.h>
int main(void) {
    FILE *in=fopen("input.bin","rb"), *out=fopen("result.bin","wb");
    if (!in || !out) return 2;
    unsigned char b[44];
    while (fread(b,1,sizeof b,in)==sizeof b) {
        xdr_command_t c={.node=b[1],.mode=b[2],.index=b[4]};
        xdr_action_t a=b[3];
        float v[7];
        memcpy(v,b+5,28);
        c.position_rad=v[0]; c.velocity_rad_s=v[1]; c.current_a=v[2];
        c.torque_nm=v[3]; c.kp=v[4]; c.kd=v[5]; c.duty_percent=v[6];
        xdr_can_frame_t f={0};
        if (!b[0]) {
            if (!xdr_can_pack(&f,&c,a)) { fputc(0,out); continue; }
            fputc(1,out); fwrite(&f.id,2,1,out); fputc(f.len,out); fwrite(f.data,1,8,out);
        } else {
            memcpy(&f.id,b+33,2); f.len=b[35]; memcpy(f.data,b+36,8);
            xdr_feedback_t r;
            if (!xdr_can_unpack(&r,&f)) { fputc(0,out); continue; }
            unsigned char fields[]={1,r.node,r.code,r.kind,r.position_valid,r.velocity_valid,
                r.iq_valid,r.fault,r.index,r.size,xdr_can_matches(&r,&c,a)};
            fwrite(fields,1,sizeof fields,out); fwrite(r.value,1,4,out);
            fwrite(&r.position_rad,4,1,out); fwrite(&r.velocity_rad_s,4,1,out);
            fwrite(&r.iq_a,4,1,out);
        }
    }
    fclose(in); return fclose(out);
}
"""


def vectors():
    for node in (0,1,15,16):
        for m in M:
            for a in A:
                yield XdrCommand(node,m,-1.25,.5,-.125,.25,.125,.01,12.5,73), a, None
    for m in M:
        for x in (float("nan"),float("inf"),-float("inf"),-0.,-1.,100.,100.01,1/512):
            yield XdrCommand(1,m,x,x,x,x,duty_percent=x), A.TARGET, None
    c = XdrCommand(1,M.MIT)
    for k in ("kp","kd"):
        for x in (0,1/131072,255.99998,256,65535,16777215,16777216,-.01,float("nan")):
            yield replace(
                replace(c,kp=.125,kd=.25), **{k:x}), A.ENABLE, None
    for k, exp, bound in (("position_rad",18,8388608),("velocity_rad_s",6,32768),
                           ("torque_nm",8,32768)):
        for v in (-bound-1,-bound,-bound+.5,-1.5,-.5,.5,1.5,bound-1,bound-.5,bound):
            yield replace(c,**{k:v/2**exp}), A.TARGET, None
    for code in range(16):
        for data in (b"", b"\x91", b"\x9e", b"\x00", b"I\x91", b"H\x9e",
                     bytes(4), bytes(5), bytes(6), bytes(7), bytes(8), bytes(9)):
            for action in A:
                yield replace(c,index=73), action, XdrCanFrame(code<<5|17,data)
    for ident in (0x1a1,0x811,0x1b1,0x1bf,0x71):
        for mask in range(8):
            d = (-8388608 if mask&1 else -1234567).to_bytes(3,"little",signed=True)
            d += struct.pack("<hhB",-32768 if mask&2 else 12345,-32768 if mask&4 else -21,42)
            yield c, A.QUERY, XdrCanFrame(ident,d)


def python_result(c,a,f):
    try:
        if f is None:
            tx = pack_frame(c,a)
            return struct.pack("<BHB8s",1,tx.id,tx.len,tx.data)
        r = unpack_frame(f)
        return struct.pack("<11B4s3f",1,r.node,r.code,r.kind,r.position_valid,r.velocity_valid,
                           r.iq_valid,r.fault,r.index,r.size,matches(r,c,a),r.value,
                           r.position_rad,r.velocity_rad_s,r.iq_a)
    except ValueError:
        return b"\0"


class OracleTest(unittest.TestCase):
    def test_gcc(self):
        gcc = shutil.which("gcc") or next(Path("C:/app/pro").glob("CLion */bin/mingw/bin/gcc.exe"),None)
        self.assertTrue(gcc,"gcc required")
        src = s.ROOT/"examples/xdr_can"
        cases = list(vectors())
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            env = dict(os.environ, PATH=str(Path(gcc).parent)+os.pathsep+os.environ["PATH"])
            (root/"main.c").write_text(ORACLE, encoding="ascii")
            subprocess.run([gcc,"-std=c99","-Wall","-Werror","-I",src,src/"xdr_can.c",
                            "main.c","-o","oracle.exe"],cwd=root,check=True,env=env)
            with (root/"input.bin").open("wb") as stream:
                for c,a,f in cases:
                    stream.write(struct.pack("<5B7fHB8s",f is not None,c.node,c.mode,a,c.index,
                        c.position_rad,c.velocity_rad_s,c.current_a,c.torque_nm,c.kp,c.kd,
                        c.duty_percent,f.id if f else 0,f.len if f else 0,f.data if f else b""))
            subprocess.run([root/"oracle.exe"],cwd=root,check=True,env=env)
            with (root/"result.bin").open("rb") as stream:
                for case in cases:
                    result = python_result(*case)
                    self.assertEqual(stream.read(len(result)),result,case)
                self.assertFalse(stream.read())
            print("GCC vectors",len(cases),"pack",sum(f is None for _,_,f in cases))


class MockHub(s.Simulation):
    def __init__(self):
        super().__init__()
        self.sent = []
        self.configs = []

    def configure(self, bus=None, rate=None):
        self.configs.append((bus,rate))
        super().configure(bus,rate)

    def send_can(self, ident, data, *, ttl):
        self.sent.append((ident>>5,data))
        super().send_can(ident,data,ttl=ttl)


class BenchTest(unittest.TestCase):
    def setUp(self):
        self.h = MockHub()
        self.o = s.options(["--allow-tx","--live-motor"])
        self.b = s.Bench(self.o,self.h)

    def test_all(self):
        self.b.run()
        self.assertEqual(self.h.configs,[("can",1000000),(None,None)])
        log = self.b.log
        self.assertEqual(log["completed"],["C0","C1","C2","C3"])
        self.assertEqual(log["feedback"],[0,1,2])
        self.assertEqual(set(log["modes"]),{m.name for m in M if m})
        self.assertEqual(log["modes"][10:16],"POSITION VELOCITY CURRENT TORQUE MIT POSITION".split())
        self.assertGreater(log["watchdog"]["elapsed_ms"],300)
        self.assertEqual(set(log["rtt_ms"]),{500,1000})
        for i,(code,data) in enumerate(self.h.sent):
            if code == 6:
                self.assertEqual(self.h.sent[i-2][0],13)
                self.assertAlmostEqual(struct.unpack("<f",data)[0],1.01)
        self.assertFalse(log["issues"])

    def test_gates(self):
        self.b.ready = True
        for self.o.live_motor,self.o.allow_tx in ((False,False),(False,True),(True,False)):
            for a in (A.ENABLE,A.TARGET):
                with self.assertRaises(PermissionError):
                    self.b.request(a,XdrCommand(1,M.CURRENT))
        self.assertFalse(self.h.sent)
        for args in ("--live-motor","--allow-tx --stage C2","--speed nan","--duration 1",
                     "--current inf","--torque -1","--delta 2","--duty 101","--live --allow-tx"):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                s.options(args.split())

    def test_probe(self):
        s.Bench(s.options(["--probe-only","--bitrate","500000"]),self.h).run()
        self.assertFalse(self.h.sent)
        s.Bench(s.options(["--probe-only","--allow-tx"]),self.h).run()
        self.assertEqual({code for code,_ in self.h.sent},{10,13})

    def test_readback(self):
        original = self.h.configure
        def mismatch(*args):
            if not args:
                self.h.rate = 500000
            original(*args)
        self.h.configure = mismatch
        with self.assertRaisesRegex(RuntimeError,"bitrate"):
            self.b.run()
        self.assertFalse(self.h.sent)

    def test_watchdog_failure(self):
        self.o.stage = "C3"
        self.h.watchdog = 1
        with self.assertRaisesRegex(RuntimeError,"motor_state"):
            self.b.run()
        self.assertEqual(self.h.sent[-2][0],1)

    def test_early_watchdog(self):
        self.o.stage = "C3"
        self.h.watchdog = .1
        with self.assertRaisesRegex(RuntimeError,"motor_state"):
            self.b.run()
        self.assertEqual(self.h.sent[-2][0],1)

    def test_invalid_status_blocks_motion(self):
        send = self.h.send_can
        def invalid(ident,data,**kwargs):
            send(ident,data,**kwargs)
            if ident>>5 == 13:
                self.h.events[-1] = replace(self.h.events[-1],data=b"\0\0\x80"+bytes(5))
        self.h.send_can = invalid
        with self.assertRaisesRegex(RuntimeError,"invalid status"):
            self.b.run()
        self.assertEqual(self.h.sent,[(13,b"")])

    def test_cli_dry_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run([sys.executable,"-B",s.__file__,"--dry-run","--bitrate","1000000",
                            "--node","1","--stage","all","--dry-run-root",tmp],check=True)
            folder, = Path(tmp).iterdir()
            self.assertEqual({f.name for f in folder.iterdir()},
                             {"summary.json","report.md","issues.md","capture.csv"})
            data = json.loads((folder/"summary.json").read_text("utf8"))
            self.assertTrue(data["simulated"])
            self.assertEqual(data["completed"],["C0","C1","C2","C3"])

    def test_interrupt_timeout_nack(self):
        original = self.h.send_can
        def inject(ident,data,**kwargs):
            original(ident,data,**kwargs)
            if ident>>5 == 4:
                self.h.events.pop()
                if kind == "interrupt":
                    raise KeyboardInterrupt
                if kind == "nack":
                    self.h.events.append(s.CanFrame(self.h.t,ident|16,b"\x9e",1))
        self.h.send_can = inject
        self.o.stage = "C2"
        for kind,error in (("interrupt",KeyboardInterrupt),("timeout",TimeoutError),("nack",RuntimeError)):
            with self.assertRaises(error):
                self.b.run()
            self.assertEqual(self.h.sent[-2][0],1)
        self.assertEqual((self.b.log["timeouts"],self.b.log["nacks"]),(1,1))

    def test_stats(self):
        self.assertEqual(s.stats(range(100,0,-1)),dict(P50=50,P95=95,P99=99,Max=100))

    def test_reports(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(s,"XHub",side_effect=AssertionError):
            log = s.run(s.options([]),Path(tmp))
            folder, = Path(tmp).iterdir()
            self.assertEqual(json.loads((folder/"summary.json").read_text("utf8"))["result"],"PASS")
            self.assertTrue(log["simulated"])
            self.assertIn("离线模拟",(folder/"report.md").read_text("utf8"))
            self.assertIn("TX",(folder/"capture.csv").read_text("utf8"))
            self.h.watchdog = 1
            with self.assertRaises(RuntimeError):
                s.run(self.o,Path(tmp)/"bad",self.h)
            self.assertIn("motor_state",next((Path(tmp)/"bad").rglob("issues.md")).read_text("utf8"))


if __name__ == "__main__":
    unittest.main()
