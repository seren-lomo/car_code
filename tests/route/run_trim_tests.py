"""Exercise the trim wire protocol, KEY debounce and safety gates in RobotTask."""
import ctypes as C
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
import route_client as P

DLL = C.CDLL(str(Path(sys.argv.pop(1)).resolve()))
DLL.test_feed.argtypes = [C.c_void_p, C.c_uint16]
DLL.test_read.argtypes = [C.c_void_p]
DLL.test_read.restype = C.c_uint32
DLL.test_float.restype = C.c_float
DLL.test_finish.argtypes = [C.c_float, C.c_float, C.c_float]
DLL.test_raw_yaw.argtypes = [C.c_float]


class TrimTests(unittest.TestCase):
    def setUp(self):
        DLL.test_init()
        self.seq = 0

    def key(self, indices, level):
        for index in indices:
            DLL.test_key(index, level)
        DLL.test_robot_step(1)
        DLL.test_robot_step(35)

    def session(self, indices=(0,)):
        self.key(indices, 0)
        self.key(indices, 1)
        return self.command(0, 0, P.TRIM_QUERY)[-1]['session_id']

    def exchange(self, kind, payload, wanted):
        self.seq += 1
        frame = P.frame(kind, self.seq, payload)
        DLL.test_feed(frame, len(frame))
        for _ in range(4):
            DLL.test_robot_step(1)
        out = C.create_string_buffer(65536)
        size = DLL.test_read(out)
        frames = P.Decoder().feed(out.raw[:size])
        replies = [P.status_payload(body) for typ, seq, body in frames if typ == P.ACK and seq == self.seq]
        self.assertEqual([(item['request'],item['code']) for item in replies], [(kind,wanted)])
        return [P.trim_status_payload(body) for typ, seq, body in frames if typ == P.TRIM_STATUS]

    def command(self, session, cmd, op, dx=0, dy=0, wanted=0):
        return self.exchange(P.TRIM_COMMAND, struct.pack('<IIBii',session,cmd,op,dx,dy),wanted)

    def test_key0_key1_simultaneous_and_boot_hold(self):
        self.assertEqual(self.command(0,0,P.TRIM_QUERY)[-1]['state_name'],'IDLE')
        self.key((0,),0)
        DLL.test_keys_init()
        self.key((0,),1)
        self.assertEqual(DLL.test_get(29),0)
        for keys in ((0,), (1,), (0,1)):
            session = self.session(keys)
            self.assertEqual(DLL.test_get(30),1)
            for pressed in ((0,), (1,), (0,1)):
                self.key(pressed,0); self.key(pressed,1)
                self.assertEqual(DLL.test_get(29),session)
            self.command(session,1,P.TRIM_COMPLETE)
            self.assertEqual(self.command(0,0,P.TRIM_QUERY)[-1]['state_name'],'DONE')
            self.assertEqual(DLL.test_get(3),0)

    def test_movement_replay_heading_and_odometry(self):
        DLL.test_raw_yaw(92)
        session = self.session((1,))
        self.command(session,1,P.TRIM_MOVE,80,-20)
        self.assertEqual((DLL.test_get(30),DLL.test_get(4),DLL.test_float(0)),(2,2,30))
        self.assertEqual(DLL.test_float(6),92)
        self.command(session,1,P.TRIM_MOVE,80,-20)
        self.command(session,1,P.TRIM_MOVE,80,-21,wanted=8)
        self.command(session,2,P.TRIM_MOVE,0,10,wanted=5)
        self.command(session,2,P.TRIM_COMPLETE,wanted=5)
        self.key((0,1),0); self.key((0,1),1)
        self.assertEqual(DLL.test_get(3),1)
        DLL.test_finish(29,0,0)
        DLL.test_raw_yaw(93)
        DLL.test_robot_step(5)
        self.assertEqual((DLL.test_get(4),DLL.test_float(0),DLL.test_float(6)),(3,-20,92))
        DLL.test_finish(0,-19,0)
        DLL.test_robot_step(5)
        self.assertEqual(self.command(session,0,P.TRIM_QUERY)[-1]['state_name'],'SETTLED')
        self.assertEqual((DLL.test_float(4),DLL.test_float(5)),(29,-19))
        self.command(session,2,P.TRIM_MOVE,0,4)
        self.command(session,1,P.TRIM_MOVE,80,-20)  # Replay an older accepted ID.
        self.assertEqual(DLL.test_get(3),3)
        DLL.test_finish(0,4,0); DLL.test_robot_step(5)
        self.command(session,3,P.TRIM_COMPLETE)
        self.command(session,3,P.TRIM_COMPLETE)
        self.assertEqual(DLL.test_get(3),3)

    def test_forward_compensation_applies_only_above_50_mm(self):
        session = self.session()
        self.assertEqual(self.command(session,1,P.TRIM_MOVE)[-1]['state_name'],'SETTLED')
        self.assertEqual(DLL.test_get(3),0)
        cases = ((-50,-50),(-25,-25),(25,25),(50,50),(-51,-1),(80,30))
        for cmd, (dx, expected) in enumerate(cases, start=2):
            with self.subTest(dx=dx):
                self.command(session,cmd,P.TRIM_MOVE,dx)
                self.assertEqual((DLL.test_get(4),DLL.test_float(0)),(2,expected))
                DLL.test_finish(expected,0,0)
                DLL.test_robot_step(5)
                self.assertEqual(DLL.test_get(30),3)

    def test_limits_safety_and_route_isolation(self):
        self.command(1,1,P.TRIM_MOVE,3,0,wanted=6)
        DLL.test_control(10,5)  # Arm zeroing in progress.
        session = self.session()
        self.command(session,1,P.TRIM_MOVE,3,0,wanted=5)
        DLL.test_control(10,0)
        self.exchange(P.START,struct.pack('<I',1),7)
        self.exchange(P.UPLOAD,b'',7)
        self.exchange(P.VISION,b'',7)
        for dx,dy in ((151,0),(0,-151),(-2147483648,0)):
            self.assertEqual(self.command(session,1,P.TRIM_MOVE,dx,dy,wanted=4)[-1]['reason_name'],'RANGE')
        DLL.test_control(0,0)
        self.assertEqual(self.command(session,1,P.TRIM_MOVE,3,0,wanted=7)[-1]['reason_name'],'IMU')
        DLL.test_control(0,1)
        DLL.test_control(10,7)
        self.command(session,1,P.TRIM_MOVE,3,0,wanted=7)
        self.assertEqual(self.command(session,0,P.TRIM_QUERY)[-1]['reason_name'],'ARM')
        self.assertEqual(DLL.test_get(3),0)

    def test_stop_motor_fault_and_watchdog(self):
        for reason in ('STOP','CHASSIS','WATCHDOG'):
            with self.subTest(reason=reason):
                self.setUp()
                session = self.session()
                self.command(session,1,P.TRIM_MOVE,80,-20)
                if reason == 'STOP':
                    self.exchange(P.STOP,struct.pack('<I',0),0)
                elif reason == 'CHASSIS':
                    DLL.test_control(4,4); DLL.test_robot_step(5)
                else:
                    DLL.test_robot_step(1500)
                    self.command(session,0,P.TRIM_QUERY)  # Keepalive.
                    DLL.test_robot_step(1500)
                    self.assertEqual(DLL.test_get(30),2)
                    self.command(0,0,P.TRIM_QUERY)  # Discovery is not a keepalive.
                    DLL.test_robot_step(600)
                status=self.command(session,0,P.TRIM_QUERY)[-1]
                self.assertEqual((status['state_name'],status['reason_name']),('FAULT',reason))
                self.command(session,1,P.TRIM_MOVE,80,-20,wanted=7)
                self.assertEqual(DLL.test_get(3),1)
                self.assertFalse(DLL.test_get(5))


if __name__ == '__main__':
    unittest.main(verbosity=2)
