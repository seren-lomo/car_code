"""Real route parser/executor + real path/heading controller, simulated wheels/IMU.
Each case runs in a fresh process so static firmware state starts at power-on.
"""
import ctypes as C
import json
import math
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools'))
import route_client as P

MAP_HOLD_CASES = ('hold_path_forward', 'hold_path_left', 'hold_leg_forward', 'hold_leg_left')


def run(name):
    lib = C.CDLL(str(Path(__file__).with_name('heading_test.dll')))
    lib.plant_get.argtypes = [C.c_uint32]
    lib.plant_get.restype = C.c_uint32
    lib.plant_float.argtypes = [C.c_uint32]
    lib.plant_float.restype = C.c_float
    lib.plant_step.argtypes = [C.c_uint32]
    lib.plant_control.argtypes = [C.c_uint32, C.c_float]
    lib.plant_feed.argtypes = [C.c_void_p, C.c_uint16]
    lib.plant_init()
    if name != 'mission16':
        lib.plant_control(12, int(not name.startswith('hold_leg')))
    seq = 0

    def send(kind, payload=b''):
        nonlocal seq
        seq += 1
        packet = P.frame(kind, seq, payload)
        lib.plant_feed(packet, len(packet))
        lib.plant_step(5)

    if name in ('optimized16','mission16'):
        if name=='optimized16': lib.plant_control(11,0)
        lib.plant_control(8,90); lib.plant_control(9,150); lib.plant_control(10,150)
        lib.plant_select_area()
        for packet in json.loads((ROOT/'tests/heading/optimized16_frames.json').read_text()):
            raw = bytes.fromhex(packet)
            lib.plant_feed(raw, len(raw))
            lib.plant_step(5)
        route_id = 1793701103
        expected = [1, 3, 4, 6, 8, 9, 11, 15]
        point_count = 16
    elif name in MAP_HOLD_CASES:
        # The 50 mm stop-compensation fixture makes this a 1 m move.
        x, y = (-1050, 0) if name.endswith('left') else (0, 1050)
        r = dict(route_id=1, initial_pose=dict(x_mm=0, y_mm=0, yaw_deg=0),
                 points=[dict(x_mm=x, y_mm=y, yaw_deg=90, move_rpm=30, turn_rpm=15, work_id=0)])
        send(P.UPLOAD, P.upload_payload(r))
        send(P.START, struct.pack('<I', 1))
        assert lib.plant_get(9) == 1
        move_phase = 5 if name.startswith('hold_path') else (3 if name.endswith('left') else 2)
        hold_ms, max_settled_error = 0, 0.0
        for _ in range(3500):
            lib.plant_step(10)
            state, phase = lib.plant_get(0), lib.plant_get(9)
            if state == 4:
                break
            assert state == 2, (name, state, lib.plant_get(2), lib.plant_get(3))
            if phase == move_phase:
                hold_ms += 10
                if hold_ms > 2000:
                    max_settled_error = max(max_settled_error, abs(lib.plant_float(8)))
        assert lib.plant_get(0) == 4 and hold_ms > 3000, (name, lib.plant_get(0), hold_ms)
        assert max_settled_error <= 0.3, (name, max_settled_error)
        actual_x, actual_y = lib.plant_float(16), lib.plant_float(17)
        expect_x, expect_y = (-1000, 0) if name.endswith('left') else (0, 1000)
        assert math.hypot(actual_x-expect_x, actual_y-expect_y) < 10, (name, actual_x, actual_y)
        print(f'{name}: PASS, max heading error after 2 s = {max_settled_error:.3f} degrees')
        return
    else:
        points = {
            'straight': [(0, 200, 100, 0), (0, 930, 100, 0), (0, 1050, 20, 1)],
            'corner': [(500, 0, 100, 0), (500, 500, 100, 0), (1000, 500, 20, 1)],
            'reverse': [(500, 0, 40, 0), (0, 0, 30, 1)],
            'duplicate': [(0, 0, 40, 0), (200, 0, 40, 0), (200, 0, 40, 0), (500, 0, 20, 1)],
            'shortfast': [(0, 10, 120, 0), (0, 20, 120, 0), (0, 300, 120, 0),
                          (0, 310, 120, 0), (0, 320, 120, 0), (0, 600, 20, 1)],
            'stop': [(0, 1000, 100, 0), (500, 1000, 20, 1)],
            'imu_lost': [(0, 1000, 100, 0), (500, 1000, 20, 1)],
            'imu_recovered': [(0, 1000, 100, 0), (500, 1000, 20, 1)],
            'feedback_lost': [(0, 1000, 100, 0), (500, 1000, 20, 1)],
            'yaw_correction': [(0, 500, 60, 0), (500, 500, 60, 1)],
            'calibration': [(0, 500, 60, 0), (500, 500, 60, 1)],
            'heading_change': [(200, 0, 40, 0), (200, 200, 40, 1)],
            'work_turn_stop': [(0,0,40,101)],
            'work_turn_imu': [(0,0,40,101)],
            'work_fine_tune': [(500,0,40,108)],
            'work_fine_tune_xy': [(500,0,40,108)],
            'work_boundary': [(200, 0, 40, 1), (200, 0, 40, 2), (500, 0, 40, 3)],
            'pass_end': [(200, 0, 40, 0), (500, 0, 40, 0)],
            'shortcorner': [(200, 0, 120, 0), (210, 0, 120, 0),
                            (220, 0, 120, 0), (220, 300, 40, 1)],
        }[name]
        if name == 'calibration':
            lib.plant_control(5, 1.1)
            lib.plant_control(6, 0.9)
        r = dict(route_id=1, initial_pose=dict(x_mm=0, y_mm=0, yaw_deg=0), points=[
            dict(x_mm=x, y_mm=y, yaw_deg=(90 if name == 'heading_change' and i else 0),
                 move_rpm=rpm, turn_rpm=15, work_id=work)
            for i, (x, y, rpm, work) in enumerate(points)])
        send(P.UPLOAD, P.upload_payload(r))
        send(P.START, struct.pack('<I', 1))
        route_id = 1
        expected = [i for i, point in enumerate(points) if point[3]]
        point_count = len(points)

    assert lib.plant_get(0) == 2, (name, 'route did not start', lib.plant_get(0))
    if name == 'straight':
        straight_limit = lib.plant_get(15)
    if name in ('work_fine_tune', 'work_fine_tune_xy'):
        def wait_for_phase(phase):
            for _ in range(2000):
                lib.plant_step(10)
                state = lib.plant_get(0)
                assert state in (2,3), (state, lib.plant_get(2), lib.plant_get(3))
                if state == 3 and lib.plant_get(9) == phase:
                    return
            raise AssertionError(('phase', phase, lib.plant_get(9)))

        wait_for_phase(4)
        origin_x = lib.plant_float(16)
        if name == 'work_fine_tune_xy':
            origin_y = lib.plant_float(17)
            completed_before = lib.plant_get(5)
            sent_at = lib.plant_get(10)
            send(P.VISION, struct.pack('<IHHii hH',1,0,108,51,-51,0,900))
            assert lib.plant_get(9) == 7
            lib.plant_step(1000)
            assert lib.plant_get(9) == 7
            assert lib.plant_float(16)-origin_x > 5 and lib.plant_float(17)-origin_y < -5
            wait_for_phase(4)
            x, y = lib.plant_float(16)-origin_x, lib.plant_float(17)-origin_y
            assert 50 <= x <= 52 and -52 <= y <= -50, (x,y)
            assert lib.plant_get(5) == completed_before+1
            print(f'{name}: PASS, both axes moved together and settled in {(lib.plant_get(10)-sent_at)/1000:.2f}s')
            return
        send(P.VISION, struct.pack('<IHHii hH',1,0,108,3,0,50,900))
        assert lib.plant_get(9)==7
        wait_for_phase(4)
        assert 1.8 < lib.plant_float(16) - origin_x < 4.2, (origin_x,lib.plant_float(16))
        assert 0.28 < lib.plant_float(13) < 0.72, lib.plant_float(13)
        send(P.VISION, struct.pack('<IHHii hH',1,0,108,0,0,0,1000))
        assert lib.plant_get(9)==4 and lib.plant_float(3)==500 and lib.plant_float(13)==0
        send(P.WORK_DONE, struct.pack('<IHBB',1,0,1,0))
        assert lib.plant_get(0)==4
        print(name+': PASS, 0.5 degree and 3 mm reached, home pose anchored')
        return
    if name in ('work_turn_stop','work_turn_imu'):
        lib.plant_step(700)
        assert lib.plant_get(9)==6 and lib.plant_get(6)==0
        lib.plant_control(1 if name=='work_turn_stop' else 2,0)
        lib.plant_step(1000)
        assert lib.plant_get(0)==(5 if name=='work_turn_stop' else 6)
        assert not lib.plant_get(11) and lib.plant_get(6)==0
        before=lib.plant_get(14);lib.plant_step(2000)
        assert before==lib.plant_get(14)
        print(name+': PASS, alignment cancelled without announcing work')
        return
    if name == 'imu_recovered':
        lib.plant_step(1500)
        assert lib.plant_get(9) == 5 and lib.plant_float(2) > 5
        lib.plant_control(2, 0)
        lib.plant_step(370)
        synced = lib.plant_get(14)
        assert lib.plant_get(0) == 2 and lib.plant_float(2) == 0 and not lib.plant_get(11)
        lib.plant_step(230)
        assert lib.plant_get(14) == synced
        lib.plant_control(13, 0)
        lib.plant_step(200)
        assert lib.plant_get(14) > synced and lib.plant_get(2) == 0
        for _ in range(3000):
            if lib.plant_get(0) != 2:
                break
            lib.plant_step(10)
        assert lib.plant_get(0) == 3 and lib.plant_get(1) == 1, (name, lib.plant_get(2), lib.plant_get(3))
        assert abs(lib.plant_float(3) - 500) <= 6 and abs(lib.plant_float(4) - 1000) <= 6
        send(P.WORK_DONE, struct.pack('<IHBB', route_id, 1, 1, 0))
        assert lib.plant_get(0) == 4
        print(f'{name}: PASS (paused safely, then resumed to the work station)')
        return
    if name in ('stop', 'imu_lost', 'feedback_lost'):
        lib.plant_step(1500)
        assert lib.plant_get(0) == 2 and lib.plant_float(2) > 5
        lib.plant_control({'stop': 1, 'imu_lost': 2, 'feedback_lost': 3}[name], 0)
        lib.plant_step(1000)
        assert lib.plant_get(0) == (5 if name == 'stop' else 6)
        assert not lib.plant_get(11) and not lib.plant_get(12), 'queued motion survived stop'
        syncs = lib.plant_get(14)
        lib.plant_step(3000)
        assert lib.plant_get(14) == syncs and lib.plant_get(6) == 0, 'unexpected restart'
        print(f'{name}: PASS (stopped, no automatic restart)')
        return
    if name == 'yaw_correction':
        lib.plant_step(800)
        lib.plant_control(7, 0)
        lib.plant_control(4, 4)

    stations, transitions = [], []
    previous_index = lib.plant_get(1)
    batch_preparation_stops = 8
    max_corridor = 0.0
    mission_turns=[]; last_phase=0
    for _ in range(80000):
        lib.plant_step(10)
        state, index = lib.plant_get(0), lib.plant_get(1)
        if state == 2 and lib.plant_get(9) == 5:
            assert lib.plant_get(15) == 40, (name, index, lib.plant_get(15))
        if name=='mission16':
            phase=lib.plant_get(9)
            if phase==6 and last_phase!=6:
                mission_turns.append(lib.plant_float(15))
                # Translation must finish before changing the work orientation.
                target={1:(350,1200),3:(1200,350),4:(1200,2050),6:(2050,1200),
                        8:(1200,350),9:(1200,2050),11:(2050,1200),15:(150,150)}[index]
                stop_error=math.hypot(lib.plant_float(3)-target[0],lib.plant_float(4)-target[1])
                assert stop_error<=56, (index,stop_error)
            assert phase!=1, 'unnecessary return-to-travel-heading turn'
            last_phase=phase
        if state == 6:
            raise AssertionError(f'{name}: FAULT route={lib.plant_get(2)} chassis={lib.plant_get(3)} '
                                 f'point={index} node={lib.plant_get(8)} remaining={lib.plant_float(7)}')
        if name == 'corner':
            x, y = lib.plant_float(0), lib.plant_float(1)

            def line_distance(ax, ay, bx, by):
                t = max(0, min(1, ((x-ax)*(bx-ax)+(y-ay)*(by-ay))/((bx-ax)**2+(by-ay)**2)))
                return ((x-ax-t*(bx-ax))**2+(y-ay-t*(by-ay))**2)**0.5

            max_corridor = max(max_corridor, min(line_distance(0, 0, 500, 0),
                               line_distance(500, 0, 500, 500), line_distance(500, 500, 1000, 500)))
        if index != previous_index:
            if previous_index not in expected and state == 2:
                transitions.append((previous_index, lib.plant_float(2)))
                # Never re-prepare or send FE at a pass point in a fixed-heading batch.
                if name not in ('heading_change','mission16'):
                    assert lib.plant_get(4) == batch_preparation_stops, (name, 'stop at pass point')
                    if name != 'reverse':
                        assert lib.plant_float(2) > 0.5, (name, 'zero speed at pass point')
            previous_index = index
        if state == 3:
            stations.append(index)
            if name=='mission16':
                want={1:180,3:0,4:180,6:90,8:0,9:180,11:90,15:90}[index]
                error=(lib.plant_float(13)-want+180)%360-180
                assert abs(error)<=1.5,(index,want,lib.plant_float(13))
                assert abs((lib.plant_float(12)-want+180)%360-180)<=1.5
                # Independent simulated world pose, not the firmware estimate.
                assert abs(lib.plant_float(16)-lib.plant_float(3))<35
                assert abs(lib.plant_float(17)-lib.plant_float(4))<35
            assert abs(lib.plant_float(9)) <= 1.1 and abs(lib.plant_float(10)) <= 1.1
            lib.plant_step(2000)
            assert lib.plant_get(0) == 3, 'work gate released without completion'
            send(P.WORK_DONE, struct.pack('<IHBB', route_id, index, 1, 0))
            # The next batch sends four preparation stops after the work gate.
            lib.plant_step(100)
            batch_preparation_stops = lib.plant_get(4)
            previous_index = lib.plant_get(1)
        if lib.plant_get(0) == 4:
            break
    assert lib.plant_get(0) == 4, (name, 'timeout', lib.plant_get(1), lib.plant_float(7))
    assert stations == expected, (name, stations)
    assert lib.plant_get(7) == point_count and lib.plant_get(6) == len(expected)
    if name not in ('heading_change','mission16'):
        batches = 2 if name == 'work_boundary' else (1 if name == 'pass_end' else len(expected))
        assert lib.plant_get(5) == batches, (name, 'extra stop/completed action', lib.plant_get(5))
    assert lib.plant_get(13) <= 120 and not lib.plant_get(16)
    if name in ('optimized16','mission16'):
        assert math.hypot(lib.plant_float(3)-150,lib.plant_float(4)-150) <= 56
    if name=='mission16':
        assert len(mission_turns)==7,mission_turns
        assert lib.plant_get(5)==15,lib.plant_get(5)
        print('mission work turns:',mission_turns)
    if name == 'straight':
        assert 30 < transitions[0][1] <= straight_limit == 40 and transitions[1][1] > 5, transitions
        assert abs(lib.plant_float(4)-1050) <= 6  # Last segment is 120 mm.
    if name == 'pass_end':
        assert abs(lib.plant_float(0)-450) <= 6 and abs(lib.plant_float(3)-450) <= 6
    if name == 'reverse':
        assert abs(lib.plant_float(0)-50) <= 6 and abs(lib.plant_float(3)-50) <= 6
    if name == 'calibration':
        assert abs(lib.plant_float(3)-450) <= 6 and abs(lib.plant_float(4)-500) <= 6
        assert abs(lib.plant_float(0)-495) <= 8 and abs(lib.plant_float(1)-450) <= 8
    if name == 'yaw_correction':
        assert abs(lib.plant_float(8)) <= 1.01
    if name == 'corner':
        assert max_corridor < 10, max_corridor
        print(f'corner: simulated maximum polyline deviation {max_corridor:.2f}mm')
    print(f'{name}: PASS, waits={len(stations)}, completed actions={lib.plant_get(5)}, '
          f'simulated time={lib.plant_get(10)/1000:.2f}s, pass speeds={transitions}')


if __name__ == '__main__':
    if len(sys.argv) > 1:
        run(sys.argv[1])
    else:
        for case in (*MAP_HOLD_CASES, 'straight', 'corner', 'reverse', 'duplicate', 'shortfast', 'optimized16',
                     'stop', 'imu_lost', 'imu_recovered', 'feedback_lost', 'yaw_correction', 'calibration', 'heading_change',
                     'work_boundary', 'pass_end', 'shortcorner','mission16','work_turn_stop','work_turn_imu',
                     'work_fine_tune','work_fine_tune_xy'):
            subprocess.run([sys.executable, __file__, case], check=True)
