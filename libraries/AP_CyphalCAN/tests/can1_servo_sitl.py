#!/usr/bin/env python3
"""Check real SITL servo routing alongside CAN1 DroneCAN and CAN2 ESCs.

AP_FLAKE8_CLEAN
"""

import argparse
import binascii
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import tempfile
import time

from pymavlink import DFReader


def can_packet(frame_id, data):
    body = struct.pack('<HI', 0, frame_id) + data
    return struct.pack('<HH', 0x2934, binascii.crc_hqx(body, 0xFFFF)) + body


def check(binary, calibrated, auxiliary=True, available=True, preset=None):
    with tempfile.TemporaryDirectory(prefix='cyphal-can1-') as directory:
        defaults = Path(directory) / 'test.parm'
        parameters = '''Q_ENABLE 1
Q_FRAME_CLASS 3
Q_FRAME_TYPE 15
Q_TILT_ENABLE 1
Q_TILT_MASK 15
SERVO1_FUNCTION 41
SERVO2_FUNCTION 41
SERVO3_FUNCTION 41
SERVO4_FUNCTION 41
CAN_P1_DRIVER 1
CAN_D1_PROTOCOL 1
CAN_P1_BITRATE 1000000
CAN_P2_DRIVER 2
CAN_D2_PROTOCOL 15
CAN_P2_BITRATE 500000
CAN_D2_CY_ESC_BM 255
CAN_D2_CY_S_BM 15
LOG_DISARMED 1
LOG_BACKEND_TYPE 1
BRD_SAFETY_DEFLT 0
''' + 'CAN_D1_PROTOCOL2 %u\nCAN_D2_CY_S_AUX %u\n' % (15 if available else 0, auxiliary)
        if preset is not None:
            parameters += preset.read_text()
        defaults.write_text(parameters + '\nCAN_D2_CY_S_CAL %u\n' % calibrated)
        sockets = []
        process = None
        try:
            for bus in range(2):
                can_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
                sockets.append(can_socket)
                can_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                can_socket.bind(('', 57982))
                can_socket.setsockopt(socket.IPPROTO_IP, 49, 0)  # Linux IP_MULTICAST_ALL
                can_socket.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                      socket.inet_aton('239.65.82.%u' % bus) + socket.inet_aton('127.0.0.1'))
                can_socket.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton('127.0.0.1'))
            env = dict(os.environ, SITL_CAN_MCAST_PORT='57982', SITL_MULTICAST_IF_ADDR='127.0.0.1')
            with (Path(directory) / 'sitl.log').open('w') as log:
                process = subprocess.Popen(
                    [str(binary), '--model', 'quadplane', '--speedup', '1', '--wipe', '--defaults', str(defaults),
                     '--serial0', 'tcp:5790', '--home', '-35.362938,149.165085,584,353'],
                    cwd=directory, env=env, stdout=log, stderr=subprocess.STDOUT)
                reads = [set(), set()]
                positions = [set(), set()]
                esc_groups = [set(), set()]
                dronecan_seen = False
                deadline = time.monotonic() + 12
                while time.monotonic() < deadline:
                    assert process.poll() is None, (Path(directory) / 'sitl.log').read_text()
                    for can_socket in select.select(sockets, [], [], 0.1)[0]:
                        bus = sockets.index(can_socket)
                        packet = can_socket.recv(74)
                        if len(packet) < 10:
                            continue
                        magic, crc, flags, frame_id = struct.unpack_from('<HHHI', packet)
                        if magic != 0x2934 or flags or binascii.crc_hqx(packet[4:], 0xFFFF) != crc:
                            continue
                        data = packet[10:]
                        if frame_id & 0x80000000:
                            if bus == 0:
                                dronecan_seen = True
                            subject = (frame_id >> 8) & 0x1FFF
                            if subject in (6152, 6153):
                                esc_groups[bus].add(subject)
                                assert data[:7] == bytes(7), 'Nonzero disarmed ESC throttle'
                            continue
                        if not 0x601 <= frame_id <= 0x604 or len(data) != 8:
                            continue
                        node = frame_id - 0x600
                        if data[:4] == b'\x22\x03\x60\x00':
                            positions[bus].add(node)
                        if data[:4] not in (b'\x40\x02\x60\x00', b'\x40\x05\x60\x00'):
                            continue
                        reads[bus].add((node, data[1]))
                        reply = (b'\x4B\x02\x60\x00' + struct.pack('<h', node * 100) + bytes(2)
                                 if data[1] == 2 else b'\x43\x05\x60\x00\x64\x00\x19\x00')
                        can_socket.sendto(can_packet(0x580 + node, reply), ('239.65.82.%u' % bus, 57982))
                        # A low-voltage alarm on the other bus must not contaminate servo state.
                        sockets[1 - bus].sendto(can_packet(0x380 + node, b'\x0A\x02\x00\x00'),
                                                ('239.65.82.%u' % (1 - bus), 57982))
                servo_bus = 0 if auxiliary else 1
                expected_reads = {(node, kind) for node in range(1, 5) for kind in (2, 5)} if available else set()
                assert reads[servo_bus] == expected_reads, ('Missing servo polls', reads)
                assert not reads[1 - servo_bus], ('Servo polls on wrong bus', reads)
                assert positions[servo_bus] == (set(range(1, 5)) if calibrated and available else set()), positions
                assert not positions[1 - servo_bus], positions
                assert esc_groups == [set(), {6152, 6153}], esc_groups
                assert dronecan_seen, 'DroneCAN traffic missing from CAN1'
                process.terminate()
                process.wait(timeout=5)
                states = {}
                for logfile in (Path(directory) / 'logs').glob('*.BIN'):
                    reader = DFReader.DFReader_binary(str(logfile))
                    while True:
                        message = reader.recv_match(type='CSRV')
                        if message is None:
                            break
                        assert message.Flags & 8 == 0, message
                        if available:
                            assert message.TxFail == 0, message
                            if message.Flags & 6 == 6:
                                states[message.Node] = message
                        else:
                            assert message.Flags & 6 == 0, message
                assert set(states) == ({1, 2, 3, 4} if available else set()), 'Missing CSRV feedback logs'
                for node, state in states.items():
                    assert state.Pos == node * 100 and state.Flags & 6 == 6, state
                    assert state.Flags & 8 == 0 and state.TxFail == 0, state
                print('PASS: S_AUX=%u S_CAL=%u available=%u, servo bus CAN%u, CAN2 ESCs and CAN1 DroneCAN' %
                      (auxiliary, calibrated, available, servo_bus + 1))
        finally:
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
            for can_socket in sockets:
                can_socket.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path,
                        default=Path(__file__).resolve().parents[3] / 'build/sitl/bin/arduplane')
    parser.add_argument('--preset', type=Path, help='Check the CAN2 migration preset in read-only and calibrated modes')
    args = parser.parse_args()
    if args.preset is not None:
        for calibrated in (False, True):
            check(args.binary.resolve(), calibrated, auxiliary=False, available=True, preset=args.preset)
    else:
        for auxiliary, calibrated in ((True, False), (True, True), (False, True)):
            check(args.binary.resolve(), calibrated, auxiliary)
        check(args.binary.resolve(), True, available=False)
