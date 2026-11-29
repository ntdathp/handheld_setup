"""Exercise OS signal cleanup against a serial ESP32 emulator, without hardware."""
import errno
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import threading
import time

import pytest

pytest.importorskip('rclpy')
from livox_flir_sync.protocol import decode, encode


class SerialESP:
    def __init__(self, master):
        self.master = master
        self.started = time.monotonic_ns()
        self.closed = threading.Event()
        self.stopping = threading.Event()
        self.armed = False
        self.frame = 0
        self.stop_acknowledged = False
        self.error = None
        self.thread = threading.Thread(target=self.serve)

    def us(self):
        return (time.monotonic_ns() - self.started) // 1000

    def reply(self, value):
        os.write(self.master, encode(value))

    def serve(self):
        buffer = bytearray()
        stop_at = None
        try:
            while not self.closed.is_set():
                if stop_at is not None and time.monotonic() >= stop_at:
                    self.reply('X')
                    self.stop_acknowledged = True
                    stop_at = None
                if self.armed:
                    while self.target + self.frame * 100000 <= self.us():
                        second = self.frame // 10
                        edge = self.target + self.frame * 100000
                        if self.frame % 10 == 0:
                            self.reply(f'P,{self.session},{second},{second},{edge}')
                        self.reply(f'T,{self.session},{self.frame},{second},{edge}')
                        self.frame += 1
                if not select.select([self.master], [], [], .005)[0]:
                    continue
                try:
                    buffer.extend(os.read(self.master, 4096))
                except OSError as exc:
                    if exc.errno == errno.EIO:  # Slave opens after the process starts.
                        time.sleep(.005)
                        continue
                    raise
                while b'\n' in buffer:
                    packet, _, buffer = buffer.partition(b'\n')
                    fields = decode(packet)
                    if fields[0] == 'X':
                        if self.armed:
                            self.armed = False
                            # Keep close()/join() waiting while a second signal arrives.
                            stop_at = time.monotonic() + .2
                            self.stopping.set()
                        else:
                            self.reply('X')
                    elif fields[0] == 'Q':
                        now = self.us()
                        self.reply(f'R,{fields[1]},{now},{now}')
                    elif fields[0] == 'A':
                        assert len(fields) == 4
                        self.session, self.target = map(int, fields[1:3])
                        self.armed = True
                        self.reply(','.join(fields[:3]))
                    elif fields[0] != 'K':
                        raise AssertionError(f'Unexpected command: {fields}')
        except BaseException as exc:
            self.error = exc


@pytest.mark.parametrize('first_signal', [signal.SIGINT, signal.SIGTERM])
def test_repeated_signals_wait_for_serial_stop_ack(tmp_path, first_signal):
    master, slave = pty.openpty()
    emulator = SerialESP(master)
    process = None
    log = tmp_path / 'node.log'
    source = str(Path(__file__).resolve().parents[1])
    environment = dict(os.environ)
    environment['PYTHONPATH'] = source + os.pathsep + environment.get('PYTHONPATH', '')
    environment['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    try:
        with log.open('w') as output:
            process = subprocess.Popen([
                sys.executable, '-u', '-c',
                'from livox_flir_sync.sync_node import main; main()',
                '--ros-args', '-p', f'port:={os.ttyname(slave)}',
                '-p', f'log_directory:={tmp_path / "csv"}',
            ], stdout=output, stderr=subprocess.STDOUT, env=environment)
            emulator.thread.start()
            deadline = time.monotonic() + 12
            while emulator.frame < 2 and time.monotonic() < deadline:
                assert process.poll() is None, log.read_text()
                assert emulator.error is None, str(emulator.error)
                time.sleep(.01)
            assert emulator.frame >= 2, log.read_text()
            process.send_signal(first_signal)
            assert emulator.stopping.wait(timeout=2), log.read_text()
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=5) == 0, log.read_text()
        assert emulator.stop_acknowledged
        assert not emulator.armed
        text = log.read_text()
        assert '"state":"armed"' in text
        assert '"state":"stopped","stop_acknowledged":true' in text
        assert 'Traceback' not in text
        csvs = list((tmp_path / 'csv').glob('*.csv'))
        assert len(csvs) == 1 and len(csvs[0].read_text().splitlines()) >= 3
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait(timeout=5)
        emulator.closed.set()
        if emulator.thread.is_alive():
            emulator.thread.join(timeout=2)
        os.close(master)
        os.close(slave)
