#!/usr/bin/env python3
"""ESP32 protocol v2 engine. See the package README for wiring and clock semantics."""
import binascii
import csv
from collections import deque
import secrets
import sys
import time


class SyncError(RuntimeError):
    pass


def encode(payload):
    data = payload.encode('ascii')
    return data + f'*{binascii.crc_hqx(data, 0xFFFF):04X}\n'.encode('ascii')


def decode(raw):
    data, checksum = raw.rstrip(b'\r\n').rsplit(b'*', 1)
    if len(checksum) != 4 or int(checksum, 16) != binascii.crc_hqx(data, 0xFFFF):
        raise ValueError('bad CRC')
    return data.decode('ascii').split(',')


FAULTS = {
    '1': 'ESP32 event queue overflow', '2': 'ESP32 heartbeat timeout',
    '3': 'scheduled start outside allowed range', '4': 'ESP32 timer failure',
    '5': 'epoch rejected; flash mid360_flir_clock.ino protocol v2',
    '6': 'GPRMC late or UART write failed',
    '7': 'ESP32 timer deadline missed; pulse clock stopped',
    '8': 'ESP32 core affinity mismatch; pulse clock stopped',
}


class Link:
    def __init__(self, serial_port):
        self.serial = serial_port
        self.buffer = bytearray()
        self.lines = deque()
        self.bad_lines = 0

    def send(self, payload):
        packet = encode(payload)
        if self.serial.write(packet) != len(packet):
            raise SyncError('Short serial write')

    def receive(self):
        if not self.lines:
            chunk = self.serial.read(max(1, min(self.serial.in_waiting, 4096)))
            self.buffer.extend(chunk)
            while b'\n' in self.buffer:
                raw, _, remaining = self.buffer.partition(b'\n')
                self.buffer = bytearray(remaining)
                self.lines.append(bytes(raw))
            if len(self.buffer) > 4096:
                raise SyncError('Serial stream has no line delimiters')
        while self.lines:
            try:
                return decode(self.lines.popleft())
            except (ValueError, UnicodeError):
                self.bad_lines += 1
                if self.bad_lines <= 3:
                    print('Ignoring boot noise or invalid serial CRC.', file=sys.stderr)
        return None

    def wait_for(self, predicate, timeout=1.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            message = self.receive()
            if not message:
                continue
            check_fault(message)
            if predicate(message):
                return message
        raise SyncError('No expected ESP32 reply; check port, firmware and USB connection')


def check_fault(message):
    if message[0] == 'F':
        code = message[1] if len(message) > 1 else '?'
        raise SyncError(f'Firmware F,{code}: {FAULTS.get(code, "unknown fault")}')
    if message[0] == 'HELLO' and message != ['HELLO', '2', '10']:
        raise SyncError('Firmware protocol mismatch: requires HELLO,2,10')


def stop_clock(link, timeout=1.0):
    """Confirm X even if a previously queued F/P/T message arrives first."""
    link.send('X')
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if link.receive() == ['X']:
            return
    raise SyncError('No ESP32 X acknowledgement; heartbeat watchdog is the fallback')


def estimate_offset(link, samples=12, should_stop=lambda: False):
    """Return ESP_us - host_monotonic_us, best adjusted RTT in microseconds."""
    best = None
    for query in range(samples):
        if should_stop():
            return best if best is not None else (0., 0.)
        before = time.monotonic_ns() / 1000
        link.send(f'Q,{query}')
        reply = link.wait_for(lambda m: len(m) == 4 and m[:2] == ['R', str(query)])
        after = time.monotonic_ns() / 1000
        rx, tx = map(int, reply[2:])
        if tx < rx:
            raise SyncError('Invalid ESP32 Q/R clock sample')
        rtt = (after - before) - (tx - rx)
        if rtt < 0:
            continue
        offset = (rx + tx - before - after) / 2
        if best is None or rtt < best[1]:
            best = offset, rtt
    if best is None or best[1] > 100000:
        raise SyncError('USB timing exchange too slow; retry with a healthy serial link')
    return best


def schedule(offset):
    # Bracket wall-clock read with monotonic reads to tie the two domains.
    m1 = time.monotonic_ns()
    wall = time.time_ns()
    m2 = time.monotonic_ns()
    epoch = (wall + 999999999) // 1000000000 + 2
    if not 946684800 <= epoch <= 4102444799:
        raise SyncError('PC date must be within 2000..2099')
    target_mono_ns = (m1 + m2) // 2 + epoch * 1000000000 - wall
    target_esp_us = round(target_mono_ns / 1000 + offset)
    return epoch, target_esp_us, target_mono_ns / 1e9


class EventClock:
    """Validate the stream and map trigger edges to each labelled PPS second."""
    def __init__(self, session, epoch):
        self.session = session
        self.epoch = epoch
        self.next_index = {'P': 0, 'T': 0}
        self.pps = None
        self.last_us = None

    def accept(self, fields):
        if len(fields) != 5 or fields[0] not in ('P', 'T'):
            raise SyncError('Malformed event')
        kind = fields[0]
        session, index, second, us = map(int, fields[1:])
        if session != self.session:
            raise SyncError('Unexpected session in event stream')
        if index != self.next_index[kind] or min(index, second, us) < 0:
            raise SyncError(f'Missing/duplicate {kind} event: expected {self.next_index[kind]}, got {index}')
        if self.last_us is not None and us < self.last_us:
            raise SyncError('ESP32 event clock moved backward')
        if second != (index if kind == 'P' else index // 10):
            raise SyncError('Event second/frame counter mismatch')
        if kind == 'P':
            self.pps = second, us
        if self.pps is None or self.pps[0] != second:
            raise SyncError('Trigger received without its PPS anchor')
        delta = us - self.pps[1]
        if delta < 0 or delta >= 1000000:
            raise SyncError('Trigger outside its PPS second; inspect firmware timing')
        self.next_index[kind] += 1
        self.last_us = us
        timestamp_ns = (self.epoch + second) * 1000000000 + delta * 1000
        return [kind, session, index, second, us, timestamp_ns]


def run(link, output, duration=None, on_event=None, on_status=None, should_stop=lambda: False, before_arm=None):
    # Opening a USB serial port may reset ESP32. Allow it to boot.
    boot_end = time.monotonic() + 2.5
    while time.monotonic() < boot_end:
        if should_stop():
            return
        message = link.receive()
        if message and message[0] == 'HELLO':
            check_fault(message)
    link.send('X')
    link.wait_for(lambda m: m == ['X'])
    offset, rtt = estimate_offset(link, should_stop=should_stop)
    if should_stop():
        return
    if before_arm:
        before_arm(offset, rtt)
    if should_stop():
        return
    epoch, target, target_mono = schedule(offset)
    session = secrets.randbelow(0xFFFFFFFF) + 1
    writer = csv.writer(output)
    writer.writerow(['kind', 'session', 'index', 'second_index', 'esp_us',
                     'estimated_sensor_timestamp_ns', 'host_receive_unix_ns',
                     'epoch_seconds', 'scheduled_start_esp_us', 'best_q_rtt_us'])
    output.flush()
    link.send(f'A,{session},{target},{epoch}')
    link.wait_for(lambda m: m == ['A', str(session), str(target)])
    link.send(f'K,{session}')
    if on_status:
        on_status({'state': 'armed', 'session': session, 'epoch_seconds': epoch,
                   'target_esp_us': target, 'best_q_rtt_us': rtt})
    clock = EventClock(session, epoch)
    next_keep = time.monotonic() + 1.0
    last_event = None
    last_flush = time.monotonic()
    while not should_stop():
        now = time.monotonic()
        if duration is not None and now >= target_mono + duration:
            break
        if now >= next_keep:
            link.send(f'K,{session}')
            next_keep = now + 1.0
        if last_event is None and now > target_mono + 2.0:
            raise SyncError('No first PPS received')
        if last_event is not None and now - last_event > 2.0:
            raise SyncError('Event stream stopped')
        message = link.receive()
        if message:
            check_fault(message)
            if message[0] == 'HELLO':
                raise SyncError('ESP32 rebooted during acquisition')
            if message[0] in ('P', 'T'):
                row = clock.accept(message)
                received_ns = time.time_ns()
                writer.writerow(row + [received_ns, epoch, target, f'{rtt:.3f}'])
                if on_event:
                    on_event(row, received_ns)
                last_event = time.monotonic()
        if now - last_flush >= 1.0:
            output.flush()
            last_flush = now
    output.flush()

