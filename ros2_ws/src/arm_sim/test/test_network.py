"""Checks the running program over UDP, with packets built from docs/arm_interface.md alone."""

import json
import os
import socket
import struct
import subprocess
import time
import zlib

import pytest

ARM_PORT, STATE_PORT, SCENE_PORT = 45600, 45601, 45602
STATE = struct.Struct("<4sHHIIIQ7d7d7dd")
IDLE, RUNNING, STOPPED = 0, 1, 2


def command(sequence, torque=(0.0,) * 7, width=0.08):
    body = struct.pack("<4sHHI7dd", b"ARM1", 1, 1, sequence, *torque, width)
    return body + struct.pack("<I", zlib.crc32(body))


def read_state(sock):
    packet = sock.recv(2048)
    assert len(packet) == 208
    assert struct.unpack("<I", packet[-4:])[0] == zlib.crc32(packet[:-4])
    values = STATE.unpack(packet[:-4])
    assert values[:3] == (b"ARM1", 1, 2)
    return {"sequence": values[3], "last_command": values[4], "mode": values[5]}


def listen(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(5)
    return sock


@pytest.fixture
def start():
    programs = []

    def run(*options):
        ports = ["--port", ARM_PORT, "--state-port", STATE_PORT, "--scene-port", SCENE_PORT]
        programs.append(
            subprocess.Popen([os.environ["ARM_SIM"], *map(str, ports), *map(str, options)])
        )
        return programs[-1]

    yield run
    for program in programs:
        program.terminate()
        assert program.wait(timeout=5) == 0


def test_runs_then_stops_when_commands_end(start):
    with listen(STATE_PORT) as sock:
        start()
        assert read_state(sock)["mode"] == IDLE
        for sequence in range(1, 101):
            sock.sendto(command(sequence), ("127.0.0.1", ARM_PORT))
            state = read_state(sock)
        assert state["mode"] == RUNNING
        assert state["last_command"] > 90
        for _ in range(60):
            state = read_state(sock)
        assert state["mode"] == STOPPED


def test_sends_state_at_500_hz(start):
    with listen(STATE_PORT) as sock:
        start()
        first = read_state(sock)["sequence"]
        began = time.monotonic()
        for _ in range(1000):
            last = read_state(sock)["sequence"]
        seconds = time.monotonic() - began
    assert last - first == 1000
    assert seconds == pytest.approx(2.0, abs=0.1)


def test_loses_packets_when_asked(start):
    with listen(STATE_PORT) as sock:
        start("--loss", 0.2)
        first = read_state(sock)["sequence"]
        for _ in range(800):
            last = read_state(sock)["sequence"]
    assert last - first == pytest.approx(1000, abs=60)


def test_reports_object_positions(start):
    with listen(SCENE_PORT) as sock:
        start("--shuffle", 3)
        objects = json.loads(sock.recv(4096))["objects"]
    assert set(objects) == {
        "red parcel", "green parcel", "white parcel", "blue tray", "yellow tray", "grey tray",
    }
    assert objects["blue tray"][:2] == [0.45, 0.35]


def test_rejects_unknown_option():
    result = subprocess.run([os.environ["ARM_SIM"], "--speed", "3"], capture_output=True)
    assert result.returncode == 2
    assert b"Unknown option: --speed" in result.stderr
