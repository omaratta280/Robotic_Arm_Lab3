"""Compile the REAL Arduino sketch for the PC with g++ and test its serial protocol.

    python3 -m pytest -q tools/test_firmware_host.py

The Arduino core and Servo library are replaced by tools/firmware_host/*.h stand-ins:
Serial <- stdin, Serial.print -> stdout, Servo.write -> stderr ("SERVO D9 90").
This checks parsing of the 4-value line, validation, clamping, replies and the HOME position.
It does NOT replace compiling for the AVR (Arduino IDE) or testing real servos.
"""
import os
import shutil
import subprocess
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SKETCH = os.path.join(ROOT, 'firmware', 'arm_servo_firmware', 'arm_servo_firmware.ino')
HOST = os.path.join(HERE, 'firmware_host')
BIN = os.path.join(HOST, 'fw_host')


@pytest.fixture(scope='module')
def firmware():
    if not shutil.which('g++'):
        pytest.skip('g++ not installed')
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', os.path.join(HOST, 'include'),
                    f'-DFIRMWARE_PATH="{SKETCH}"', os.path.join(HOST, 'main_host.cpp'), '-o', BIN],
                   check=True)
    yield BIN
    os.remove(BIN)


def run(binary, chunks):
    """chunks: list of bytes or float (sleep seconds). Returns (stdout lines, servo writes)."""
    p = subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         stderr=subprocess.PIPE)
    for c in chunks:
        if isinstance(c, float):
            p.stdin.flush()
            time.sleep(c)
        else:
            p.stdin.write(c)
    out, err = p.communicate(timeout=10)
    servo = [tuple(l.split()[1:]) for l in err.decode().splitlines() if l.startswith('SERVO')]
    return out.decode().splitlines(), [(pin, int(a)) for pin, a in servo]


HOME = [('D9', 90), ('D10', 90), ('D11', 30), ('D12', 30)]


def test_boot_message_and_home(firmware):
    out, servo = run(firmware, [])
    assert out[0] == 'READY arm_servo_firmware 115200 D9,D10,D11,D12'
    assert servo == HOME


def test_valid_command_moves_all_four_servos(firmware):
    out, servo = run(firmware, [b'45,120,60,150\n'])
    assert out[1] == 'OK 45,120,60,150'
    assert servo[4:] == [('D9', 45), ('D10', 120), ('D11', 60), ('D12', 150)]


def test_crlf_and_spaces_tolerated(firmware):
    out, _ = run(firmware, [b'100,80,30,30\r\n', b'95,85,40,50 \n'])
    assert out[1:] == ['OK 100,80,30,30', 'OK 95,85,40,50']


def test_clamping_to_safe_limits(firmware):
    out, servo = run(firmware, [b'0,200,-5,999999\n'])
    assert out[1:] == ['OK 10,170,10,170']
    assert all(10 <= a <= 170 for _p, a in servo)


@pytest.mark.parametrize('bad', [b'abc\n', b'30\n', b'30,40\n', b'30,40,50\n', b'30,40,50,\n',
                                 b'30,40,50,60,70\n', b',40,50,60\n', b'30;40;50;60\n',
                                 b'30,40,x,60\n'])
def test_bad_lines_rejected_without_motion(firmware, bad):
    out, servo = run(firmware, [bad])
    assert out[1].startswith('ERR format')
    assert servo == HOME                    # only the HOME writes from setup()


def test_too_long_line_rejected(firmware):
    out, servo = run(firmware, [b'1' * 60 + b',2,3,4\n', b'60,60,60,60\n'])
    assert out[1] == 'ERR too long' and out[2] == 'OK 60,60,60,60'
    assert servo[4:] == [('D9', 60), ('D10', 60), ('D11', 60), ('D12', 60)]


def test_empty_line_ignored(firmware):
    out, _ = run(firmware, [b'\n', b'70,70,70,70\n'])
    assert out[1:] == ['OK 70,70,70,70']


def test_stale_partial_line_discarded(firmware):
    # "12" then silence > LINE_TIMEOUT_MS (500 ms): the fragment must not merge with the next line
    out, _ = run(firmware, [b'12', 0.8, b'80,81,82,83\n'])
    assert out[1:] == ['OK 80,81,82,83']


def test_stream_of_bridge_commands(firmware):
    lines = [f'{90 + i},{90 - i},{30 + i},{30 + 2 * i}\n'.encode() for i in range(0, 50)]
    out, servo = run(firmware, lines)
    assert len(out) == 51 and out[-1] == 'OK 139,41,79,128'
    assert servo[-4:] == [('D9', 139), ('D10', 41), ('D11', 79), ('D12', 128)]


def test_embedded_nul_and_overflow_rejected(firmware):
    out,servo=run(firmware,[b'90,90,30,30\x00junk\n', b'99999999999999999999999999,1,2,3\n'])
    assert all(line.startswith('ERR') for line in out[1:]) and servo==HOME
