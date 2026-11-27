import os
import struct

from camsense_x1_ros2.protocol import (FRAME_LEN, HEADER, FrameParser, Revolution,
                                       RevolutionAssembler, bin_revolution,
                                       decode_frame)

DATA = os.path.join(os.path.dirname(__file__), 'data', 'x1_capture_4k.bin')


def _capture():
    with open(DATA, 'rb') as f:
        return f.read()


def test_real_capture_decodes():
    parser = FrameParser()
    frames = parser.feed(_capture())
    assert len(frames) >= 100
    assert parser.stats.rejected == 0
    for fr in frames:
        assert 5.0 < fr.speed_hz < 7.0
        assert 0.0 < fr.span_deg < 10.0
        assert all(d < 12000 for d in fr.distances_mm)


def test_known_frame_values():
    frames = FrameParser().feed(_capture())
    match = [f for f in frames if abs(f.start_deg - 265.31) < 0.01]
    if match:
        f = match[0]
        assert abs(f.end_deg - 272.34) < 0.01
        assert f.distances_mm[0] == 410


def test_byte_by_byte_gives_same_frames():
    data = _capture()
    whole = FrameParser().feed(data)
    p = FrameParser()
    pieces = []
    for i in range(0, len(data), 7):
        pieces.extend(p.feed(data[i:i + 7]))
    assert [f.start_deg for f in pieces] == [f.start_deg for f in whole]


def test_false_header_is_rejected_and_resynced():
    good = FrameParser().feed(_capture())
    assert good
    junk = HEADER + bytes(FRAME_LEN - len(HEADER))
    p = FrameParser()
    out = p.feed(junk + _capture())
    assert p.stats.rejected >= 1
    assert len(out) == len(good)


def test_decode_rejects_bad_speed():
    frames = FrameParser().feed(_capture())
    raw = bytearray(_capture()[_capture().find(HEADER):][:FRAME_LEN])
    assert decode_frame(bytes(raw)) is not None
    struct.pack_into('<H', raw, 4, 0)
    assert decode_frame(bytes(raw)) is None
    assert frames


def test_point_angles_span_start_to_end():
    f = FrameParser().feed(_capture())[0]
    a = f.point_angles_deg()
    assert len(a) == 8
    assert abs(a[0] - f.start_deg) < 1e-9
    assert abs(a[-1] - f.end_deg) < 1e-6 or abs(abs(a[-1] - f.end_deg) - 360) < 1e-6


def test_revolution_assembly():
    asm = RevolutionAssembler()
    revs = []
    for fr in FrameParser().feed(_capture()):
        r = asm.add(fr)
        if r is not None:
            revs.append(r)
    for r in revs:
        assert 300 < len(r.angles_deg) < 460
        assert 5.0 < r.speed_hz < 7.0


def test_binning():
    rev = Revolution(angles_deg=[0.0, 90.0, 90.2, 180.0, 270.0],
                     distances_mm=[1000, 2000, 1500, 0, 3000],
                     qualities=[10, 20, 30, 40, 50], speeds_hz=[6.0])
    r, q = bin_revolution(rev, 360)
    assert r[180] == 1.0
    assert r[270] == 1.5 and q[270] == 30.0
    assert r[0] == float('inf')
    assert r[90] == 3.0
    r2, _ = bin_revolution(rev, 360, reverse=True)
    assert r2[270] == 3.0
    r3, _ = bin_revolution(rev, 360, angle_offset_deg=10.0)
    assert r3[190] == 1.0
    r4, _ = bin_revolution(rev, 360, range_max_m=2.5)
    assert r4[90] == float('inf')
