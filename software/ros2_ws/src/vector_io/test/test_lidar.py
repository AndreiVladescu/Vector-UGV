import math

from vector_io import lidar


def test_packet_roundtrip():
    p = lidar.packet(300, 0, [1.0, 0.0, 2.5, 0.2])
    assert len(p) == lidar.LEN
    rpm, pts = lidar.parse(p)
    assert rpm == 300
    assert [a for a, _, _ in pts] == [0, 1, 2, 3]
    assert [r for _, r, _ in pts] == [1.0, 0.0, 2.5, 0.2]  # invalid reads as 0
    bad = bytearray(p)
    bad[6] ^= 1
    assert lidar.parse(bytes(bad)) is None
    assert lidar.parse(b'\xfa\x10' + p[2:]) is None  # index out of range


def test_same_check_value_as_the_firmware():
    # firmware/io-node/test/test_io.c checks the same packet
    p = bytearray(22)
    p[0], p[1] = 0xFA, 0xA0
    p[2], p[3] = (300 * 64) & 0xFF, (300 * 64) >> 8
    for i in range(4):
        p[4 + 4 * i], p[5 + 4 * i], p[6 + 4 * i] = 1000 & 0xFF, (1000 >> 8) & 0x3F, 100
    assert lidar.checksum(p) == 0x3063


def feed_turn(t, ranges_at, rpm=300):
    out = []
    for i in range(90):
        r = t.feed(lidar.packet(rpm, i, [ranges_at(4 * i + j) for j in range(4)]))
        if r:
            out.append(r)
    return out


def test_turns():
    t = lidar.Turns()
    wall = lambda a: 2.0 if 30 <= a <= 60 else 0.0  # noqa: E731
    assert feed_turn(t, wall) == []
    turns = feed_turn(t, wall)
    assert len(turns) == 1
    ranges, intens, rpm = turns[0]
    assert rpm == 300 and len(ranges) == 360
    assert ranges[45] == 2.0 and ranges[30] == 2.0 and ranges[60] == 2.0
    assert math.isinf(ranges[61]) and math.isinf(ranges[315])
    assert intens[45] > 0


def test_clockwise_and_yaw():
    t = lidar.Turns(clockwise=True, yaw=math.radians(90))
    spot = lambda a: 1.5 if a == 10 else 0.0  # noqa: E731
    feed_turn(t, spot)
    ranges = feed_turn(t, spot)[0][0]
    assert ranges[80] == 1.5  # 10 degrees clockwise, turned by 90
    assert sum(1 for r in ranges if not math.isinf(r)) == 1


def test_out_of_range_dropped():
    t = lidar.Turns()
    feed_turn(t, lambda a: 0.1)
    assert all(math.isinf(r) for r in feed_turn(t, lambda a: 0.1)[0][0])


def test_ld_packet():
    p = lidar.ld_packet(600, 10.0, [1.0 + i / 100 for i in range(11)] + [0.0], step_deg=1.0)
    assert len(p) == lidar.LD_LEN
    rpm, pts = lidar.ld_parse(p)
    assert rpm == 600
    assert [round(a, 3) for a, _, _ in pts] == [10.0 + i for i in range(12)]
    assert pts[0][1] == 1.0 and pts[11][1] == 0.0
    bad = bytearray(p)
    bad[8] ^= 1
    assert lidar.ld_parse(bytes(bad)) is None
    # across 360: the end angle wraps, the points keep going
    _, pts = lidar.ld_parse(lidar.ld_packet(600, 355.0, [1.0] * 12, step_deg=1.0))
    assert [round(a, 3) for a, _, _ in pts][4:7] == [359.0, 0.0, 1.0]


def test_ld_same_check_value_as_the_firmware():
    # firmware/io-node/test/test_io.c checks the same packet
    import struct
    p = struct.pack('<BBHH', 0x54, 0x2C, 3600, 0)
    p += b''.join(struct.pack('<HB', 1000 + i, 200) for i in range(12)) + struct.pack('<HH', 1100, 1234)
    assert lidar.ld_crc8(p) == 0x34


def test_ld_turns():
    t = lidar.Turns(clockwise=True, range_max=12.0)
    spot = lambda a: 8.0 if 89.5 <= a <= 90.5 else 0.0  # noqa: E731
    out = []
    for k in range(2 * 38):
        start = (k * 9.6) % 360
        r = t.feed(lidar.ld_packet(600, start, [spot((start + 0.8 * j) % 360) for j in range(12)], step_deg=0.8))
        if r:
            out.append(r)
    assert len(out) >= 1
    ranges, _, rpm = out[-1]
    assert rpm == 600
    assert ranges[270] == 8.0  # 90 degrees clockwise is 270 counter-clockwise
    assert sum(1 for r in ranges if not math.isinf(r)) == 1
