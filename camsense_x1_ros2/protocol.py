from dataclasses import dataclass, field
import struct
from typing import List, Optional, Tuple

HEADER = b'\x55\xaa\x03\x08'
FRAME_LEN = 36
POINTS_PER_FRAME = 8
ANGLE_ZERO = 0xA000
ANGLE_SCALE = 64.0
SPEED_SCALE = 3840.0
MAX_SPAN_DEG = 20.0
MIN_HZ = 1.0
MAX_HZ = 20.0


@dataclass
class Frame:
    speed_hz: float
    start_deg: float
    end_deg: float
    distances_mm: List[int]
    qualities: List[int]

    @property
    def span_deg(self) -> float:
        return (self.end_deg - self.start_deg) % 360.0

    def point_angles_deg(self) -> List[float]:
        step = self.span_deg / (POINTS_PER_FRAME - 1)
        return [(self.start_deg + k * step) % 360.0 for k in range(POINTS_PER_FRAME)]


def _angle(raw: int) -> Optional[float]:
    deg = (raw - ANGLE_ZERO) / ANGLE_SCALE
    return deg if 0.0 <= deg < 360.0 else None


def decode_frame(buf: bytes) -> Optional[Frame]:
    if len(buf) < FRAME_LEN or buf[:4] != HEADER:
        return None
    speed_raw, start_raw = struct.unpack_from('<HH', buf, 4)
    end_raw = struct.unpack_from('<H', buf, 32)[0]
    start = _angle(start_raw)
    end = _angle(end_raw)
    speed_hz = speed_raw / SPEED_SCALE
    if start is None or end is None or not (MIN_HZ <= speed_hz <= MAX_HZ):
        return None
    span = (end - start) % 360.0
    if not (0.0 < span < MAX_SPAN_DEG):
        return None
    dists, quals = [], []
    for k in range(POINTS_PER_FRAME):
        d, q = struct.unpack_from('<HB', buf, 8 + 3 * k)
        dists.append(d)
        quals.append(q)
    return Frame(speed_hz, start, end, dists, quals)


@dataclass
class ParserStats:
    frames: int = 0
    rejected: int = 0
    skipped_bytes: int = 0


class FrameParser:

    def __init__(self) -> None:
        self._buf = bytearray()
        self.stats = ParserStats()

    def feed(self, data: bytes) -> List[Frame]:
        self._buf.extend(data)
        frames: List[Frame] = []
        while True:
            i = self._buf.find(HEADER)
            if i < 0:
                keep = len(HEADER) - 1
                if len(self._buf) > keep:
                    self.stats.skipped_bytes += len(self._buf) - keep
                    del self._buf[:-keep]
                break
            if i > 0:
                self.stats.skipped_bytes += i
                del self._buf[:i]
            if len(self._buf) < FRAME_LEN:
                break
            frame = decode_frame(bytes(self._buf[:FRAME_LEN]))
            if frame is None:
                self.stats.rejected += 1
                del self._buf[:1]
                continue
            self.stats.frames += 1
            frames.append(frame)
            del self._buf[:FRAME_LEN]
        return frames


@dataclass
class Revolution:

    angles_deg: List[float] = field(default_factory=list)
    distances_mm: List[int] = field(default_factory=list)
    qualities: List[int] = field(default_factory=list)
    speeds_hz: List[float] = field(default_factory=list)

    @property
    def speed_hz(self) -> float:
        return sum(self.speeds_hz) / len(self.speeds_hz) if self.speeds_hz else 0.0


class RevolutionAssembler:

    def __init__(self) -> None:
        self._current = Revolution()
        self._last_start: Optional[float] = None
        self._seen_wrap = False

    def add(self, frame: Frame) -> Optional[Revolution]:
        done: Optional[Revolution] = None
        if self._last_start is not None and frame.start_deg < self._last_start - 180.0:
            if self._seen_wrap and self._current.angles_deg:
                done = self._current
            self._seen_wrap = True
            self._current = Revolution()
        self._last_start = frame.start_deg
        self._current.angles_deg.extend(frame.point_angles_deg())
        self._current.distances_mm.extend(frame.distances_mm)
        self._current.qualities.extend(frame.qualities)
        self._current.speeds_hz.append(frame.speed_hz)
        return done


def bin_revolution(rev: Revolution, num_bins: int, angle_offset_deg: float = 0.0,
                   reverse: bool = False, range_min_m: float = 0.0,
                   range_max_m: float = float('inf')) -> Tuple[List[float], List[float]]:
    width = 360.0 / num_bins
    ranges = [float('inf')] * num_bins
    intens = [0.0] * num_bins
    for a, d, q in zip(rev.angles_deg, rev.distances_mm, rev.qualities):
        if d == 0:
            continue
        r = d / 1000.0
        if r < range_min_m or r > range_max_m:
            continue
        theta = ((-a if reverse else a) + angle_offset_deg + 180.0) % 360.0 - 180.0
        j = int((theta + 180.0) // width) % num_bins
        if r < ranges[j]:
            ranges[j] = r
            intens[j] = float(q)
    return ranges, intens
