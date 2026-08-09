"""Minimal dependency-free MCAP reader + CDR deserializer for the eval bags.

Only what is needed here: uncompressed (or lz4/zstd if a codec happens to be
importable) chunks, Channel/Schema/Message records, and CDR decoding of the
handful of ROS 2 message types the eval bags carry.
"""
import struct
import sys

MAGIC = b'\x89MCAP0\r\n'

OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_CHUNK = 0x06
OP_DATA_END = 0x0F


class Reader:
    def __init__(self, buf, off=0):
        self.b = buf
        self.o = off

    def u8(self):
        v = self.b[self.o]
        self.o += 1
        return v

    def u16(self):
        v = struct.unpack_from('<H', self.b, self.o)[0]
        self.o += 2
        return v

    def u32(self):
        v = struct.unpack_from('<I', self.b, self.o)[0]
        self.o += 4
        return v

    def u64(self):
        v = struct.unpack_from('<Q', self.b, self.o)[0]
        self.o += 8
        return v

    def s(self):
        n = self.u32()
        v = self.b[self.o:self.o + n].decode('utf-8', 'replace')
        self.o += n
        return v

    def bytes_(self):
        n = self.u32()
        v = self.b[self.o:self.o + n]
        self.o += n
        return v

    def kvmap(self):
        n = self.u32()
        end = self.o + n
        d = {}
        while self.o < end:
            k = self.s()
            d[k] = self.s()
        return d


def _decompress(comp, data, uncompressed_size):
    if comp == '':
        return data
    if comp == 'lz4':
        import lz4.frame
        return lz4.frame.decompress(data)
    if comp == 'zstd':
        try:
            import zstandard
            return zstandard.ZstdDecompressor().decompress(
                data, max_output_size=uncompressed_size)
        except ImportError:
            from compression import zstd
            return zstd.decompress(data)
    raise RuntimeError(f'unsupported chunk compression: {comp!r}')


def read_messages(path, topics=None):
    """Yield (topic, log_time_ns, raw_cdr_bytes) in file order."""
    with open(path, 'rb') as f:
        buf = f.read()
    if buf[:8] != MAGIC:
        raise RuntimeError('not an mcap file')

    channels = {}   # id -> topic
    schemas = {}

    def walk(records, base_end):
        r = Reader(records)
        while r.o < base_end:
            op = r.u8()
            length = r.u64()
            body_start = r.o
            body_end = body_start + length
            if op == OP_CHANNEL:
                rr = Reader(r.b, body_start)
                cid = rr.u16()
                sid = rr.u16()
                topic = rr.s()
                channels[cid] = topic
                schemas[cid] = sid
            elif op == OP_MESSAGE:
                rr = Reader(r.b, body_start)
                cid = rr.u16()
                rr.u32()                      # sequence
                log_time = rr.u64()
                rr.u64()                      # publish_time
                topic = channels.get(cid)
                if topics is None or topic in topics:
                    yield topic, log_time, r.b[rr.o:body_end]
            elif op == OP_CHUNK:
                rr = Reader(r.b, body_start)
                rr.u64()                      # message_start_time
                rr.u64()                      # message_end_time
                uncompressed_size = rr.u64()
                rr.u32()                      # uncompressed_crc
                comp = rr.s()
                rec_len = rr.u64()
                raw = r.b[rr.o:rr.o + rec_len]
                inner = _decompress(comp, raw, uncompressed_size)
                yield from walk(inner, len(inner))
            elif op == OP_DATA_END:
                return
            r.o = body_end

    yield from walk(buf[8:], len(buf) - 8)


# ---------------------------------------------------------------- CDR decode

class CDR:
    """Little-endian CDR (ROS 2 default) reader with XCDR1 alignment."""

    def __init__(self, data):
        assert data[:2] in (b'\x00\x01', b'\x00\x00'), data[:4]
        self.little = data[1] == 1
        self.b = data
        self.o = 4          # past encapsulation header
        self.base = 4       # alignment origin

    def _align(self, n):
        rem = (self.o - self.base) % n
        if rem:
            self.o += n - rem

    def i32(self):
        self._align(4)
        v = struct.unpack_from('<i', self.b, self.o)[0]
        self.o += 4
        return v

    def u32(self):
        self._align(4)
        v = struct.unpack_from('<I', self.b, self.o)[0]
        self.o += 4
        return v

    def f64(self, n=1):
        self._align(8)
        v = struct.unpack_from(f'<{n}d', self.b, self.o)
        self.o += 8 * n
        return v if n > 1 else v[0]

    def string(self):
        n = self.u32()
        v = self.b[self.o:self.o + n - 1].decode('utf-8', 'replace')
        self.o += n
        return v


def decode_header(c):
    sec = c.i32()
    nsec = c.u32()
    frame_id = c.string()
    return sec + nsec * 1e-9, frame_id


def decode_pose_with_cov_stamped(data):
    c = CDR(data)
    t, frame = decode_header(c)
    px, py, pz = c.f64(3)
    qx, qy, qz, qw = c.f64(4)
    cov = c.f64(36)
    return dict(t=t, frame=frame, p=(px, py, pz), q=(qx, qy, qz, qw), cov=cov)


if __name__ == '__main__':
    path = sys.argv[1]
    counts = {}
    for topic, _, _ in read_messages(path):
        counts[topic] = counts.get(topic, 0) + 1
    for k, v in sorted(counts.items()):
        print(f'{v:8d}  {k}')
