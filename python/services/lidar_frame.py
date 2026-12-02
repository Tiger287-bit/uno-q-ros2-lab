"""
UNO Q LiDAR independent binary wire protocol v1.
"""

import struct
import zlib


RPC_LIDAR_GET_FRAME = "uno_q_lidar_get_frame"

BINS = 360
HEADER = struct.Struct("<4sIIIHHHH")
RANGES = struct.Struct("<360H")

HEADER_SIZE = HEADER.size
RANGE_SIZE = RANGES.size
BITMAP_SIZE = 45

BODY_SIZE = HEADER_SIZE + RANGE_SIZE + BITMAP_SIZE
PACKET_SIZE = BODY_SIZE + 4

MAX_FRAME_AGE_MS = 300
MIN_RANGE_MM = 50
MAX_RANGE_MM = 12000


def decode_lidar_frame(packet):

    """
    @description : 解析并校验雷达二进制扫描帧
    @param packet : MCU 返回的二进制数据
    @return      : 扫描帧字典，无有效帧时返回 None
    """

    if not isinstance(
        packet, (bytes, bytearray, memoryview)
    ):
        raise TypeError(
            f"Expected MessagePack binary, got "
            f"{type(packet).__name__}"
        )

    packet = bytes(packet)

    if not packet:
        return None

    if len(packet) != PACKET_SIZE:
        raise ValueError(
            f"Invalid packet length: {len(packet)}"
        )

    expected_crc = struct.unpack_from(
        "<I", packet, BODY_SIZE
    )[0]

    actual_crc = (
        zlib.crc32(packet[:BODY_SIZE])
        & 0xFFFFFFFF
    )

    if expected_crc != actual_crc:
        raise ValueError("LiDAR CRC32 mismatch")

    (
        magic,
        sequence,
        age_ms,
        period_ms,
        nodes,
        observed_bins,
        valid_bins,
        bins
    ) = HEADER.unpack_from(packet)

    if magic != b"LDR\x01" or bins != BINS:
        raise ValueError("Invalid LiDAR wire version")

    if sequence == 0:
        raise ValueError("Invalid frame sequence")

    if not 50 <= period_ms <= 300:
        raise ValueError("Invalid scan period")

    if not 200 <= nodes <= 1200:
        raise ValueError("Invalid node count")

    if not 0 <= age_ms <= MAX_FRAME_AGE_MS:
        raise ValueError("Stale LiDAR frame")

    ranges = RANGES.unpack_from(
        packet, HEADER_SIZE
    )

    bitmap_offset = HEADER_SIZE + RANGE_SIZE

    bitmap = packet[
        bitmap_offset:
        bitmap_offset + BITMAP_SIZE
    ]

    observed = tuple(
        bool(bitmap[i // 8] & (1 << (i % 8)))
        for i in range(BINS)
    )

    if sum(observed) != observed_bins:
        raise ValueError("Observed-bin mismatch")

    if sum(value != 0 for value in ranges) != valid_bins:
        raise ValueError("Valid-bin mismatch")

    if not 0 <= valid_bins <= observed_bins <= BINS:
        raise ValueError("Invalid bin counts")

    if observed_bins > nodes:
        raise ValueError("Observed bins exceed node count")

    for i, value in enumerate(ranges):

        if value == 0:
            continue

        if not observed[i]:
            raise ValueError(
                "Range found in an unobserved bin"
            )

        if not MIN_RANGE_MM <= value <= MAX_RANGE_MM:
            raise ValueError("Range outside limits")

    return {
        "version": 1,
        "sequence": sequence,
        "age_ms": age_ms,
        "period_ms": period_ms,
        "nodes": nodes,
        "observed_bins": observed_bins,
        "valid_bins": valid_bins,
        "ranges_mm": ranges,
        "observed": observed
    }
