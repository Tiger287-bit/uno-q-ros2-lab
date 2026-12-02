import struct
import unittest
import zlib

from services.lidar_frame import (
    decode_lidar_frame,
    PACKET_SIZE,
    BODY_SIZE
)


def make_packet():

    """
    @description : 构造用于单元测试的合法雷达协议数据
    @return      : 测试用二进制扫描帧
    """

    body = (
        struct.pack(
            "<4sIIIHHHH",
            b"LDR\x01",
            123,
            15,
            100,
            512,
            360,
            360,
            360
        )
        + struct.pack(
            "<360H", *([1000] * 360)
        )
        + bytes([255] * 45)
    )

    return body + struct.pack(
        "<I", zlib.crc32(body) & 0xFFFFFFFF
    )


class TestLidarFrame(unittest.TestCase):

    def test_valid_packet(self):

        """
        @description : 验证合法扫描帧解析
        """

        packet = make_packet()

        self.assertEqual(
            len(packet), PACKET_SIZE
        )

        frame = decode_lidar_frame(packet)

        self.assertEqual(frame["sequence"], 123)
        self.assertEqual(frame["period_ms"], 100)
        self.assertEqual(frame["valid_bins"], 360)
        self.assertEqual(frame["ranges_mm"][0], 1000)

    def test_empty_packet(self):
        """
        @description : 验证空扫描帧处理
        """

        self.assertIsNone(decode_lidar_frame(b""))

    def test_wrong_type(self):
        """
        @description : 验证非法数据类型拒绝机制
        """

        with self.assertRaises(TypeError):
            decode_lidar_frame("invalid")

    def test_wrong_size(self):
        """
        @description : 验证错误数据长度拒绝机制
        """

        with self.assertRaises(ValueError):
            decode_lidar_frame(make_packet()[:-1])

    def test_crc_error(self):

        """
        @description : 验证 CRC32 校验错误检测
        """

        packet = bytearray(make_packet())

        packet[100] ^= 1

        with self.assertRaises(ValueError):
            decode_lidar_frame(packet)

    def test_stale_frame(self):

        """
        @description : 验证过期扫描帧拒绝机制
        """

        packet = bytearray(make_packet())

        struct.pack_into("<I", packet, 8, 301)

        struct.pack_into(
            "<I",
            packet,
            BODY_SIZE,
            zlib.crc32(packet[:BODY_SIZE])
            & 0xFFFFFFFF
        )

        with self.assertRaises(ValueError):
            decode_lidar_frame(packet)


if __name__ == "__main__":
    unittest.main()
