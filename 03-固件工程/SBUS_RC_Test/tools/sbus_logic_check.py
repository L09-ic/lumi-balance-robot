#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SBUS 协议逻辑离线自检（只在 PC 上跑，不进固件）

验证两件事：
1) sbus.c 里那套手写移位公式（sbus_decode）和"按位流顺序取 11bit"的
   参考实现完全一致 —— 防止 CH 解包的移位写错。
2) sbus.c 的流式解析状态机（找帧头 / 校验 / 重同步）在
   正常分包、粘包、垃圾前缀、坏帧尾的情况下都能正确恢复。

参考实现用的是完全不同的思路（把 22 字节当成一个小端位流，按 11bit 顺序切），
所以不是"把同一个错误抄两遍"。
"""

import random
import struct

RAW_MIN, RAW_MID, RAW_MAX = 172, 992, 1811
FRAME_LEN = 25
CH_TOTAL = 16


# ---------------------------------------------------------------- 编解码 ----
def encode_frame(chans, flags=0x00, end=0x00):
    """按位流把小端顺序打包成 25 字节 SBUS 帧"""
    assert len(chans) == CH_TOTAL
    v = 0
    for i, c in enumerate(chans):
        assert 0 <= c <= 0x7FF, c
        v |= (c & 0x7FF) << (11 * i)
    data = [(v >> (8 * k)) & 0xFF for k in range(22)]
    return bytes([0x0F] + data + [flags, end])


def reference_decode(frame):
    """参考实现：22 字节数据区当小端位流，顺序切 11bit"""
    bits = 0
    for k, b in enumerate(frame[1:23]):
        bits |= b << (8 * k)
    return [(bits >> (11 * i)) & 0x7FF for i in range(CH_TOTAL)]


def firmware_decode(frame):
    """sbus.c / sbus_decode() 的逐行移植（C 代码怎么写这里就怎么写）"""
    b = frame
    ch = [0] * CH_TOTAL
    ch[0] = ((b[1] | (b[2] << 8)) & 0x7FF)
    ch[1] = (((b[2] >> 3) | (b[3] << 5)) & 0x7FF)
    ch[2] = (((b[3] >> 6) | (b[4] << 2) | (b[5] << 10)) & 0x7FF)
    ch[3] = (((b[5] >> 1) | (b[6] << 7)) & 0x7FF)
    ch[4] = (((b[6] >> 4) | (b[7] << 4)) & 0x7FF)
    ch[5] = (((b[7] >> 7) | (b[8] << 1) | (b[9] << 9)) & 0x7FF)
    ch[6] = (((b[9] >> 2) | (b[10] << 6)) & 0x7FF)
    ch[7] = (((b[10] >> 5) | (b[11] << 3)) & 0x7FF)
    ch[8] = ((b[12] | (b[13] << 8)) & 0x7FF)
    ch[9] = (((b[13] >> 3) | (b[14] << 5)) & 0x7FF)
    ch[10] = (((b[14] >> 6) | (b[15] << 2) | (b[16] << 10)) & 0x7FF)
    ch[11] = (((b[16] >> 1) | (b[17] << 7)) & 0x7FF)
    ch[12] = (((b[17] >> 4) | (b[18] << 4)) & 0x7FF)
    ch[13] = (((b[18] >> 7) | (b[19] << 1) | (b[20] << 9)) & 0x7FF)
    ch[14] = (((b[20] >> 2) | (b[21] << 6)) & 0x7FF)
    ch[15] = (((b[21] >> 5) | (b[22] << 3)) & 0x7FF)
    return ch


# ------------------------------------------------------- 流式解析状态机 ----
STRICT_FLAGS = 1


class Parser(object):
    """sbus.c 里 s_parse_buf / s_parse_len / sbus_feed() 的移植"""

    def __init__(self):
        self.buf = bytearray(FRAME_LEN)
        self.n = 0
        self.frames = []
        self.bad = 0
        self.resync = 0

    def valid(self, f):
        if f[0] != 0x0F:
            return False
        if f[24] not in (0x00, 0x04, 0x14, 0x24, 0x34):
            return False
        if STRICT_FLAGS and (f[23] & 0xF0) != 0x00:
            return False
        return True

    def feed(self, data):
        for b in data:
            if self.n == 0:
                if b == 0x0F:
                    self.buf[0] = b
                    self.n = 1
                else:
                    self.resync += 1
                continue

            self.buf[self.n] = b
            self.n += 1

            if self.n < FRAME_LEN:
                continue

            if self.valid(self.buf):
                self.frames.append(bytes(self.buf))
                self.n = 0
            else:
                self.bad += 1
                if b == 0x0F:
                    self.buf[0] = b
                    self.n = 1
                else:
                    self.n = 0


# ------------------------------------------------------------------ 用例 ----
def test_decode_random(rounds=20000):
    rnd = random.Random(1234)
    for _ in range(rounds):
        chans = [rnd.randint(0, 0x7FF) for _ in range(CH_TOTAL)]
        f = encode_frame(chans)
        if reference_decode(f) != chans:
            return ('enc/参考解码 round-trip 失败', chans)
        if firmware_decode(f) != chans:
            return ('固件移位公式与位流参考实现不一致', chans)
    return None


def test_endpoints():
    cases = [
        [RAW_MIN] * CH_TOTAL,
        [RAW_MID] * CH_TOTAL,
        [RAW_MAX] * CH_TOTAL,
        [RAW_MIN, RAW_MID, RAW_MAX, 0, 2047] + [RAW_MID] * 11,
    ]
    for chans in cases:
        f = encode_frame(chans)
        got_ref = reference_decode(f)
        got_fw = firmware_decode(f)
        if got_ref != chans or got_fw != chans:
            return ('端点用例失败', chans, got_ref, got_fw)
    return None


def test_parser():
    rnd = random.Random(99)

    # 1) 一帧一包
    p = Parser()
    chans = [rnd.randint(RAW_MIN, RAW_MAX) for _ in range(CH_TOTAL)]
    f = encode_frame(chans)
    p.feed(f)
    if len(p.frames) != 1 or firmware_decode(p.frames[0]) != chans:
        return '单帧整包解析失败'

    # 2) 半帧 + 半帧
    p = Parser()
    p.feed(f[:13])
    if p.frames:
        return '半帧时不该出帧'
    p.feed(f[13:])
    if len(p.frames) != 1 or firmware_decode(p.frames[0]) != chans:
        return '半帧拼接失败'

    # 3) 两帧粘连
    p = Parser()
    chans2 = [rnd.randint(RAW_MIN, RAW_MAX) for _ in range(CH_TOTAL)]
    p.feed(f + encode_frame(chans2))
    if len(p.frames) != 2 or firmware_decode(p.frames[1]) != chans2:
        return '粘包解析失败'

    # 4) 垃圾前缀（上电时从半帧开始收）
    p = Parser()
    p.feed(bytes([0x00, 0xFF, 0x12, 0x34]) + f)
    if len(p.frames) != 1 or firmware_decode(p.frames[0]) != chans:
        return '垃圾前缀后失步'

    # 5) 坏帧尾：应被拒绝，且紧跟的好帧还能收到
    p = Parser()
    bad = bytearray(encode_frame(chans))
    bad[24] = 0x55
    p.feed(bytes(bad) + f)
    if p.bad != 1:
        return '坏帧尾没有被计入 bad_frames'
    if len(p.frames) != 1 or firmware_decode(p.frames[0]) != chans:
        return '坏帧之后没能重新同步'

    # 6) 标志字节高 4 位非 0（严格模式）应拒绝
    p = Parser()
    weird = bytearray(encode_frame(chans))
    weird[23] = 0xF0
    p.feed(bytes(weird))
    if p.bad != 1 or p.frames:
        return '严格标志位检查失效'

    # 7) 掉帧/失控保护标志应能解出来
    p = Parser()
    p.feed(encode_frame(chans, flags=0x0C, end=0x04))
    if len(p.frames) != 1:
        return '带标志位的帧被误拒'
    fr = p.frames[0]
    if (fr[23] & 0x04) == 0 or (fr[23] & 0x08) == 0:
        return '标志位解析错误'

    # 8) 随机分包：把 200 帧随机切成任意块，必须一帧不多一帧不少
    p = Parser()
    stream = b''.join(encode_frame([rnd.randint(RAW_MIN, RAW_MAX) for _ in range(CH_TOTAL)])
                      for _ in range(200))
    i = 0
    while i < len(stream):
        n = rnd.randint(1, 40)
        p.feed(stream[i:i + n])
        i += n
    if len(p.frames) != 200 or p.bad != 0:
        return '随机分包丢帧: frames=%d bad=%d' % (len(p.frames), p.bad)

    return None


def test_channel_mapping_10ch():
    """十通道遥控器：CH1..CH10 必须按顺序对应帧里的第 1..10 个 11bit 槽"""
    chans = [(i + 1) * 111 for i in range(CH_TOTAL)]
    f = encode_frame(chans)
    got = firmware_decode(f)
    if got[:10] != chans[:10]:
        return ('CH1..CH10 顺序不对', got[:10], chans[:10])
    return None


def test_scale_helpers():
    """report 里 raw->百分比 / raw->us 的换算（含中位和两端）"""
    def pct(raw):
        if raw >= RAW_MID:
            return (raw - RAW_MID) * 100 // (RAW_MAX - RAW_MID)
        return -((RAW_MID - raw) * 100 // (RAW_MID - RAW_MIN))

    def us(raw):
        v = min(max(raw, RAW_MIN), RAW_MAX)
        return 1000 + (v - RAW_MIN) * 1000 // (RAW_MAX - RAW_MIN)

    checks = [
        (RAW_MIN, -100, 1000),
        (RAW_MID, 0, 1500),
        (RAW_MAX, 100, 2000),
    ]
    for raw, e_pct, e_us in checks:
        if pct(raw) != e_pct or us(raw) != e_us:
            return ('换算错误 raw=%d pct=%d us=%d' % (raw, pct(raw), us(raw)),)
    # 单调性
    prev = None
    for raw in range(RAW_MIN, RAW_MAX + 1):
        cur = (pct(raw), us(raw))
        if prev is not None and (cur[0] < prev[0] or cur[1] < prev[1]):
            return ('换算不单调 raw=%d' % raw,)
        prev = cur
    return None


def main():
    tests = [
        ('解码器 vs 位流参考实现（随机 20000 帧）', test_decode_random),
        ('端点 / 中位用例', test_endpoints),
        ('流式解析状态机（分包/粘包/垃圾/坏帧）', test_parser),
        ('十通道顺序映射', test_channel_mapping_10ch),
        ('raw->% / raw->us 换算', test_scale_helpers),
    ]
    fails = 0
    for name, fn in tests:
        r = fn()
        if r is None:
            print('[PASS] %s' % name)
        else:
            fails += 1
            print('[FAIL] %s -> %r' % (name, r))
    print('\n%d/%d passed' % (len(tests) - fails, len(tests)))
    return 1 if fails else 0


if __name__ == '__main__':
    raise SystemExit(main())
