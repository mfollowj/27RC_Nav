"""MCU 串口帧编解码（纯逻辑，不 import ROS/串口，方便单测）。

两套帧并存，靠**帧头**区分，互不影响：

1) 位置帧（新协议，本包主力）—— 0x7E ... 0x21
   ------------------------------------------------------------
   offset  field  type     meaning
   0       SOF    uint8    0x7E
   1       ID     uint8    0x01 = 当前位置 / 0x02 = 目标位置
   2       LEN    uint8    数据长度（payload 字节数，固定 12 = 0x0C）
   3..6    x      int32    大端，米 × pos_scale（默认 10000）
   7..10   y      int32    大端，米 × pos_scale
   11..14  yaw    int32    大端，弧度 × ang_scale（默认 10000）
   15      EOF    uint8    0x21

   共 16 字节（`with_id=True, with_length=True`）。
   可用 `with_id` / `with_length` 开关兼容旧 15 字节（无 LEN）或 14 字节（无 ID/LEN）。

2) 速度帧（旧协议，/home/rc/1ARC/mcu_call 那套）—— 0x5A ... 0xED
   ------------------------------------------------------------
   0x5A | 0x01 | vx int16 | vy int16 | wz int16 | 0xED（9 字节，小端，×1000）
   默认不开启（enable_velocity=false），需要"一个进程同时发位置和速度"时再开。

多字节字段字节序默认**大端**（位置帧）/ 小端（速度帧），都可用参数切。
浮点转整数用"四舍五入、远离零"（与他原来的 frame.py 一致），并做饱和。
"""

import math
import struct

# ---- 位置帧与行为动作帧 ----------------------------------------------------
SOF_POS = 0x7E
EOF_POS = 0x21
MSG_ID_CURRENT = 0x01      # 当前位置 (x, y, yaw)
MSG_ID_TARGET = 0x02       # 目标位置 (x, y, yaw)
MSG_ID_PICK_BLOCK = 0x03   # 传递区夹取/接取物块或五色石 (param1=item_type, param2=slot)
MSG_ID_PLACE_BLOCK = 0x04  # 指定高度放置物块 (param1=height_mm, param2=layer_idx)
MSG_ID_FLIP_TOP = 0x05     # 翻转塔顶 180° 并放回原塔 (param1=target_height_mm)
MSG_ID_PLACE_STONE = 0x06  # 将五色石安放至 L2 中央基座
MSG_ID_CLIMB_L2 = 0x07     # L1 <-> L2 攀爬切换 (param1=+1 上 L2, -1 下 L1)

ACTION_PAYLOAD_SIZE = 12   # 与位置帧同宽：3 个 int32 (param1, param2, param3)

POS_PAYLOAD_SIZE = 12
POS_FRAME_SIZE_WITH_ID_LEN = 16
POS_FRAME_SIZE_WITH_ID = 15
POS_FRAME_SIZE_NO_ID = 14


def pos_frame_size(with_id=True, with_length=True):
    return 1 + (1 if with_id else 0) + (1 if with_length else 0) + POS_PAYLOAD_SIZE + 1

# ---- 速度帧（旧协议，保留兼容） -------------------------------------------
SOF_VEL = 0x5A
EOF_VEL = 0xED
MSG_ID_VELOCITY = 0x01
VEL_FRAME_SIZE = 9

INT32_MIN = -2147483648
INT32_MAX = 2147483647
INT16_MIN = -32768
INT16_MAX = 32767

VALID_BYTE_ORDERS = ("little", "big")


def round_half_away_from_zero(value):
    """四舍五入（0.5 -> 1，-0.5 -> -1），与 MCU 侧 C 的 (int)(x + 0.5) 语义接近。"""
    if value >= 0.0:
        return math.floor(value + 0.5)
    return math.ceil(value - 0.5)


def _quantize(value, scale, lo, hi, what="value"):
    """value * scale -> 整数，饱和到 [lo, hi]；NaN 当 0，inf 饱和。"""
    scaled = float(value) * float(scale)
    if math.isnan(scaled):
        return 0
    if math.isinf(scaled):
        return hi if scaled > 0.0 else lo
    rounded = round_half_away_from_zero(scaled)
    if rounded > hi:
        return hi
    if rounded < lo:
        return lo
    return int(rounded)


def to_int32(value, scale=1.0):
    return _quantize(value, scale, INT32_MIN, INT32_MAX)


def to_int16(value, scale=1.0):
    return _quantize(value, scale, INT16_MIN, INT16_MAX)


def _byte_order_prefix(byte_order):
    if byte_order not in VALID_BYTE_ORDERS:
        raise ValueError(
            "byte_order must be one of %r, got %r"
            % (VALID_BYTE_ORDERS, byte_order))
    return ">" if byte_order == "big" else "<"


# ---------------------------------------------------------------- 位置帧
def build_position_frame(msg_id, x, y, yaw,
                         pos_scale=10000.0, ang_scale=10000.0,
                         byte_order="big", with_id=True,
                         sof=SOF_POS, eof=EOF_POS, with_length=True):
    """打包一帧位置帧（x/y 米，yaw 弧度），返回 bytes。"""
    prefix = _byte_order_prefix(byte_order)
    payload = struct.pack(
        prefix + "iii",
        to_int32(x, pos_scale),
        to_int32(y, pos_scale),
        to_int32(yaw, ang_scale),
    )
    head = bytes((sof & 0xFF,))
    if with_id:
        head += bytes((int(msg_id) & 0xFF,))
    if with_length:
        head += bytes((len(payload) & 0xFF,))
    return head + payload + bytes((eof & 0xFF,))


def decode_position_frame(frame, byte_order="big", with_id=True,
                          sof=SOF_POS, eof=EOF_POS, with_length=True):
    """校验并解析位置帧 -> (msg_id, x_raw, y_raw, yaw_raw)。

    x_raw/y_raw/yaw_raw 是**已缩放后的整数**，除以 pos_scale/ang_scale 才是米/弧度。
    with_id=False 时 msg_id 返回 None。
    """
    prefix = _byte_order_prefix(byte_order)
    expect = pos_frame_size(with_id=with_id, with_length=with_length)
    if frame is None or len(frame) != expect:
        raise ValueError("frame must be exactly %d bytes, got %r"
                         % (expect, len(frame) if frame is not None else None))
    if frame[0] != (sof & 0xFF):
        raise ValueError("bad SOF 0x%02X" % frame[0])
    if frame[-1] != (eof & 0xFF):
        raise ValueError("bad EOF 0x%02X" % frame[-1])
    pos = 1
    if with_id:
        msg_id = frame[pos]
        pos += 1
    else:
        msg_id = None
    if with_length:
        data_len = frame[pos]
        if data_len != POS_PAYLOAD_SIZE:
            raise ValueError("bad LEN %d (expect %d)" % (data_len, POS_PAYLOAD_SIZE))
        pos += 1
    payload = frame[pos:-1]
    x, y, yaw = struct.unpack(prefix + "iii", payload)
    return msg_id, x, y, yaw


# ---------------------------------------------------------------- 行为动作帧 (0x03+)
def build_action_frame(msg_id, param1=0, param2=0, param3=0,
                       byte_order="big", sof=SOF_POS, eof=EOF_POS):
    """打包一帧电控动作帧：0x7E | ID(0x03..0x07) | 0x0C | p1 p2 p3 (int32×3) | 0x21。"""
    prefix = _byte_order_prefix(byte_order)
    payload = struct.pack(prefix + "iii", int(param1), int(param2), int(param3))
    return bytes((sof & 0xFF, int(msg_id) & 0xFF, len(payload) & 0xFF)) + payload + bytes((eof & 0xFF,))


def decode_action_frame(frame, byte_order="big", sof=SOF_POS, eof=EOF_POS):
    """解析电控动作帧 -> (msg_id, param1, param2, param3)。"""
    prefix = _byte_order_prefix(byte_order)
    if frame is None or len(frame) != POS_FRAME_SIZE_WITH_ID_LEN:
        raise ValueError("action frame must be 16 bytes")
    if frame[0] != (sof & 0xFF) or frame[-1] != (eof & 0xFF):
        raise ValueError("bad SOF/EOF")
    if frame[2] != ACTION_PAYLOAD_SIZE:
        raise ValueError("bad action LEN %d" % frame[2])
    p1, p2, p3 = struct.unpack(prefix + "iii", frame[3:-1])
    return frame[1], p1, p2, p3


# ---------------------------------------------------------------- 速度帧
def build_velocity_frame(vx, vy, wz,
                         linear_scale=1000.0, angular_scale=1000.0,
                         byte_order="little"):
    """旧协议速度帧：5A 01 vx vy wz ED（9 字节）。"""
    prefix = _byte_order_prefix(byte_order)
    payload = struct.pack(
        prefix + "hhh",
        to_int16(vx, linear_scale),
        to_int16(vy, linear_scale),
        to_int16(wz, angular_scale),
    )
    return bytes((SOF_VEL, MSG_ID_VELOCITY)) + payload + bytes((EOF_VEL,))


def decode_velocity_frame(frame, byte_order="little"):
    if frame is None or len(frame) != VEL_FRAME_SIZE:
        raise ValueError("frame must be exactly %d bytes" % VEL_FRAME_SIZE)
    if frame[0] != SOF_VEL:
        raise ValueError("bad SOF 0x%02X" % frame[0])
    if frame[1] != MSG_ID_VELOCITY:
        raise ValueError("unexpected message id 0x%02X" % frame[1])
    if frame[8] != EOF_VEL:
        raise ValueError("bad EOF 0x%02X" % frame[8])
    prefix = _byte_order_prefix(byte_order)
    return struct.unpack(prefix + "hhh", frame[2:8])
