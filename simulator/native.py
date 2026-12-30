"""网页和板端共用 algorithm/。这里仅处理内存布局、单位和调试数据。"""

import ctypes as ct
import json
import math
from pathlib import Path

from .build_native import SOURCES, load_library

INT, FLOAT = ct.c_int, ct.c_float
ELEMENTS = (
    "normal",
    "curve",
    "ring_left",
    "ring_right",
    "figure8",
    "cross",
    "gap",
    "entry",
    "zebra",
    "obstacle",
    "unknown",
)
STAGES = ("lane", "ring_approach", "ring_turn", "pass_brick")
FORMATS = {
    "GRAY8": (0, 1),
    "RGB888": (1, 3),
    "BGR888": (2, 3),
    "RGB565_LE": (3, 2),
    "RGB565_BE": (4, 2),
    "YUYV": (5, 2),
}
ROWS, COLS = 39, 61


def fields(names, kind=FLOAT):
    return [(name, kind) for name in names.split()]


class Camera(ct.Structure):
    _fields_ = fields("w h", INT) + fields(
        "height forward pitch hfov distortion fx fy cx cy k2 p1 p2"
    )


class Settings(ct.Structure):
    _fields_ = fields(
        "laneWidth speed ringSpeed lookahead maxGap magAxisDeg magPhaseBias pidKp pidKi pidKd"
    ) + fields("order allowStraightGap magAssist", INT)


class Sensors(ct.Structure):
    _fields_ = fields(
        "dt leftM rightM gyroRadS track strength forwardAmp forwardRe forwardIm rightAmp rightRe rightIm"
    ) + fields("detected", INT)


class Row(ct.Structure):
    _fields_ = fields("left right center") + fields("found", INT)


class Output(ct.Structure):
    _fields_ = (
        fields("left right offset heading confidence distance radius avoid")
        + fields("element stage target threshold shadow observed using_field", INT)
        + [("rows", Row * ROWS), ("mask", ct.c_uint8 * (ROWS * COLS))]
        + fields("eight_side", INT)
        + fields("eight_radius eight_remaining eight_turn")
    )


def measurements(data):
    mag = data.get("mag") or {}
    channels = mag.get("channels", [])
    values = [ch.get(key, 0) for ch in (channels + [{}, {}])[:2] for key in ("amp", "re", "im")]
    return Sensors(
        data.get("dt", 1 / 30),
        data.get("leftM", 0),
        data.get("rightM", 0),
        data.get("gyroRadS", 0),
        data.get("track", 0.155),
        mag.get("strength", 0),
        *values,
        bool(mag.get("detected") and len(channels) >= 2)
    )


def debug_result(out):
    rows = [
        (
            dict(x=0.15 + i * 0.035, l=r.left, r=r.right, c=r.center, w=r.right - r.left)
            if r.found
            else None
        )
        for i, r in enumerate(out.rows)
    ]
    mask = list(out.mask)
    ipm = dict(
        x0=0.15,
        dx=0.035,
        nx=ROWS,
        y0=-1.02,
        dy=0.034,
        ny=COLS,
        threshold=out.threshold,
        shadowThreshold=out.shadow,
        mask=[v if v != 3 else 0 for v in mask],
        valid=[int(v != 3) for v in mask],
    )
    kind = ELEMENTS[out.element]
    reason = "电磁门相位引导" if out.using_field else "大津法 · 八邻域扫线"
    target = rows[out.target] if out.target >= 0 else None
    if STAGES[out.stage] == "pass_brick":
        target = {**target, "c": target["c"] + out.avoid}
        reason = "红砖通行 · 补线后跟踪可通行区域"
    if out.eight_side:
        side = "右" if out.eight_side > 0 else "左"
        progress = (f"距切点 {out.eight_remaining*100:.1f} cm" if STAGES[out.stage] == "ring_approach"
                    else f"已转 {math.degrees(out.eight_turn):.0f}°")
        reason = f"八字 · {side}环 · 半径 {out.eight_radius*100:.1f} cm · {progress}"
    if out.left == out.right == 0:
        reason = "无可靠路面或引导信号，停车"
    return dict(
        left=out.left,
        right=out.right,
        prediction=kind,
        stage=STAGES[out.stage],
        eightSide=out.eight_side,
        eightRadius=out.eight_radius,
        eightRemaining=out.eight_remaining,
        turn=out.eight_turn,
        confidence=out.confidence,
        offset=out.offset,
        heading=out.heading,
        ipm=ipm,
        rows=rows,
        target=target,
        reason="C99 · " + reason,
        classification=dict(type=kind, confidence=out.confidence, d=out.distance, r=out.radius),
    )


def board_defaults(lib):
    """通过实际编译的 car_defaults 读取板端参数，支持 C 宏和表达式。"""
    cam, options = Camera(), Settings()
    track, fps, gray = FLOAT(), INT(), INT()
    lib.car_defaults.restype = None
    lib.car_defaults(*(ct.byref(x) for x in (cam, options, track, fps, gray)))

    def values(obj):
        return {key: float(f"{getattr(obj, key):.7g}") if typ == FLOAT else getattr(obj, key)
                for key, typ in obj._fields_}

    camera = dict(values(cam), fps=fps.value, gray=bool(gray.value))
    policy = values(options)
    for key in ("allowStraightGap", "magAssist"):
        policy[key] = bool(policy[key])
    return dict(camera=camera, options=policy, vehicle=dict(track=float(f"{track.value:.7g}")))


class Policy:
    sources = SOURCES

    def __init__(self, config=None):
        self.config = (
            config
            if config is not None
            else json.loads(
                Path(__file__).with_name("calibration.json").read_text(encoding="utf-8-sig")
            )
        )
        self.lib = load_library()
        self.board = board_defaults(self.lib)
        if self.lib.qj_output_bytes() != ct.sizeof(Output):
            raise ValueError("qj.h 和 native.py 的输出布局不一致")
        self.lib.qj_init.argtypes = [ct.c_void_p, ct.POINTER(Camera)]
        self.lib.qj_reset.argtypes = [ct.c_void_p]
        self.lib.qj_step.argtypes = [
            ct.c_void_p,
            ct.c_char_p,
            INT,
            INT,
            ct.POINTER(Sensors),
            ct.POINTER(Settings),
            ct.POINTER(Output),
        ]
        self.lib.qj_init.restype = self.lib.qj_reset.restype = self.lib.qj_step.restype = None
        self.car = ct.create_string_buffer(self.lib.qj_context_bytes())
        self.output = Output()
        self.calibration = None

    def reset(self):
        self.lib.qj_reset(self.car)

    def step(self, frame, sensors, camera, options):
        cal = {**self.config.get("camera", {}), **camera}
        width, height = frame["w"], frame["h"]
        fmt, size = FORMATS[frame["format"]]
        stride = frame.get("stride", width * size)
        if (width, height) != (cal["w"], cal["h"]):
            raise ValueError("图像尺寸与标定不一致")
        if (
            stride < width * size
            or len(frame["pixels"]) < height * stride
            or (fmt == 5 and width % 2)
        ):
            raise ValueError("图像长度、行跨度或 YUYV 宽度无效")
        cal.setdefault("cx", (width - 1) / 2)
        cal.setdefault("cy", (height - 1) / 2)
        if self.calibration != cal:
            params = Camera(*(cal.get(k, 0) for k, _ in Camera._fields_))
            self.lib.qj_init(self.car, params)
            self.calibration = cal
        opts = {**self.config.get("options", {}), **options}
        settings = Settings(*(opts[k] for k, _ in Settings._fields_))
        self.lib.qj_step(
            self.car,
            bytes(frame["pixels"]),
            stride,
            fmt,
            measurements(sensors),
            settings,
            self.output,
        )
        return debug_result(self.output)
