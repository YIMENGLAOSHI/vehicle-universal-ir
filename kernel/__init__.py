# -*- coding: utf-8 -*-
"""vehicle-ir 包入口（仓库内目录名 `kernel/`，安装后导入名 `vehicleir`）。

    pip install vehicle_ir-0.1.0-py3-none-any.whl
    >>> import vehicleir
    >>> vehicleir.decide("car", {"speed_kmh": 72, "distance_m": 30, "friction_mu": 0.85})

两条兼容处理，都是为了让"仓库内 63 项测试"与"安装后导入"共用同一份代码：

1. ``__path__`` 追加：仓内模块历史上用平铺导入（``import physics``、``import adapters``），
   安装成包后这些顶层名不存在。把包目录本身加入搜索路径即可原样工作——
   不改动内核任何一行的目的是**不触碰已通过门禁的裁决代码**。
2. 版本与 API 在此集中导出，外部不需要知道内部文件怎么分。

边界：本包全部档案 ``sim_only=true``，未上过真实硬件；不提供任何功能安全声称。
"""
from __future__ import annotations

import os as _os
import sys as _sys

__version__ = "0.1.0"
__all__ = ["__version__", "decide", "decide_tolerant", "compute_verdict",
           "PROFILES", "CHASSIS", "run_cli"]

# 兼容平铺导入：安装后 `import adapters` 之类仍能解析
_PKG_DIR = _os.path.dirname(_os.path.abspath(__file__))
if _PKG_DIR not in _sys.path:
    _sys.path.insert(0, _PKG_DIR)


def __getattr__(name):
    """惰性导出，避免 import vehicleir 就加载全链路（也便于 CLI 独立启动）。"""
    if name in ("decide", "decide_tolerant", "to_frame", "wire_for", "plain_text"):
        from . import pipeline
        return getattr(pipeline, name)
    if name == "compute_verdict":
        from . import physics
        return physics.compute_verdict
    if name == "PROFILES":
        from . import profiles
        return profiles.PROFILES
    if name == "CHASSIS":
        from . import profiles
        return sorted({p["chassis_type"] for p in profiles.PROFILES.values()})
    if name == "run_cli":
        from . import cli
        return cli.main
    raise AttributeError("vehicle-ir 无属性 %r" % name)
