#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""live_demo.py — 仓库内入口薄壳（实现已迁入 kernel/cli.py）。

为什么搬走：pip 安装后没有仓库目录结构，若实现留在 tools/ 就得再写一份，
两份实现必然漂移。现在 `python tools/live_demo.py` 与安装后的
`vehicle-live` 跑的是同一个 main()。

保留本文件是为了不动已通过的 CI 步骤与既有文档中的命令。
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "kernel"))

from cli import main                                   # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
