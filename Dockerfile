# vehicle-universal-ir — 可交付镜像
#
# 构建策略：不依赖 PyPI。先用纯标准库 tools/make_wheel.py 造 wheel，
# 再 --no-index 安装，因此离线/内网 CI 也能构建（内网恰恰是这行的目标场景）。
FROM python:3.12-slim

WORKDIR /build
COPY kernel/ ./kernel/
COPY tools/make_wheel.py ./tools/make_wheel.py
RUN python3 tools/make_wheel.py --outdir /build/dist

FROM python:3.12-slim

LABEL org.opencontainers.image.title="vehicle-universal-ir" \
      org.opencontainers.image.description="通用载具中间表示：确定性裁决内核 + 实时输入演示管道（sim-only，非车规）" \
      org.opencontainers.image.licenses="MIT"

WORKDIR /app
COPY --from=0 /build/dist/ /tmp/dist/
RUN python3 -m pip install --no-cache-dir --no-index --no-deps /tmp/dist/vehicle_ir-*.whl

# 只读演示入口：把实时遥测（JSON/JSONL）交给它，返回裁决 + 执行指令 + 人话解释
ENTRYPOINT ["vehicle-live"]
CMD ["--selftest"]
