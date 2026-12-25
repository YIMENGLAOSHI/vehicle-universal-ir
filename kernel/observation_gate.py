#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Transport-neutral message gate for VehicleIR observation contracts.

ROS 2 bindings belong in a separate optional package. This module validates
schema identity, clock domain, coordinate frame, age, explicit health,
uncertainty honesty and sequence monotonicity. It never issues actuator commands.

评审修正：原门禁只查了 6 项，且拒绝原因无标签——
`state` / `uncertainty` 在 schema 里是必填，门禁却不看，
于是一条"known 但零协方差"（等于声称完全精确）的谎报观测可以直通。
现在每条拒绝带标签 OBS1..OBS8：本仓纪律是负向行为必须可断言，
只断言"抛了个异常"属于假绿。
"""
from __future__ import annotations

SUPPORTED_SCHEMA_VERSION = "0.3"
SUPPORTED_MESSAGE_TYPE = "vehicle_observation"


class ObservationRejected(ValueError):
    """观测不满足契约。`.code` 是被拒标签，供测试与回执断言使用。"""

    def __init__(self, code, message):
        super().__init__("%s %s" % (code, message))
        self.code = code


class ObservationGate:
    def __init__(self, expected_frame_id, max_age_ns, clock_domain):
        if not expected_frame_id or not clock_domain or max_age_ns <= 0:
            raise ValueError("frame, clock domain and positive age budget required")
        self.expected_frame_id = expected_frame_id
        self.max_age_ns = int(max_age_ns)
        self.clock_domain = clock_domain
        self._last_sequence = {}

    def accept(self, observation, now_ns):
        required = ("schema_version", "message_type", "timestamp_ns", "clock_domain",
                    "frame_id", "sequence", "source_id", "state", "uncertainty", "health")
        missing = [k for k in required if k not in observation]
        if missing:
            raise ObservationRejected("OBS1", "missing fields: " + ",".join(missing))
        if observation["schema_version"] != SUPPORTED_SCHEMA_VERSION or \
                observation["message_type"] != SUPPORTED_MESSAGE_TYPE:
            raise ObservationRejected("OBS2", "unsupported schema or message type")
        if observation["clock_domain"] != self.clock_domain:
            raise ObservationRejected("OBS3", "clock domain mismatch")
        if observation["frame_id"] != self.expected_frame_id:
            raise ObservationRejected("OBS4", "coordinate frame mismatch")

        age = int(now_ns) - int(observation["timestamp_ns"])
        # 未来时间戳＝时钟不同步，与内核 AGE2 同源：不得反向算成"更新的观测"
        if age < 0:
            raise ObservationRejected("OBS5", "observation timestamp is in the future")
        if age > self.max_age_ns:
            raise ObservationRejected("OBS5", "stale observation (age_ns=%d > %d)"
                                      % (age, self.max_age_ns))

        health = observation["health"].get("status")
        if health not in ("ok", "degraded"):
            raise ObservationRejected("OBS6", "source health is %s" % health)

        # OBS7 不确定性诚实性（文档 §4.2 红线：未知协方差不得默认写成零）
        unc = observation["uncertainty"]
        status = unc.get("status")
        if status == "unknown":
            raise ObservationRejected("OBS7", "covariance unknown — fast-lane input "
                                             "must not treat uncertainty as zero")
        if status != "known":
            raise ObservationRejected("OBS7", "uncertainty.status must be known/unknown")
        cov = unc.get("covariance")
        if not cov:
            raise ObservationRejected("OBS7", "known status without covariance values")
        try:
            diag = [float(x) for x in cov]
        except (TypeError, ValueError):
            raise ObservationRejected("OBS7", "non-numeric covariance")
        if any(d < 0 for d in diag):
            raise ObservationRejected("OBS7", "negative variance on the diagonal")
        if all(d == 0.0 for d in diag):
            raise ObservationRejected("OBS7", "zero covariance claims perfect precision")

        source = observation["source_id"]
        sequence = int(observation["sequence"])
        previous = self._last_sequence.get(source)
        if previous is not None and sequence <= previous:
            raise ObservationRejected("OBS8", "sequence %d not greater than %d"
                                      % (sequence, previous))
        self._last_sequence[source] = sequence
        return {"accepted": True, "age_ns": age, "source_id": source,
                "sequence": sequence, "health": health, "degraded": health == "degraded"}
