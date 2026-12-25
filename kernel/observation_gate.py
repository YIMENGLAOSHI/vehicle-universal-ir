"""Transport-neutral message gate for VehicleIR observation contracts.

ROS 2 bindings belong in a separate optional package. This module validates
basic freshness, sequence monotonicity, frame identity and explicit health;
it intentionally does not issue actuator commands.
"""
from __future__ import annotations

class ObservationRejected(ValueError):
    pass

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
                    "frame_id", "sequence", "source_id", "health")
        missing = [k for k in required if k not in observation]
        if missing:
            raise ObservationRejected("missing fields: " + ",".join(missing))
        if observation["schema_version"] != "0.3" or observation["message_type"] != "vehicle_observation":
            raise ObservationRejected("unsupported schema or message type")
        if observation["clock_domain"] != self.clock_domain:
            raise ObservationRejected("clock domain mismatch")
        if observation["frame_id"] != self.expected_frame_id:
            raise ObservationRejected("coordinate frame mismatch")
        age = int(now_ns) - int(observation["timestamp_ns"])
        if age < 0 or age > self.max_age_ns:
            raise ObservationRejected("stale or future observation")
        if observation["health"].get("status") not in ("ok", "degraded"):
            raise ObservationRejected("source health is failed or unknown")
        source = observation["source_id"]
        sequence = int(observation["sequence"])
        previous = self._last_sequence.get(source)
        if previous is not None and sequence <= previous:
            raise ObservationRejected("sequence is not strictly increasing")
        self._last_sequence[source] = sequence
        return {"accepted": True, "age_ns": age, "source_id": source, "sequence": sequence}
