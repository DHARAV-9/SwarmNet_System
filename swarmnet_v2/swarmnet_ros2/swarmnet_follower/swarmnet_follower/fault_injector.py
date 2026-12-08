"""Deterministic seeded communication-link fault injector for SwarmNet Step C."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import random

VALID_LINKS = ("none", "coordination", "offboard", "both")


def select_faulted_drones(n_drones: int, n_faulted: int, seed: int) -> tuple[int, ...]:
    """Deterministically select K faulted drone IDs in 1..N using seed."""
    if n_drones < 1:
        raise ValueError("n_drones must be >= 1")
    if not 0 <= n_faulted <= n_drones:
        raise ValueError(f"n_faulted={n_faulted} must be in [0, {n_drones}]")
    if n_faulted == 0:
        return ()
    rng = random.Random(int(seed))
    chosen = rng.sample(range(1, n_drones + 1), n_faulted)
    return tuple(sorted(chosen))


def normalize_link(link: str) -> str:
    """Validate and normalize fault link target."""
    key = link.strip().lower()
    if key not in VALID_LINKS:
        raise ValueError(f"Unsupported fault link {link!r}; expected one of: {', '.join(VALID_LINKS)}")
    return key


@dataclass(frozen=True)
class FaultSpec:
    """Immutable communication fault window and Bernoulli drop specification."""

    active: bool = False
    seed: int = 101
    link: str = "none"
    n_drones: int = 5
    n_faulted: int = 2
    faulted_drones: tuple[int, ...] = ()
    drop_rate: float = 1.0
    start_mono_s: float | None = None
    end_mono_s: float | None = None
    trigger_seq: int = 0

    def __post_init__(self) -> None:
        normalize_link(self.link)
        if not 0.0 <= float(self.drop_rate) <= 1.0 or not math.isfinite(float(self.drop_rate)):
            raise ValueError(f"drop_rate must be in [0.0, 1.0], got {self.drop_rate!r}")
        if self.n_drones < 1:
            raise ValueError("n_drones must be >= 1")
        if not 0 <= self.n_faulted <= self.n_drones:
            raise ValueError(f"n_faulted must be in [0, {self.n_drones}]")
        for did in self.faulted_drones:
            if not 1 <= did <= self.n_drones:
                raise ValueError(f"faulted drone_id {did} out of range 1..{self.n_drones}")

    @classmethod
    def create(
        cls,
        *,
        active: bool = True,
        seed: int = 101,
        link: str = "coordination",
        n_drones: int = 5,
        n_faulted: int = 2,
        drop_rate: float = 1.0,
        start_mono_s: float | None = None,
        duration_s: float | None = None,
        end_mono_s: float | None = None,
        faulted_drones: tuple[int, ...] | list[int] | None = None,
        trigger_seq: int = 1,
    ) -> "FaultSpec":
        """Build a normalized FaultSpec, resolving deterministic faulted_drones from seed."""
        norm_link = normalize_link(link)
        if faulted_drones is None:
            resolved = select_faulted_drones(n_drones, n_faulted, seed)
        else:
            resolved = tuple(sorted(int(d) for d in faulted_drones))
        resolved_end = end_mono_s
        if resolved_end is None and start_mono_s is not None and duration_s is not None:
            resolved_end = float(start_mono_s) + max(0.0, float(duration_s))
        effective_active = bool(active and norm_link != "none" and len(resolved) > 0 and float(drop_rate) > 0.0)
        if resolved_end is not None and start_mono_s is not None and resolved_end <= float(start_mono_s):
            effective_active = False
        return cls(
            active=effective_active,
            seed=int(seed),
            link=norm_link,
            n_drones=int(n_drones),
            n_faulted=len(resolved),
            faulted_drones=resolved,
            drop_rate=float(drop_rate),
            start_mono_s=float(start_mono_s) if start_mono_s is not None else None,
            end_mono_s=float(resolved_end) if resolved_end is not None else None,
            trigger_seq=int(trigger_seq),
        )

    def window_active(self, now_mono_s: float) -> bool:
        """Return True iff the fault window is armed and contains now_mono_s."""
        if not self.active or self.link == "none" or not self.faulted_drones:
            return False
        if self.start_mono_s is not None and now_mono_s < self.start_mono_s:
            return False
        if self.end_mono_s is not None and now_mono_s >= self.end_mono_s:
            return False
        return True

    def to_json(self) -> str:
        """Serialize to JSON payload for /swarm/fault_config."""
        return json.dumps(
            {
                "active": self.active,
                "seed": self.seed,
                "link": self.link,
                "n_drones": self.n_drones,
                "n_faulted": self.n_faulted,
                "faulted_drones": list(self.faulted_drones),
                "drop_rate": self.drop_rate,
                "start_mono_s": self.start_mono_s,
                "end_mono_s": self.end_mono_s,
                "trigger_seq": self.trigger_seq,
            }
        )

    @classmethod
    def from_json(cls, raw: str) -> "FaultSpec":
        """Deserialize JSON payload from /swarm/fault_config."""
        data = json.loads(raw)
        return cls.create(
            active=bool(data.get("active", False)),
            seed=int(data.get("seed", 101)),
            link=str(data.get("link", "none")),
            n_drones=int(data.get("n_drones", 5)),
            n_faulted=int(data.get("n_faulted", 0)),
            drop_rate=float(data.get("drop_rate", 1.0)),
            start_mono_s=data.get("start_mono_s"),
            end_mono_s=data.get("end_mono_s"),
            faulted_drones=data.get("faulted_drones"),
            trigger_seq=int(data.get("trigger_seq", 0)),
        )


class FaultInjector:
    """Evaluate coordination and offboard packet drops deterministically per drone."""

    def __init__(self, spec: FaultSpec | None = None) -> None:
        self.spec: FaultSpec = spec if spec is not None else FaultSpec()
        self._rngs: dict[tuple[str, int], random.Random] = {}
        self.coord_dn_attempt: int = 0
        self.coord_dn_dropped: int = 0
        self.coord_up_attempt: dict[int, int] = {}
        self.coord_up_dropped: dict[int, int] = {}
        self.offboard_attempt: int = 0
        self.offboard_dropped: int = 0
        self.offboard_sent: int = 0

    def configure(self, spec: FaultSpec) -> None:
        """Apply a new FaultSpec, resetting RNG streams and counters if trigger_seq changed."""
        if spec.trigger_seq != self.spec.trigger_seq or spec != self.spec:
            self.spec = spec
            self._rngs.clear()
            self.coord_dn_attempt = 0
            self.coord_dn_dropped = 0
            self.coord_up_attempt.clear()
            self.coord_up_dropped.clear()
            self.offboard_attempt = 0
            self.offboard_dropped = 0
            self.offboard_sent = 0

    def _rng(self, channel: str, drone_id: int) -> random.Random:
        key = (channel, drone_id)
        if key not in self._rngs:
            self._rngs[key] = random.Random(f"{self.spec.seed}:{self.spec.trigger_seq}:{channel}:{drone_id}")
        return self._rngs[key]

    def _should_drop(self, *, channel: str, target_links: tuple[str, ...], drone_id: int, now_mono_s: float) -> bool:
        if self.spec.link not in target_links:
            return False
        if drone_id not in self.spec.faulted_drones:
            return False
        if not self.spec.window_active(now_mono_s):
            return False
        if self.spec.drop_rate >= 1.0:
            return True
        if self.spec.drop_rate <= 0.0:
            return False
        return self._rng(channel, drone_id).random() < self.spec.drop_rate

    def should_drop_coordination_downstream(self, drone_id: int, now_mono_s: float) -> bool:
        """Gate incoming master coordination topics on a follower node."""
        in_window = self.spec.window_active(now_mono_s) and self.spec.link in ("coordination", "both")
        dropped = self._should_drop(
            channel="coord_dn",
            target_links=("coordination", "both"),
            drone_id=drone_id,
            now_mono_s=now_mono_s,
        )
        if in_window and drone_id in self.spec.faulted_drones:
            self.coord_dn_attempt += 1
            if dropped:
                self.coord_dn_dropped += 1
        return dropped

    def should_drop_coordination_upstream(self, drone_id: int, now_mono_s: float) -> bool:
        """Gate incoming DroneState on master_node so coordination isolation triggers HealthMonitor."""
        in_window = self.spec.window_active(now_mono_s) and self.spec.link in ("coordination", "both")
        dropped = self._should_drop(
            channel="coord_up",
            target_links=("coordination", "both"),
            drone_id=drone_id,
            now_mono_s=now_mono_s,
        )
        if in_window and drone_id in self.spec.faulted_drones:
            self.coord_up_attempt[drone_id] = self.coord_up_attempt.get(drone_id, 0) + 1
            if dropped:
                self.coord_up_dropped[drone_id] = self.coord_up_dropped.get(drone_id, 0) + 1
        return dropped

    def should_drop_offboard_tx(self, drone_id: int, now_mono_s: float) -> bool:
        """Gate one 20 Hz MAVROS setpoint transmission and count attempts vs drops."""
        self.offboard_attempt += 1
        dropped = self._should_drop(
            channel="offboard",
            target_links=("offboard", "both"),
            drone_id=drone_id,
            now_mono_s=now_mono_s,
        )
        if dropped:
            self.offboard_dropped += 1
        else:
            self.offboard_sent += 1
        return dropped

    def stats_dict(self) -> dict:
        """Return JSON-serializable counters observed by this injector instance."""
        return {
            "spec": json.loads(self.spec.to_json()),
            "coord_dn_attempt": self.coord_dn_attempt,
            "coord_dn_dropped": self.coord_dn_dropped,
            "coord_up_attempt": {str(k): v for k, v in sorted(self.coord_up_attempt.items())},
            "coord_up_dropped": {str(k): v for k, v in sorted(self.coord_up_dropped.items())},
            "offboard_attempt": self.offboard_attempt,
            "offboard_dropped": self.offboard_dropped,
            "offboard_sent": self.offboard_sent,
        }
