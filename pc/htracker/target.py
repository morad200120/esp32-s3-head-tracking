"""target.py — which track the head follows (the "identity lock").

The lock is on a track ID, never on a position. It changes ONLY when:
  * the user presses TAB or clicks a face, or
  * the locked track has been unseen for `release_s` (or was deleted).
A missed detection, a ghost, or another face passing by can never move it.
"""

from __future__ import annotations

from .config import TargetConfig
from .tracking import Track, TrackState


class TargetSelector:
    def __init__(self, cfg: TargetConfig) -> None:
        self.cfg = cfg
        self.target_id: int | None = None
        self.auto_switches = 0      # lock moved to another ID without a user command
        self.user_switches = 0
        self.releases = 0

    def _find(self, tracks: list[Track]) -> Track | None:
        for trk in tracks:
            if trk.id == self.target_id:
                return trk
        return None

    def _pick(self, tracks: list[Track]) -> Track | None:
        cands = [k for k in tracks if k.state == TrackState.CONFIRMED]
        if not cands:
            return None
        if self.cfg.pick == "center":
            return min(cands, key=lambda k: (k.cx - 0.5) ** 2 + (k.cy - 0.5) ** 2)
        return max(cands, key=lambda k: k.w * k.h)

    def update(self, tracks: list[Track], t: float) -> Track | None:
        trk = self._find(tracks) if self.target_id is not None else None
        if self.target_id is not None and (
                trk is None or t - trk.last_seen > self.cfg.release_s):
            self.target_id = None
            self.releases += 1
            trk = None
        if self.target_id is None:
            trk = self._pick(tracks)
            if trk is not None:
                self.target_id = trk.id
        return trk

    def cycle(self, tracks: list[Track]) -> int | None:
        """TAB: next CONFIRMED face left-to-right (deterministic order)."""
        cands = sorted((k for k in tracks if k.state == TrackState.CONFIRMED),
                       key=lambda k: (k.cx, k.id))
        if not cands:
            return self.target_id
        ids = [k.id for k in cands]
        if self.target_id in ids:
            nxt = ids[(ids.index(self.target_id) + 1) % len(ids)]
        else:
            nxt = ids[0]
        if nxt != self.target_id:
            self.user_switches += 1
        self.target_id = nxt
        return nxt

    def select_at(self, tracks: list[Track], x: float, y: float) -> int | None:
        """Click (normalised coordinates): lock the smallest track containing it."""
        hits = [k for k in tracks if k.active and k.contains(x, y)]
        if hits:
            chosen = min(hits, key=lambda k: k.w * k.h)
            if chosen.id != self.target_id:
                self.user_switches += 1
            self.target_id = chosen.id
        return self.target_id
