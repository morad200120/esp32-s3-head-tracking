"""target.py — which track the head follows (the "identity lock").

The lock is on a track ID, never on a position. It changes ONLY when:
  * the user presses TAB or clicks a face, or
  * the locked track was deleted, or
  * a face chosen AUTOMATICALLY has been unseen for `release_s`.
A face chosen by the user keeps the lock while it is merely hidden: the head waits
for it and never goes back to the previous face on its own. A missed detection,
a ghost, or another face passing by can never move the lock.
"""

from __future__ import annotations

from .config import TargetConfig
from .tracking import Track, TrackState


class TargetSelector:
    def __init__(self, cfg: TargetConfig) -> None:
        self.cfg = cfg
        self.target_id: int | None = None
        self.manual = False       # TAB/click chose this face: only its track being deleted moves the lock
        self.auto_switches = 0    # lock moved to another ID without a user command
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
        previous = self.target_id
        if self.target_id is not None and (
                trk is None or (not self.manual and t - trk.last_seen > self.cfg.release_s)):
            self.target_id, self.manual = None, False
            self.releases += 1
            trk = None
        if self.target_id is None:
            trk = self._pick(tracks)
            if trk is not None:
                self.target_id = trk.id
                if previous is not None and trk.id != previous:
                    self.auto_switches += 1
        return trk

    def cycle(self, tracks: list[Track]) -> int | None:
        """TAB: the next face to the right of the current one (wrapping past the edge). Every
        face counts by its predicted position, the current one too, as long as it is merely
        lost (seen within `lost_s`): TAB always moves on, never falls back to the first face,
        and a face missed for a few frames is still reachable."""
        order = sorted((k for k in tracks if k.active), key=lambda k: (k.cx, k.id))
        pos = next((i for i, k in enumerate(order) if k.id == self.target_id), -1)
        nxt = order[0].id if order else self.target_id
        for k in order[pos + 1:] if pos >= 0 else []:
            nxt = k.id
            break
        if nxt != self.target_id:
            self.user_switches += 1
        self.target_id, self.manual = nxt, True
        return nxt

    def select_at(self, tracks: list[Track], x: float, y: float) -> int | None:
        """Click (normalised coordinates): the face whose centre is nearest to the point, in
        units of that face's size. Faces may overlap, so "the smallest box containing the
        point" would now and then pick a face the cursor is only grazing."""
        hits = [k for k in tracks if k.active and k.contains(x, y)]
        if hits:
            chosen = min(hits, key=lambda k: ((x - k.cx) / k.w) ** 2 + ((y - k.cy) / k.h) ** 2)
            if chosen.id != self.target_id:
                self.user_switches += 1
            self.target_id, self.manual = chosen.id, True
        return self.target_id
