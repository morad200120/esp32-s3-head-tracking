import numpy as np
import pytest

from htracker.config import TargetConfig, TrackingConfig
from htracker.detection import Detection
from htracker.sim import SimNoise, crossing_scene, evaluate
from htracker.target import TargetSelector
from htracker.tracking import INF_COST, FaceTracker, TrackState, hungarian, iou

DT = 1 / 60


def det(cx, cy, h=0.25, score=0.9):
    w = h * 0.8
    return Detection(cx - w / 2, cy - h / 2, w, h, cx, cy + 0.02, score)


def run(tr, frames, t0=0.0):
    t = t0
    for dets in frames:
        tr.update(dets, t)
        t += DT
    return t


# --- assignment ------------------------------------------------------------------
def test_hungarian_optimal_not_greedy():
    # greedy takes (0,0)=1 then (1,1)=10 -> 11; the optimum is 2 + 3 = 5
    cost = np.array([[1.0, 2.0], [3.0, 10.0]])
    assert sorted(hungarian(cost)) == [(0, 1), (1, 0)]


def test_hungarian_rectangular_and_gated():
    cost = np.array([[0.2, INF_COST, 0.9], [INF_COST, INF_COST, INF_COST]])
    assert hungarian(cost) == [(0, 0)]
    assert hungarian(np.zeros((0, 3))) == []
    tall = np.array([[0.5], [0.1], [0.9]])
    assert hungarian(tall) == [(1, 0)]


def test_iou():
    assert iou((0, 0, 1, 1), (0, 0, 1, 1)) == 1.0
    assert iou((0, 0, 1, 1), (2, 2, 1, 1)) == 0.0
    assert iou((0, 0, 2, 1), (1, 0, 2, 1)) == pytest.approx(1 / 3)


# --- lifecycle -----------------------------------------------------------------------
def test_confirmation_needs_consecutive_hits():
    tr = FaceTracker(TrackingConfig(confirm_hits=4))
    run(tr, [[det(0.5, 0.5)]] * 3)
    assert tr.tracks[0].state == TrackState.TENTATIVE
    run(tr, [[det(0.5, 0.5)]], t0=3 * DT)
    assert tr.tracks[0].state == TrackState.CONFIRMED


def test_ghost_is_deleted_on_first_miss():
    tr = FaceTracker(TrackingConfig())
    run(tr, [[det(0.3, 0.3)], [det(0.3, 0.3)], []])
    assert tr.tracks == [] and tr.metrics.ghosts == 1


def test_low_score_detection_does_not_spawn():
    tr = FaceTracker(TrackingConfig(confirm_min_score=0.7))
    tr.update([det(0.5, 0.5, score=0.6)], 0.0)
    assert tr.tracks == []


def test_short_occlusion_keeps_id():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3 + 0.004 * i, 0.5)] for i in range(10)])
    tid = tr.tracks[0].id
    t = run(tr, [[]] * 12, t0=t)                   # 0.2 s occlusion
    assert tr.tracks[0].state == TrackState.LOST
    run(tr, [[det(0.3 + 0.004 * 22, 0.5)]] * 2, t0=t)
    assert [k.id for k in tr.tracks] == [tid]
    assert tr.tracks[0].state == TrackState.CONFIRMED


def test_hibernation_then_reacquire_then_delete():
    tr = FaceTracker(TrackingConfig(lost_s=0.2, hibernate_s=1.0))
    t = run(tr, [[det(0.5, 0.5)]] * 6)
    tid = tr.tracks[0].id
    t = run(tr, [[]] * 30, t0=t)                    # 0.5 s
    assert tr.tracks[0].state == TrackState.HIBERNATED
    t = run(tr, [[det(0.52, 0.5)]], t0=t)
    assert tr.tracks[0].id == tid and tr.metrics.reacquired == 1
    run(tr, [[]] * 90, t0=t)                        # 1.5 s
    assert tr.tracks == [] and tr.metrics.deleted == 1


def test_ids_are_never_reused():
    tr = FaceTracker(TrackingConfig(confirm_hits=1, lost_s=0.05, hibernate_s=0.1))
    tr.update([det(0.5, 0.5)], 0.0)
    first = tr.tracks[0].id
    run(tr, [[]] * 20, t0=DT)
    tr.update([det(0.5, 0.5)], 1.0)
    assert tr.tracks[0].id != first


def test_confirmed_track_does_not_jump_to_other_face_on_dropout():
    """The original bug: target missing for one frame -> the nearest other face is stolen."""
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3, 0.5), det(0.6, 0.5)]] * 10)
    ids = {round(k.cx, 1): k.id for k in tr.tracks}
    run(tr, [[det(0.6, 0.5)]] * 3, t0=t)            # the left face disappears
    right = [k for k in tr.tracks if k.id == ids[0.6]][0]
    left = [k for k in tr.tracks if k.id == ids[0.3]][0]
    assert right.state == TrackState.CONFIRMED and right.cx == pytest.approx(0.6, abs=0.01)
    assert left.state == TrackState.LOST and left.cx == pytest.approx(0.3, abs=0.02)


def test_size_gate_blocks_implausible_match():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.5, 0.5, h=0.3)]] * 6)
    tid = tr.tracks[0].id
    tr.update([det(0.5, 0.5, h=0.08)], t)           # much smaller face at the same spot
    assert [k for k in tr.tracks if k.id == tid][0].state == TrackState.LOST


# --- crossing faces (simulation with ground truth) -------------------------------------
@pytest.mark.parametrize("seed", [1, 2, 3])
@pytest.mark.parametrize("period", [4.0, 2.0])
def test_crossing_faces_no_identity_swap(seed, period):
    r = evaluate(crossing_scene(period), SimNoise(seed=seed), seconds=20)
    assert r.swaps == 0
    assert r.target_switches == 0
    assert r.ghost_tracks_confirmed <= 1


def test_legacy_policy_reproduces_the_bug():
    r = evaluate(crossing_scene(4.0), SimNoise(seed=1), seconds=20, policy="legacy")
    assert r.target_switches > 20


# --- target lock ---------------------------------------------------------------------------
def confirmed_pair():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3, 0.5, h=0.3), det(0.7, 0.5, h=0.2)]] * 6)
    return tr, t


def test_lock_picks_largest_and_holds_through_dropout():
    tr, t = confirmed_pair()
    sel = TargetSelector(TargetConfig(release_s=1.0))
    big = sel.update(tr.tracks, t)
    assert big is not None and big.h > 0.25
    for i in range(20):                              # big face missing for 0.33 s
        tr.update([det(0.7, 0.5, h=0.2)], t + DT * (i + 1))
        assert sel.update(tr.tracks, t + DT * (i + 1)).id == big.id
    assert sel.auto_switches == 0


def test_lock_released_after_timeout():
    tr, t = confirmed_pair()
    sel = TargetSelector(TargetConfig(release_s=0.5))
    first = sel.update(tr.tracks, t).id
    cur = None
    for i in range(60):
        tr.update([det(0.7, 0.5, h=0.2)], t + DT * (i + 1))
        cur = sel.update(tr.tracks, t + DT * (i + 1))
    assert cur.id != first and sel.releases == 1


def test_tab_cycles_left_to_right_deterministically():
    tr, t = confirmed_pair()
    sel = TargetSelector(TargetConfig())
    sel.update(tr.tracks, t)
    order = [sel.cycle(tr.tracks) for _ in range(4)]
    xs = {k.id: k.cx for k in tr.tracks}
    assert order[0] == order[2] and order[1] == order[3] and order[0] != order[1]
    assert {xs[order[0]], xs[order[1]]} == set(xs.values())


def test_click_selects_face_under_cursor():
    tr, t = confirmed_pair()
    sel = TargetSelector(TargetConfig())
    sel.update(tr.tracks, t)
    tid = sel.select_at(tr.tracks, 0.7, 0.5)
    assert [k for k in tr.tracks if k.id == tid][0].cx == pytest.approx(0.7, abs=0.01)
    assert sel.select_at(tr.tracks, 0.02, 0.02) == tid   # click on nothing: unchanged
