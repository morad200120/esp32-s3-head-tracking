"""Face switching, without hardware: the number on the box, TAB, click, and a lock that
must not change its mind on the way (the bug of the previous versions)."""

import ctypes
import time

import cv2
import numpy as np
import pytest

import htracker.app as app_module
from htracker.app import UiKeys
from htracker.camera import FramePacket
from htracker.config import Config, TargetConfig, TrackingConfig
from htracker.detection import Detection
from htracker.pipeline import InferenceWorker
from htracker.sim import SimDetector, SimNoise, crossing_scene
from htracker.stats import StageStats
from htracker.target import TargetSelector
from htracker.tracking import FaceTracker, TrackState

DT = 1 / 60
FACES = {1: (0.15, 0.5, 0.30), 2: (0.5, 0.5, 0.25), 3: (0.85, 0.5, 0.25)}   # gid: cx, cy, h


def det(cx, cy, h=0.25, score=0.9):
    w = h * 0.8
    return Detection(cx - w / 2, cy - h / 2, w, h, cx, cy + 0.02, score)


def all_faces(*hidden):
    return [det(cx, cy, h) for gid, (cx, cy, h) in FACES.items() if gid not in hidden]


def run(tr, frames, t0=0.0):
    t = t0
    for dets in frames:
        tr.update(dets, t)
        t += DT
    return t


def track_at(tracks, cx):
    return next(k for k in tracks if abs(k.cx - cx) < 0.03)


def three_faces():
    tr = FaceTracker(TrackingConfig())
    return tr, run(tr, [all_faces()] * 6)


# --- the number on the box ---------------------------------------------------------------
def test_the_number_is_the_same_when_the_face_comes_back():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.5, 0.5)]] * 10)
    first = tr.tracks[0].label
    t = run(tr, [[]] * int(4.0 / DT), t0=t)            # gone for 4 s: the track is deleted
    assert tr.tracks == []
    run(tr, [[det(0.5, 0.5)]] * 6, t0=t)
    assert tr.tracks[0].label == first == 1


def test_numbers_do_not_shift_while_the_faces_are_there():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3, 0.5), det(0.7, 0.5)]] * 10)
    t = run(tr, [[det(0.7, 0.5)]] * 20, t0=t)          # the first face hidden for 0.33 s
    run(tr, [[det(0.3, 0.5), det(0.7, 0.5)]] * 3, t0=t)
    assert [k.label for k in sorted(tr.tracks, key=lambda k: k.cx)] == [1, 2]


def test_a_freed_number_goes_to_the_next_face_while_ids_stay_unique():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3, 0.5), det(0.7, 0.5)]] * 10)
    left, right = sorted(tr.tracks, key=lambda k: k.cx)
    assert (left.label, right.label) == (1, 2)
    t = run(tr, [[det(0.7, 0.5)]] * int(4.0 / DT), t0=t)   # face 1 leaves for good
    run(tr, [[det(0.2, 0.5), det(0.7, 0.5)]] * 6, t0=t)   # somebody else arrives
    new, kept = sorted(tr.tracks, key=lambda k: k.cx)
    assert kept.id == right.id and kept.label == 2
    assert new.label == 1 and new.id not in (left.id, right.id)


def test_a_ghost_never_takes_a_number():
    tr = FaceTracker(TrackingConfig())
    run(tr, [[det(0.5, 0.5)], [det(0.5, 0.5), det(0.8, 0.5)], [det(0.5, 0.5)]])
    assert tr.metrics.ghosts == 1 and tr.tracks[0].label is None     # not confirmed yet
    run(tr, [[det(0.5, 0.5)]] * 3)
    assert tr.tracks[0].label == 1
    run(tr, [[det(0.5, 0.5), det(0.8, 0.5)]] * 6)
    assert track_at(tr.tracks, 0.8).label == 2          # the ghost did not consume it


# --- TAB and click on the selector --------------------------------------------------------
def test_tab_goes_one_face_to_the_right_and_wraps_around():
    tr, t = three_faces()
    sel = TargetSelector(TargetConfig())
    assert sel.update(tr.tracks, t).cx == pytest.approx(0.15)    # the biggest face, as always
    order = [sel.cycle(tr.tracks) for _ in range(4)]
    xs = {k.id: round(k.cx, 2) for k in tr.tracks}
    assert [xs[i] for i in order] == [0.5, 0.85, 0.15, 0.5]
    assert sel.user_switches == 4


def test_tab_from_a_face_that_is_momentarily_lost_goes_on_to_the_next_one():
    tr, t = three_faces()
    sel = TargetSelector(TargetConfig())
    sel.update(tr.tracks, t)
    chosen = sel.cycle(tr.tracks)                       # middle face
    run(tr, [all_faces(2)] * 5, t0=t)                   # missed for 5 frames: LOST
    assert sel.target_id == chosen
    assert track_at(tr.tracks, 0.5).state == TrackState.LOST
    assert sel.cycle(tr.tracks) == track_at(tr.tracks, 0.85).id   # not back to the first one


def test_tab_reaches_a_face_that_is_momentarily_lost():
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.3, 0.5), det(0.7, 0.5)]] * 6)
    sel = TargetSelector(TargetConfig())
    first = sel.update(tr.tracks, t).id
    run(tr, [[det(0.3, 0.5)]], t0=t)                  # the other face missed for one frame
    assert track_at(tr.tracks, 0.7).state == TrackState.LOST
    assert sel.cycle(tr.tracks) == track_at(tr.tracks, 0.7).id != first


def test_a_click_on_an_overlapping_face_selects_the_one_under_the_cursor():
    """Found in the simulated UI loop: the small face (lost, so only predicted) overlapped the
    big one, and a click in the middle of the big one picked the small one."""
    tr = FaceTracker(TrackingConfig())
    t = run(tr, [[det(0.49, 0.45, h=0.26), det(0.49, 0.55, h=0.22)]] * 6)
    big, small = sorted(tr.tracks, key=lambda k: k.h, reverse=True)
    sel = TargetSelector(TargetConfig())
    assert sel.update(tr.tracks, t).id == big.id
    assert sel.cycle(tr.tracks) == small.id
    run(tr, [[det(0.49, 0.45, h=0.26)]], t0=t)         # the small one is lost for a frame
    assert sel.select_at(tr.tracks, 0.49, 0.45) == big.id
    run(tr, [[det(0.49, 0.45, h=0.26), det(0.49, 0.55, h=0.22)]] * 2, t0=t + DT)
    assert sel.select_at(tr.tracks, 0.49, 0.55) == small.id   # and the other way round


def test_a_chosen_face_only_hidden_never_gives_the_lock_away():
    """The 'changes its mind' bug: the chosen face is hidden for a moment and the head
    goes back to the first face."""
    tr, t = three_faces()
    sel = TargetSelector(TargetConfig())                # release_s = 2 s
    first = sel.update(tr.tracks, t).id
    chosen = sel.cycle(tr.tracks)
    for i in range(int(2.6 / DT)):                      # hidden for 2.6 s: longer than release_s
        t_i = t + DT * (i + 1)
        tr.update(all_faces(2), t_i)
        assert sel.update(tr.tracks, t_i).id == chosen
    assert tr.metrics.deleted == 0
    run(tr, [all_faces()] * 2, t0=t + 2.6)
    assert sel.update(tr.tracks, t + 2.6 + 3 * DT).id == chosen   # back: still the chosen one
    assert sel.auto_switches == 0 and sel.releases == 0


def test_a_click_keeps_its_face_through_a_dropout_too():
    tr, t = three_faces()
    sel = TargetSelector(TargetConfig())
    sel.update(tr.tracks, t)
    chosen = sel.select_at(tr.tracks, 0.85, 0.5)
    t = run(tr, [all_faces(3)] * int(2.5 / DT), t0=t)
    assert sel.update(tr.tracks, t).id == chosen
    assert sel.select_at(tr.tracks, 0.02, 0.02) == chosen        # click on nothing: unchanged


def test_a_chosen_face_gone_for_good_frees_the_lock():
    tr, t = three_faces()
    sel = TargetSelector(TargetConfig())
    sel.update(tr.tracks, t)
    chosen = sel.cycle(tr.tracks)
    t = run(tr, [all_faces(2)] * int(4.0 / DT), t0=t)    # gone 4 s: its track is deleted
    cur = sel.update(tr.tracks, t)
    assert cur.id != chosen and cur.id == track_at(tr.tracks, 0.15).id
    assert sel.releases == 1 and sel.auto_switches == 1


# --- the whole chain: UI request -> worker -> track -> error sent to the ESP --------------
class Scene:
    """Three still faces; `missing` lists the ones the detector does not see."""

    def __init__(self):
        self.missing, self.t = set(), 0.0

    def on_frame(self, pkt):
        self.t = pkt.t_capture

    def detect(self, image=None):
        return [det(cx, cy, h) for gid, (cx, cy, h) in FACES.items() if gid not in self.missing]


class Clock:
    def __init__(self):
        self.t, self.seq = 100.0, 0

    def frame(self, worker, n=1):
        for _ in range(n):
            res = worker.process(FramePacket(self.seq, np.zeros((40, 64, 3), np.uint8), self.t))
            self.seq += 1
            self.t += DT
        return res


def make_worker():
    sent, scene = [], Scene()
    worker = InferenceWorker(Config(), None, scene, None, StageStats(),
                             type("Esp", (), {"submit_error": staticmethod(
                                 lambda dx, dy, ts: sent.append((dx, dy)))})())
    return worker, scene, sent


def test_tab_moves_the_lock_and_the_error_one_face_at_a_time():
    w, _, sent = make_worker()
    clk = Clock()
    r = clk.frame(w, 12)
    assert [t.label for t in sorted(r.tracks, key=lambda t: t.box[0])] == [1, 2, 3]
    assert r.error[0] < -0.5                           # face 1 (left) is followed
    for x, dx in ((0.5, 0.0), (0.85, 0.5), (0.15, -0.5)):   # TAB: 2, 3, then round to 1
        w.request_cycle()
        r = clk.frame(w)
        assert r.target_id == next(t.id for t in r.tracks if abs(t.box[0] + t.box[2] / 2 - x) < 0.03)
        assert r.error[0] == pytest.approx(2 * x - 1, abs=0.05)   # the error is the new face's at once
    assert sent[-1][0] == pytest.approx(2 * 0.15 - 1, abs=0.05)


def test_click_selects_the_face_under_the_cursor_and_nothing_else():
    w, _, _ = make_worker()
    clk = Clock()
    r = clk.frame(w, 12)
    w.request_select(0.85, 0.5)
    r = clk.frame(w)
    assert r.target_id == next(t.id for t in r.tracks if t.label == 3)
    w.request_select(0.35, 0.05)                       # between the faces: nothing happens
    assert clk.frame(w).target_id == r.target_id
    w.request_select(0.22, 0.62)                       # on the edge of face 1
    r = clk.frame(w)
    assert r.target_id == next(t.id for t in r.tracks if t.label == 1)


def test_the_error_sent_to_the_esp_stops_and_resumes_on_the_same_face():
    w, scene, sent = make_worker()
    clk = Clock()
    clk.frame(w, 12)
    w.request_cycle()                                  # face 2
    clk.frame(w)
    before = len(sent)
    scene.missing.add(2)
    for _ in range(int(2.4 / DT)):                     # face 2 hidden for 2.4 s
        r = clk.frame(w)
        assert r.target_id is not None and r.error is None
    assert len(sent) == before                         # the ESP gets nothing: it holds
    scene.missing.clear()
    r = clk.frame(w)
    assert r.error == pytest.approx((0.0, 0.0), abs=0.05)   # and then follows face 2 again


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_the_chosen_face_is_never_swapped_for_the_other_one(seed):
    """Two faces crossing each other with dropouts, occlusions and ghosts."""
    det_ = SimDetector(crossing_scene(4.0), SimNoise(seed=seed))
    tr, sel = FaceTracker(TrackingConfig()), TargetSelector(TargetConfig())
    switch, followed, changes = int(3 / DT), None, 0
    for i in range(int(14 / DT)):
        t = i * DT
        det_.t = t
        tracks = tr.update(det_.detect(), t)
        if i == switch:
            sel.update(tracks, t)
            sel.cycle(tracks)                          # the user chooses the other face
        tgt = sel.update(tracks, t)
        if i > switch + 120 and tgt is not None and tgt.detection is not None:
            gid = det_.provenance.get(id(tgt.detection))
            if gid:
                changes += followed is not None and gid != followed
                followed = gid
    assert followed is not None and changes == 0


# --- the real UI loop (app.run), with a scripted keyboard and mouse instead of the window ---
class Keyboard:
    """What app.run() really sees on Windows. waitKey() gives the code of ONE key message per
    call (OpenCV: one per WM_CHAR) and "no key" in between, even while the key is held: Windows
    repeats a held key every 33 ms, half a second after the press. is_down() is what the OS
    answers about the physical key. In the loop the clock is the real one; alone it advances
    8 ms per step()."""

    LOOP_S = 0.008

    def __init__(self, *held: tuple[int, float, float]) -> None:        # key, pressed at, released at
        self.held = held
        self.queue: list[tuple[float, int]] = []
        for key, t_down, t_up in held:
            self.queue.append((t_down, key))
            for n in range(1, int(max(0.0, t_up - t_down - 0.5) * 30) + 1):
                if t_down + 0.5 + n / 30.0 < t_up:                     # repeats while it is held
                    self.queue.append((t_down + 0.5 + n / 30.0, key))
        self.t = 0.0
        self.tab_messages = 0

    def step(self, now: float | None = None) -> int:
        self.t = now if now is not None else self.t + self.LOOP_S
        if self.queue and self.queue[0][0] <= self.t:
            key = self.queue.pop(0)[1]
            self.tab_messages += key == 9
            return key
        return 255

    def is_down(self, vk: int) -> bool:
        return any(vk in (k, k ^ 0x20) and a <= self.t < b for k, a, b in self.held)


def drive_ui(monkeypatch, edge_detection=True):
    """app.run() in simulation. The script: TAB held for a second at 0.8 s (so Windows repeats
    it 14 times), a click on the face that is NOT being followed at 2.0 s, Q at 2.6 s."""
    import htracker.app as app

    cfg = Config()
    cfg.display.width = 320
    made, clicked, mouse = [], [], {}
    kb = Keyboard((9, 0.8, 1.8))
    real_keys = app.UiKeys

    class Recorder(InferenceWorker):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            made.append(self)

    class NoEdgeDetection:                            # the UI loop as it was before
        pressed = staticmethod(lambda key, now=None: None if key == 255 else key)

    monkeypatch.setattr(app, "InferenceWorker", Recorder)
    if edge_detection:
        monkeypatch.setattr(app, "UiKeys", lambda: real_keys(is_down=kb.is_down))
    else:
        monkeypatch.setattr(app, "UiKeys", NoEdgeDetection)
    monkeypatch.setattr(app.cv2, "namedWindow", lambda *a, **k: None)
    monkeypatch.setattr(app.cv2, "setMouseCallback", lambda _n, cb, *a: mouse.update(cb=cb))
    monkeypatch.setattr(app.cv2, "imshow", lambda *_a: None)
    monkeypatch.setattr(app.cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(app.cv2, "getWindowProperty", lambda *_a: 1.0)
    t0 = time.perf_counter()

    def wait_key(_delay):
        t = time.perf_counter() - t0
        if t >= 2.0 and not clicked:
            res = made[0]._results.peek()
            others = ([k for k in res.tracks if k.state == TrackState.CONFIRMED
                       and k.id != res.target_id] if res is not None else [])
            if others:
                k = others[0]
                height = round(res.image.shape[0] * cfg.display.width / res.image.shape[1])
                mouse["cb"](cv2.EVENT_LBUTTONDOWN,     # on the centre of that face, in image pixels
                            int((k.box[0] + k.box[2] / 2) * cfg.display.width),
                            int((k.box[1] + k.box[3] / 2) * height), 0, None)
                clicked.append(k.id)
        if t >= 2.6:
            return ord("q")
        return kb.step(t)

    monkeypatch.setattr(app.cv2, "waitKey", wait_key)
    assert app.run(cfg, sim=True) == 0
    return made[0], clicked[0], kb


def test_in_the_real_ui_loop_a_held_tab_cycles_once_and_the_click_selects_that_face(monkeypatch):
    w, clicked, kb = drive_ui(monkeypatch)
    assert w.error is None
    assert kb.tab_messages == 15                         # the press and 14 repeats reached the loop
    assert w.selector.user_switches == 2                 # one for the whole TAB press, one for the click
    assert w.selector.target_id == clicked and w.selector.manual
    assert w.selector.auto_switches == 0


def test_without_edge_detection_the_same_script_goes_mad(monkeypatch):
    """Why UiKeys exists: one TAB held a second used to cycle once per Windows repeat."""
    w, _, kb = drive_ui(monkeypatch, edge_detection=False)
    assert kb.tab_messages == 15 and w.selector.user_switches == 16


# --- keyboard -----------------------------------------------------------------------------
def pressings(kb: Keyboard, is_down=None) -> list[float]:
    """When the key acts while `kb` runs its script (until 1.2 s)."""
    keys = UiKeys(is_down=is_down if is_down is not None else kb.is_down)
    out = []
    while kb.t < 1.2:
        if keys.pressed(kb.step(), kb.t) is not None:
            out.append(round(kb.t, 4))
    return out


def test_a_key_held_down_acts_once():
    """Through what waitKey() really does: one code per key message, "no key" in between."""
    assert len(pressings(Keyboard((9, 0.0, 1.0)))) == 1


def test_two_presses_count_twice_even_if_the_loop_never_sees_the_release():
    """Two taps 14 ms apart: the key is down at every loop, so the OS alone cannot tell them
    from a repeat. Windows never repeats a key sooner than a quarter of a second."""
    assert pressings(Keyboard((9, 0.0, 0.012), (9, 0.014, 1.0))) == pytest.approx([0.008, 0.016])


def test_a_deliberate_second_press_is_never_swallowed():
    kb = Keyboard((9, 0.0, 0.1), (9, 0.303, 0.4), (9, 0.603, 0.7))
    assert pressings(kb) == pytest.approx([0.008, 0.304, 0.608])


def test_a_key_that_is_already_down_when_its_first_message_arrives_is_a_repeat():
    """The user holds TAB, then gives the window the focus with a click: what follows is a
    repeat, not a new press."""
    kb = Keyboard((9, 0.0, 1.0))
    kb.queue.pop(0)                                     # the press itself is never seen
    assert pressings(kb) == []


def test_without_the_os_answer_a_burst_of_the_same_key_is_still_cut_down():
    """Not Windows, or a tool that posts key messages without touching the keyboard: the first
    repeat gets through, the rest of the burst (one every 33 ms) does not."""
    got = pressings(Keyboard((9, 0.0, 1.0)), is_down=lambda _vk: None)
    assert 1 <= len(got) <= 2


def test_a_fast_deliberate_double_tap_counts_twice():
    """Two presses 70 ms apart, release included: faster than Windows can repeat, so it is a person."""
    assert pressings(Keyboard((9, 0.0, 0.03), (9, 0.07, 0.1))) == pytest.approx([0.008, 0.072])


@pytest.mark.skipif(not hasattr(ctypes, "windll"), reason="Windows only")
def test_the_os_answer_about_a_down_key():
    """GetAsyncKeyState returns a SHORT: ctypes hands it over as a 32-bit int, so a key that is
    down reads -32768 or 32768 (or 0xFFFF8000), and "up" may still have the low bit set."""
    user32 = ctypes.windll.user32
    answers = {-32768: True, 0xFFFF8000: True, 32768: True, 0xFFFF: True, 0: False, 1: False}
    with pytest.MonkeyPatch.context() as mp:
        for answer, expected in answers.items():
            mp.setattr(user32, "GetAsyncKeyState", lambda _vk, a=answer: a)
            assert app_module._os_key_down(9) is expected, answer
    assert app_module._os_key_down(0x87) is False         # VK_F24: the real OS, a key nobody presses


def test_the_virtual_keys_of_a_letter():
    assert app_module._vks(ord("q")) == (0x51, ord("q"))
    assert app_module._vks(9) == (9,) and app_module._vks(32) == (32,)
