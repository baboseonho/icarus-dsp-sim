"""3회차 배경 코드: 드론 여섯 대와 중앙형 지상국.

수업 노트북(lesson.ipynb, 영어판 lesson_en.ipynb)이 `from background import *`로 불러 쓴다. 열어 볼 필요는 없다.
드론 칩은 2회차에 만든 제어기(Onboard)를 돌리고, 카메라 잡음·지연·놓침, 무선 손실, 프로펠러 아래 바람이 모두 켜져 있다.
노트북에서 쓰는 함수(오프셋, 리더-팔로워, 합의 한 걸음, 연결 판정)를 받아서 비행시키고 그린다.

Week-3 background: six drones running the week-2 Onboard with realism on. The notebook supplies
the offsets, follower targets, consensus step and connectivity test; this file flies and plots them.
"""
from __future__ import annotations

import numpy as np

from dsp.live import *  # noqa: F401,F403
from dsp.live import get_engine, filled, table, plt, COLORS, animate, log_cm_axis
from dsp.lang import tr as _t
from dsp.realtime import plotjuggler  # noqa: F401  노트북에서 PlotJuggler 창 열기
from dsp import config as C
from dsp.formation import scatter, ring_graph, star_graph, complete_graph, split_graph, GRAPHS, FormationCentral
from dsp.grading import formation_error, min_pair_distance
from dsp.ref.w2 import Onboard                     # 2회차에 만든 칩 제어기

N = 6
NAMES = C.NAMES[:N]
T_TAKEOFF, T_FORM = 3.0, 25.0
LEGS = [(4.0, [0.5, 0.5, 1.0]), (10.0, [-0.5, 0.3, 1.2]), (16.0, [0.0, -0.4, 1.0])]   # 리더의 세 구간 (출발 시각, 목표)
_GRAPH_NAMES = {"ring": ("고리 (양옆 둘씩)", "ring (two neighbours)"),
                "star": ("별 (모두 cf1과만)", "star (everyone ↔ cf1)"),
                "complete": ("완전 (모두가 모두와)", "complete (all ↔ all)"),
                "split": ("끊김 (삼각형 둘)", "split (two triangles)")}


def _g(name):
    """그래프 이름 (지금 언어로)."""
    return _t(*_GRAPH_NAMES[name])


def warmup():
    """여섯 대짜리 물리 엔진을 미리 한 번 돌려 둔다."""
    from dsp.limits import describe
    eng = get_engine(N, downwash=True)
    eng.reset(N, init_pos=scatter(0))
    for _ in range(10):
        eng.step(np.zeros((N, 4)))
    print(_t(f"시뮬레이터 준비 완료 (드론 {N}대) · {describe()}", f"Simulator ready ({N} drones) · {describe()}"))


def _labels(ax, P, dx=0.07):
    for i in range(len(P)):
        ax.annotate(NAMES[i], P[i, :2], xytext=(5, 5), textcoords="offset points", fontsize=8)


def _xy_labels(ax):
    ax.set_xlabel(_t("x [m] (동쪽)", "x [m] (east)")); ax.set_ylabel(_t("y [m] (북쪽)", "y [m] (north)"))


# 1. 오프셋 대형 ---------------------------------------------------------------------

def show_offsets(hexagon_offsets, line_offsets):
    """내가 만든 육각형과 일렬 오프셋을 그리고, 모양이 맞는지 확인한다."""
    H = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    L = np.asarray(filled(line_offsets(6, 0.6)), float)
    fig, axs = plt.subplots(1, 2, figsize=(9, 4))
    for ax, O, name in ((axs[0], H, "hexagon_offsets(6, 0.8)"), (axs[1], L, "line_offsets(6, 0.6)")):
        if O.ndim == 2 and O.shape[1] >= 2:
            ax.plot(*np.r_[O, O[:1]][:, :2].T if name.startswith("hex") else O[:, :2].T, color="#bbb", lw=1, zorder=1)
            for i in range(len(O)):
                ax.plot(O[i, 0], O[i, 1], "o", color=COLORS[i % 6], ms=12, zorder=2)
            _labels(ax, O)
        ax.plot(0, 0, "+", color="k", ms=12, mew=2)
        ax.annotate(_t("깃발 (대형 중심)", "flag (formation centre)"), (0, 0), xytext=(6, -14), textcoords="offset points", fontsize=8)
        ax.set_xlim(-1.8, 1.8); ax.set_ylim(-1.1, 1.1); ax.set_aspect("equal"); ax.set_title(name)
        _xy_labels(ax)
    plt.tight_layout(); plt.show()
    side = np.linalg.norm(H[1] - H[0]) if H.shape == (6, 3) else np.nan
    gaps = np.diff(L[:, 0]) if L.shape == (6, 3) else np.array([np.nan])
    r = np.linalg.norm(H[:, :2], axis=1).mean() if H.ndim == 2 else np.nan
    table([(_t("육각형 모양", "hexagon shape"), str(H.shape), "(6, 3)", H.shape == (6, 3)),
           (_t("육각형 반지름·변·높이", "hexagon radius · side · height"),
            f"{r:.2f} · {side:.2f} · {np.abs(H[..., -1]).max():.2f}",
            "0.80 · 0.80 · 0", H.shape == (6, 3) and np.allclose(np.linalg.norm(H[:, :2], axis=1), 0.8) and abs(side - 0.8) < 1e-9
            and np.allclose(H[:, 2], 0)),
           (_t("cf1 자리 (각도 0, 동쪽)", "cf1 slot (angle 0, east)"), np.array2string(H[0], precision=2), "[0.8, 0, 0]",
            H.shape == (6, 3) and np.allclose(H[0], [0.8, 0, 0])),
           (_t("일렬 간격과 가운데", "line spacing and centre"), f"{gaps.mean():.2f} · {L[:, 0].mean():+.2f}", "0.60 · 0",
            L.shape == (6, 3) and np.allclose(gaps, 0.6) and abs(L[:, 0].mean()) < 1e-9 and np.allclose(L[:, 1:], 0))],
          header=_t(("항목", "내 결과", "답", ""), ("item", "mine", "answer", "")))


def formation_error_demo(hexagon_offsets):
    """대형 오차: 대형 전체를 옮기면 0, 두 대가 자리를 바꾸면 커진다."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    moved = O + np.array([1.0, 0.5, 1.0])
    swapped = O + np.array([0.0, 0.0, 1.0]); swapped[[0, 3]] = swapped[[3, 0]]
    fig, axs = plt.subplots(1, 2, figsize=(9, 4))
    for ax, P, title in ((axs[0], moved, _t("대형 전체를 (1, 0.5)만큼 옮김", "whole formation moved by (1, 0.5)")),
                         (axs[1], swapped, _t("cf1과 cf4가 자리를 바꿈", "cf1 and cf4 swapped slots"))):
        ax.plot(O[:, 0], O[:, 1], "o", mfc="none", mec="#bbb", ms=14)
        for i in range(6):
            ax.plot(P[i, 0], P[i, 1], "o", color=COLORS[i], ms=11)
        _labels(ax, P)
        e = float(formation_error(P, O))
        ax.set_title(f"{title}\n" + _t(f"대형 오차 e = {100 * e:.0f} cm", f"formation error e = {100 * e:.0f} cm"))
        ax.set_xlim(-1.3, 2.3); ax.set_ylim(-1.2, 1.8); ax.set_aspect("equal")
    plt.tight_layout(); plt.show()


# 2. 리더-팔로워 ------------------------------------------------------------------------

def _world(seed=0, init=None, realism=None, slot=""):
    from dsp.world import World
    realism = realism or C.Realism()
    eng = get_engine(N, wind=realism.wind, gust=realism.gust, downwash=realism.downwash, seed=seed, slot=slot)
    ctrls = [Onboard(eng.mass, eng.inertia) for _ in range(N)]
    init = scatter(seed) if init is None else init
    return World(ctrls, init_pos=init, realism=realism, seed=seed, engine=eng)


def _lf_run(follower_targets, O, seed=0):
    """리더 cf1이 LEGS대로 날고 팔로워가 따라가는 비행. 기록을 돌려준다."""
    w = _world(seed, init=np.c_[O[:, :2] + [0.3, -0.2], np.zeros(N)])
    legs = LEGS

    def gs(w, t):
        if t < 1e-6:
            for nm in w.names:
                w.link[nm].takeoff(1.0, 2.5)
            return
        for tl, p in legs:
            if abs(t - tl) < 1e-6:
                w.link["cf1"].go_to(p, 0.0, 4.0)
        if t >= 3.0 and w.tracker.ready():
            T = np.asarray(filled(follower_targets(w.tracker.positions()[0], O, leader=0)), float)
            for i, nm in enumerate(w.names[1:], start=1):
                w.link[nm].cmd_position(T[i], 0.0)

    w.run(24.0, ground_station=gs)
    a = w.arrays(); w.close()
    return a


def check_follower(follower_targets, hexagon_offsets):
    """② 리더가 cf1일 때와 cf4일 때 모두의 목표를 확인한다."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    rows = []
    for leader, lp in ((0, [1.0, 2.0, 1.0]), (3, [0.0, 0.0, 1.5])):
        T = np.asarray(filled(follower_targets(np.array(lp), O, leader=leader)), float)
        want = np.array(lp) + (O - O[leader])
        rows.append((_t(f"리더 cf{leader + 1}가 {lp}에 있을 때", f"leader cf{leader + 1} at {lp}"),
                     _t(f"모양 {T.shape} · 리더 목표 ", f"shape {T.shape} · leader target ") + np.array2string(T[leader], precision=2),
                     f"(6, 3) · {lp}", T.shape == (6, 3) and np.allclose(T, want)))
    table(rows, header=_t(("입력", "내 결과", "답", ""), ("input", "mine", "answer", "")))


def leader_follower(follower_targets, hexagon_offsets, seed=0, video=True):
    """리더 cf1이 세 구간을 날고, 팔로워는 카메라로 본 리더 위치 + 오프셋 차이를 따라간다."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    a = _lf_run(follower_targets, O, seed)
    e = formation_error(a["p"], O)
    fig, ax = plt.subplots(figsize=(9, 3.4))
    ax.plot(a["t"], 100 * e, color=COLORS[0], lw=1.6)
    for tl, _ in LEGS:
        ax.axvspan(tl, tl + 4.0, color="#f59f00", alpha=0.15, lw=0)
    ax.axhline(10, color="#2f9e44", ls="--", lw=1, label="10 cm")
    ax.set_ylim(0, max(15.0, 110 * float(e.max()))); ax.set_xlabel("t [s]"); ax.set_ylabel(_t("대형 오차 [cm]", "formation error [cm]"))
    ax.set_title(_t("리더-팔로워 (주황: 리더가 움직이는 동안)", "leader-follower (orange: while the leader moves)")); ax.legend(fontsize=8)
    plt.show()
    m = a["t"] > 6
    table([(_t("마지막 대형 오차", "final formation error"), f"{100 * e[-1]:.1f} cm", "< 10 cm", e[-1] < 0.10),
           (_t("리더가 움직이는 동안 가장 큰 오차", "largest error while the leader moves"), f"{100 * e[m].max():.1f} cm", "< 20 cm",
            e[m].max() < 0.20)])
    if video:
        from IPython.display import display
        display(animate(a["t"], a["p"], _t("리더-팔로워 (cf1이 리더)", "leader-follower (cf1 leads)"), lim=1.8, speed=2.0, side="dmin"))
    return a


# 3. 합의 ------------------------------------------------------------------------------

def consensus_picture(k=0.2, graph="ring", seed=1):
    """③ 그림: 핀 여섯 개와 연락망, 그리고 합의 한 걸음에 각 핀이 움직일 화살표 k·Σ(이웃 − 나)."""
    A = np.asarray(GRAPHS[graph](), float)
    X = scatter(seed, box=1.5)[:, :2]
    step = k * (A @ X - np.diag(A.sum(1)) @ X)
    fig, ax = plt.subplots(figsize=(5.6, 5.2))
    for i in range(N):
        for j in range(i + 1, N):
            if A[i, j]:
                ax.plot(*X[[i, j]].T, color="#ccc", lw=1.2, zorder=0)
    for i in range(N):
        ax.plot(*X[i], "o", color=COLORS[i], ms=12, zorder=3)
        ax.plot(*(X[i] + step[i]), "o", color=COLORS[i], ms=10, alpha=0.3, zorder=2)
        if np.linalg.norm(step[i]) > 1e-6:
            ax.annotate("", X[i] + step[i], X[i], arrowprops=dict(arrowstyle="-|>", color=COLORS[i], lw=2), zorder=4)
    _labels(ax, X)
    ax.plot(*X.mean(0), "+", color="k", ms=14, mew=2)
    ax.annotate(_t("평균", "mean"), X.mean(0), xytext=(-12, 10), textcoords="offset points", fontsize=8)
    lim = max(1.8, float(np.abs(np.r_[X, X + step]).max()) + 0.3)
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_aspect("equal"); _xy_labels(ax)
    ax.set_title(_t(f"{_g(graph)}, k = {k}\n진한 점: 지금 핀 · 화살표: 한 걸음 · 옅은 점: 다음 위치",
                    f"{_g(graph)}, k = {k}\nsolid: pins now · arrow: one step · faint: next position"), fontsize=10)
    plt.show()
    far = float(np.linalg.norm(step, axis=1).max())
    print(_t(f"가장 긴 화살표 {100 * far:.0f} cm. 평균(+)은 한 걸음 뒤에도 그대로다: {np.round(X.mean(0), 3)} → {np.round((X + step).mean(0), 3)}",
             f"Longest arrow {100 * far:.0f} cm. The mean (+) stays put after a step: {np.round(X.mean(0), 3)} → {np.round((X + step).mean(0), 3)}"))


def check_consensus(consensus_step):
    """③ 합의 한 걸음을 작은 예로 확인한다."""
    X = np.array([[0.0, 0, 0], [2.0, 0, 0], [0.0, 3, 0]])
    A = np.ones((3, 3)) - np.eye(3)
    X0 = X.copy()
    Xn = np.asarray(filled(consensus_step(X, A, 0.1)), float)
    want = X + 0.1 * (A @ X - np.diag(A.sum(1)) @ X)
    same, changed = _t("그대로", "unchanged"), _t("바뀜", "changed")
    rows = [(_t("세 친구, 모두가 모두와, k = 0.1", "three friends, all ↔ all, k = 0.1"),
             np.array2string(Xn[1], precision=2) + _t(" (두 번째 친구)", " (second friend)"),
             np.array2string(want[1], precision=2), Xn.shape == X.shape and np.allclose(Xn, want)),
            (_t("평균은 그대로", "the mean stays"), np.array2string(Xn.mean(0), precision=3), np.array2string(X.mean(0), precision=3),
             bool(np.allclose(Xn.mean(0), X.mean(0)))),
            (_t("입력 X는 고치지 않는다", "input X is not modified"), same if np.array_equal(X, X0) else changed, same,
             bool(np.array_equal(X, X0)))]
    table(rows, header=_t(("입력", "내 결과", "답", ""), ("input", "mine", "answer", "")))


def consensus_pins(consensus_step, graphs=("ring", "star", "complete", "split"), k=0.1, steps=60, seed=1):
    """지도 위의 핀(대형 중심 추정)만 따로 돌려 본다. 드론 없이 계산만 한다."""
    X0 = scatter(seed, box=1.5)
    fig, axs = plt.subplots(1, len(graphs), figsize=(3.2 * len(graphs), 3.4))
    for ax, g in zip(np.atleast_1d(axs), graphs):
        A = GRAPHS[g]()
        X = X0.copy(); hist = [X]
        for _ in range(steps):
            X = np.asarray(filled(consensus_step(X, A, k)), float); hist.append(X)
        H = np.array(hist)
        for i in range(N):
            for j in range(i + 1, N):
                if A[i, j]:
                    ax.plot(*X0[[i, j], :2].T, color="#ddd", lw=0.8, zorder=0)
            ax.plot(H[:, i, 0], H[:, i, 1], color=COLORS[i], lw=1.2)
            ax.plot(H[0, i, 0], H[0, i, 1], "o", mfc="white", mec=COLORS[i], ms=6)
            ax.plot(H[-1, i, 0], H[-1, i, 1], "o", color=COLORS[i], ms=6)
        ax.set_title(_g(g), fontsize=10); ax.set_aspect("equal"); ax.set_xlim(-1.8, 1.8); ax.set_ylim(-1.8, 1.8)
        ax.set_xticks([]); ax.set_yticks([])
    fig.suptitle(_t(f"핀 여섯 개가 이웃 쪽으로 조금씩 ({steps}번, k = {k}). 회색 선이 '누가 누구를 듣나'",
                    f"Six pins step toward their neighbours ({steps} steps, k = {k}). Grey lines: who listens to whom"), fontsize=10)
    plt.tight_layout(rect=(0, 0, 1, 0.9)); plt.show()


def _is_connected(A):
    """연결 판정 (배경 코드용). 0번에서 출발해 선을 따라 닿는 곳을 센다."""
    A = np.asarray(A) > 0
    seen, frontier = {0}, [0]
    while frontier:
        i = frontier.pop(0)
        for j in np.nonzero(A[i] | A[:, i])[0]:
            if int(j) not in seen:
                seen.add(int(j)); frontier.append(int(j))
    return len(seen) == len(A)


# 4. 연결 판정 ---------------------------------------------------------------------------

def check_connected(is_connected):
    """④ 연결 판정을 여러 그래프로 확인한다."""
    chain = np.zeros((4, 4)); chain[0, 1] = chain[1, 2] = chain[2, 3] = 1
    cases = [(_g("ring"), ring_graph(), True), (_g("star"), star_graph(), True),
             (_g("complete"), complete_graph(), True), (_g("split"), split_graph(), False),
             (_t("한 줄 (0→1→2→3, 한 방향)", "chain (0→1→2→3, one way)"), chain, True),
             (_t("선이 하나도 없음 (3명)", "no lines at all (3 people)"), np.zeros((3, 3)), False)]
    rows = []
    for name, A, want in cases:
        A_ = np.asarray(A) > 0
        got = filled(is_connected(A_ | A_.T))
        rows.append((name, str(bool(got)), str(want), bool(got) == want))
    table(rows, header=_t(("그래프", "내 결과", "답", ""), ("graph", "mine", "answer", "")))


# 5. 합의 비행 ---------------------------------------------------------------------------

def _consensus_run(consensus_step, offsets, graph, k=0.02, seed=0):
    w = _world(seed)
    fc = FormationCentral(offsets, GRAPHS[graph](), k=k, consensus_step=consensus_step)

    def gs(w, t):
        if t < 1e-6:
            for nm in w.names:
                w.link[nm].takeoff(1.0, 2.5)
        elif t >= T_TAKEOFF and w.tracker.ready():
            SP = fc.setpoints(w.tracker.positions())          # 지상국은 카메라가 본 위치만 안다
            for i, nm in enumerate(w.names):
                w.link[nm].cmd_position(SP[i], 0.0)

    w.run(T_TAKEOFF + T_FORM, ground_station=gs)
    a = w.arrays()
    a["form_err"] = formation_error(a["p"], offsets)
    a["dmin"] = min_pair_distance(a["p"])
    a["link"] = (w.link.sent, w.link.dropped)
    a["mocap"] = (w.mocap.samples, w.mocap.missed)
    w.close()
    return a


def _final(a, last=3.0):
    return float(np.mean(a["form_err"][a["t"] >= a["t"][-1] - last]))


def _err_axes(ae):
    ae.axhline(0.10, color="#2f9e44", ls="--", lw=1, label="10 cm"); ae.axvline(T_TAKEOFF, color="#999", lw=0.8)
    ae.set_xlabel("t [s]"); ae.set_ylabel(_t("대형 오차 (로그 눈금)", "formation error (log scale)"))
    log_cm_axis(ae)


def consensus_flight(consensus_step, hexagon_offsets, graph="ring", k=0.02, video=True):
    """흩어진 여섯 대가 이륙한 뒤, 지상국이 이웃끼리 합의해서 육각형을 만든다."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    a = _consensus_run(consensus_step, O, graph, k)
    fig, (ax, ae) = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [1, 1.4]})
    P = a["p"]
    for i in range(N):
        ax.plot(P[:, i, 0], P[:, i, 1], color=COLORS[i], lw=1)
        ax.plot(P[0, i, 0], P[0, i, 1], "x", color=COLORS[i], ms=7)
        ax.plot(P[-1, i, 0], P[-1, i, 1], "o", color=COLORS[i], ms=8)
    _labels(ax, P[-1]); ax.set_aspect("equal"); ax.set_xlim(-2, 2); ax.set_ylim(-2, 2)
    ax.set_title(_t(f"{_g(graph)}: 흩어진 곳(x)에서 대형(o)으로", f"{_g(graph)}: from scattered (x) to formation (o)"))
    ae.semilogy(a["t"], np.maximum(a["form_err"], 1e-3), color=COLORS[0], lw=1.5)
    _err_axes(ae); ae.set_title(_t("대형 오차", "formation error")); ae.legend(fontsize=8)
    plt.tight_layout(); plt.show()
    sent, dropped = a["link"]; samp, miss = a["mocap"]
    table([(_t("마지막 3초 대형 오차", "formation error, last 3 s"), f"{100 * _final(a):.1f} cm", "< 10 cm", _final(a) < 0.10),
           (_t("가장 가까웠던 두 대", "closest two drones"), f"{100 * a['dmin'][a['t'] > T_TAKEOFF].min():.0f} cm",
            _t("참고 (5회차에서 회피)", "for reference (avoidance in session 5)"), None),
           (_t("무선 손실 / 카메라 놓침", "radio drops / camera misses"), f"{dropped}/{sent} · {miss}/{samp}",
            _t("현실 조건 켬", "realism on"), None)])
    if video:
        from IPython.display import display
        display(animate(a["t"], a["p"], _t(f"합의 ({_g(graph)})", f"consensus ({_g(graph)})"), targets=None, lim=2.0, speed=2.5, side="dmin"))
    return a


def compare_graphs(consensus_step, hexagon_offsets, is_connected=None, graphs=("ring", "star", "split"), k=0.02):
    """같은 시작에서 연락망(그래프)만 바꿔 날리고 대형 오차를 겹쳐 그린다.
    is_connected를 주면(4단계에서 만든 ④) 마지막 칸의 연결 판정에 그것을 쓴다."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    check = is_connected or _is_connected
    fig, (ae, *axs) = plt.subplots(1, 1 + len(graphs), figsize=(4 + 3 * len(graphs), 3.8),
                                   gridspec_kw={"width_ratios": [1.6] + [1] * len(graphs)})
    rows = []
    for k_, g in enumerate(graphs):
        a = _consensus_run(consensus_step, O, g, k)
        A = GRAPHS[g]()
        conn = bool(filled(check(A)))
        ae.semilogy(a["t"], np.maximum(a["form_err"], 1e-3), color=COLORS[k_], lw=1.5, label=_g(g))
        P = a["p"]; ax = axs[k_]
        for i in range(N):
            for j in range(i + 1, N):
                if A[i, j]:
                    ax.plot(*P[-1, [i, j], :2].T, color="#ccc", lw=0.8, zorder=0)
            ax.plot(P[:, i, 0], P[:, i, 1], color=COLORS[i], lw=0.8); ax.plot(P[-1, i, 0], P[-1, i, 1], "o", color=COLORS[i], ms=6)
        ax.set_aspect("equal"); ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(_g(g), fontsize=9)
        rows.append((_g(g), f"{100 * _final(a):.1f} cm", _t("이어짐", "connected") if conn else _t("끊김", "split"), None))
    _err_axes(ae); ae.legend(fontsize=8); ae.set_title(_t("연락망만 바꿔서 (회색 선: 연락망)", "only the graph changes (grey: links)"))
    plt.tight_layout(); plt.show()
    table(rows, header=_t(("연락망", "마지막 대형 오차", "연결", ""), ("graph", "final formation error", "connected?", "")))


# 6. k의 한계 ---------------------------------------------------------------------------

def k_limit(consensus_step, ks=(0.1, 0.3, 0.55), graph="ring", steps=30, seed=1):
    """같은 핀을 k만 바꿔 합의시킨다. 고리 그래프는 k가 0.5를 넘으면 모이지 않고 튄다."""
    A = GRAPHS[graph]()
    L = np.diag(A.sum(1)) - A
    lam = float(np.linalg.eigvalsh(L).max())
    X0 = scatter(seed, box=1.5)
    fig, ax = plt.subplots(figsize=(8, 3.6))
    for c, k in enumerate(ks):
        X = X0.copy(); spread = []
        for _ in range(steps + 1):
            spread.append(float(np.sqrt(np.mean(np.sum((X - X.mean(0)) ** 2, 1)))))
            X = np.asarray(filled(consensus_step(X, A, k)), float)
        ax.semilogy(spread, "o-", ms=3, color=COLORS[c], label=f"k = {k}" + ("  (k·λ < 2)" if k * lam < 2 else "  (k·λ > 2)"))
    ax.set_xlabel(_t("합의 걸음 수", "consensus steps")); ax.set_ylabel(_t("핀이 흩어진 정도 (로그 눈금)", "pin spread (log scale)"))
    log_cm_axis(ax)
    ax.set_title(_t(f"{_g(graph)}: λ_max = {lam:.0f}, 그래서 k < 2/λ_max = {2 / lam:.2f}이어야 모인다",
                    f"{_g(graph)}: λ_max = {lam:.0f}, so k < 2/λ_max = {2 / lam:.2f} to converge"))
    ax.legend(fontsize=8); plt.show()


# 7. 미션 ------------------------------------------------------------------------------

def mission(consensus_step, hexagon_offsets, follower_targets):
    """오늘의 미션: 비행 시험 다섯 가지 (현실 조건 켬)."""
    O = np.asarray(filled(hexagon_offsets(6, 0.8)), float)
    runs = {g: _consensus_run(consensus_step, O, g) for g in ("ring", "star", "split")}
    sent, dropped = runs["ring"]["link"]; samp, miss = runs["ring"]["mocap"]
    lf = _lf_run(follower_targets, O)
    e_lf = formation_error(lf["p"], O)
    rows = [(_t("흩어짐 → 육각형 (고리 그래프)", "scattered → hexagon (ring graph)"), f"{100 * _final(runs['ring']):.1f} cm", "< 10 cm",
             _final(runs["ring"]) < 0.10),
            (_t("현실 조건: 무선 손실·카메라 놓침이 있었다", "realism: radio drops and camera misses happened"),
             f"{dropped}/{sent} · {miss}/{samp}", "> 0", dropped > 0 and miss > 0),
            (_t("별 그래프도 모인다", "star graph converges too"), f"{100 * _final(runs['star']):.1f} cm", "< 10 cm", _final(runs["star"]) < 0.10),
            (_t("끊긴 그래프는 하나로 못 모인다", "split graph can't become one"), f"{100 * _final(runs['split']):.1f} cm", "> 20 cm",
             _final(runs["split"]) > 0.20),
            (_t("리더-팔로워 마지막 대형 오차", "leader-follower final error"), f"{100 * e_lf[-1]:.1f} cm", "< 10 cm", e_lf[-1] < 0.10),
            (_t("리더-팔로워 움직이는 동안 최대", "leader-follower max while moving"), f"{100 * e_lf[lf['t'] > 6].max():.1f} cm", "< 20 cm",
             e_lf[lf["t"] > 6].max() < 0.20)]
    table(rows)
    print(_t("미션 성공! 여섯 칸 모두 통과했어요." if all(r[3] for r in rows) else "아직 빨간 칸이 있어요. 해당 단계로 돌아가 보세요.",
             "Mission complete! All six rows passed." if all(r[3] for r in rows) else "Some rows are still red. Go back to that step."))


# 실시간 비행 ---------------------------------------------------------------------------

def live(consensus_step, hexagon_offsets, line_offsets, window=False, duration=180.0, seed=0):
    """여섯 대를 1배속으로 띄우고, 비행 중에 합의 이득 k, 통신 그래프, 대형을 바꿔 본다.

    노트북 그래프와 PlotJuggler(/swarm/...)에 대형 오차, 가장 가까운 두 대, 높이가 실시간으로 나온다.
    """
    from dsp.realtime import LiveSession, window_viewer
    from dsp.formation import triangle_offsets
    forms = {"hexagon": hexagon_offsets, "line": line_offsets, "triangle": triangle_offsets}
    O = {k: np.asarray(filled(f(N)), float) for k, f in forms.items()}

    def fly(s):
        w = _world(seed, slot="live")
        cur = {"form": s.values["formation"], "graph": s.values["graph"]}
        fc = FormationCentral(O[cur["form"]], GRAPHS[cur["graph"]](), k=s.values["k"], consensus_step=consensus_step)

        def gs(w, t):
            v = s.values
            if t < 1e-6:
                for nm in w.names:
                    w.link[nm].takeoff(1.0, 2.5)
                return
            fc.k = v["k"]
            if v["graph"] != cur["graph"]:
                cur["graph"] = v["graph"]; fc.A = np.asarray(GRAPHS[cur["graph"]](), float)
            if v["formation"] != cur["form"]:
                cur["form"] = v["formation"]; fc.set_offsets(O[cur["form"]])
            if t >= T_TAKEOFF and w.tracker.ready():
                P = w.tracker.positions()
                SP = fc.setpoints(P)
                for i, nm in enumerate(w.names):
                    w.link[nm].cmd_position(SP[i], 0.0)
                s.emit(t, form_err_cm=100 * float(formation_error(P, O[cur["form"]])),
                       dmin=float(min_pair_distance(P)), z=P[:, 2], k=fc.k)

        try:
            w.run(duration, ground_station=gs, realtime=True, viewer=window_viewer(window), until=lambda w: s.stopped)
        finally:
            w.close()

    return LiveSession(
        fly, group="swarm", duration=duration,
        sliders={"k": (0.02, 0.0, 0.3, 0.005)},
        choices={"graph": ([(_g(g), g) for g in ("ring", "star", "complete", "split")], "ring"),
                 "formation": ([(_t("육각형", "hexagon"), "hexagon"), (_t("일렬", "line"), "line"),
                                (_t("삼각형", "triangle"), "triangle")], "hexagon")},
        labels={"k": _t("합의 이득 k", "consensus gain k"), "graph": _t("통신 그래프", "comm graph"),
                "formation": _t("대형", "formation"), "form_err_cm": _t("대형 오차", "formation error"),
                "dmin": _t("가장 가까운 두 대", "closest two drones"), **{f"z_{i}": NAMES[i] for i in range(N)}},
        panels=[(_t("대형 오차: k, 그래프, 대형을 바꿔 보세요", "formation error: change k, graph, formation"), ["form_err_cm"], "cm"),
                (_t("가장 가까운 두 대 (5회차 전까지는 회피가 없다)", "closest two drones (no avoidance until session 5)"), ["dmin"], "m"),
                (_t("여섯 대의 높이", "height of all six"), [f"z_{i}" for i in range(N)], "m")],
    ).start()
