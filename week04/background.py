"""4회차 배경 코드: ROS 2로 나눈 군집을 노트북 안에서 띄운다.

수업 노트북(lesson.ipynb, 영어판 lesson_en.ipynb)이 `from background import *`로 불러 쓴다. 열어 볼 필요는 없다.

    [sim_bridge, mocap, link]  ← 하위 프로세스 (ros2 launch, 시뮬레이터 쪽)
    [agent_cf1 … agent_cf6, commander, 감시 노드]  ← 이 노트북 안 (내가 채운 Agent)

노트북에서 AgentBase를 이어받아 세 곳(① 이웃, ② 콜백, ③ 타이머)을 채우면, 여기서 그 노드 여섯 개를
띄우고 비행시키며 그래프를 실시간으로 그린다.

Week-4 background: runs the simulator side of the ROS 2 graph in a subprocess and the
member's six agent nodes, the commander and a monitor inside the notebook, with a live plot.
"""
from __future__ import annotations

import time
import os
from pathlib import Path

import numpy as np

from dsp.live import *  # noqa: F401,F403
from dsp.live import filled, table, plt, COLORS, BlankError
from dsp.lang import tr as _t

try:
    import rclpy
    from std_msgs.msg import String               # 몸풀기에서 쓰는 글자 메시지
    from geometry_msgs.msg import PoseStamped
    from dsp_ros.agent_base import AgentBase, STALE  # noqa: F401
    from dsp_ros.common import NAMES, now_s, pose_to_np, np_to_pose, make_executor  # noqa: F401
    from dsp_ros.notebook_run import NotebookSwarm, ros_up, rate, String as _S
except ImportError as e:            # VS Code가 ROS 2 환경 없이 열렸을 때
    raise ImportError(_t("ROS 2 환경이 안 잡혀 있어요. 터미널에서 `dsp`를 친 다음 `code .`로 VS Code를 다시 여세요. ",
                         "ROS 2 is not loaded. In a terminal type `dsp`, then `code .` to reopen VS Code. ")
                      + f"({e})") from None

from dsp.formation import GRAPHS
from dsp.grading import formation_error, min_pair_distance
from dsp.realtime import plotjuggler  # noqa: F401  노트북에서 PlotJuggler 창 열기
from dsp.ref.w3 import consensus_step, FORMATIONS          # 3회차 기준 구현

REPO = Path(__file__).resolve().parent.parent
N = 6
_GRAPH_NAMES = {"ring": ("고리", "ring"), "star": ("별", "star"), "complete": ("완전", "complete"), "split": ("끊김", "split")}


def _g(name):
    return _t(*_GRAPH_NAMES[name])


def warmup():
    from dsp.limits import describe
    ros_up()
    dom = os.environ.get("ROS_DOMAIN_ID", "0")
    print(_t(f"ROS 2 준비 완료 (ROS_DOMAIN_ID={dom}, 이 노트북 안에서만 통신) · {describe()}",
             f"ROS 2 ready (ROS_DOMAIN_ID={dom}, talks only inside this laptop) · {describe()}"))


# 0. 몸풀기 ----------------------------------------------------------------------------

def node(name):
    """노드 하나를 만든다 (무전기를 든 사람 한 명)."""
    ros_up()
    return rclpy.create_node(name)


def spin_for(seconds, *nodes):
    """노드들을 seconds초 동안 돌린다. 그동안 타이머가 울리고 콜백이 불린다. 끝나면 노드를 내린다."""
    exe = make_executor()
    for n in nodes:
        exe.add_node(n)
    t_end = time.monotonic() + seconds
    try:
        while time.monotonic() < t_end:
            exe.spin_once(timeout_sec=0.02)
    finally:
        for n in nodes:
            exe.remove_node(n)
            n.destroy_node()


def _blank_msg(e):
    if isinstance(e, BlankError):
        return _t("✍️ 아직 채우지 않은 빈칸(___)이 있어요. 위 셀의 ___ 를 채우고 그 셀부터 다시 실행하세요.",
                  "✍️ A blank (___) is still empty. Fill in the ___ in the cell above and run from that cell again.")
    if isinstance(e, NotImplementedError):
        return _t(f"✍️ 아직 만들지 않은 부분이 있어요: {e}", f"✍️ This part is not written yet: {e}")
    return _t(f"agent 콜백에서 오류가 났어요: {type(e).__name__}: {e}", f"Error inside an agent callback: {type(e).__name__}: {e}")


def _check_error(*agents):
    for a in agents:
        if getattr(a, "error", None) is not None:
            if isinstance(a.error, BlankError):
                raise a.error
            raise RuntimeError(_blank_msg(a.error)) from None


# 1. 이웃 = 구독 ----------------------------------------------------------------------

def _ring_xy(n=N, r=1.0):
    ang = np.pi / 2 - 2 * np.pi * np.arange(n) / n
    return np.c_[r * np.cos(ang), r * np.sin(ang)]


def _draw_subscriptions(ax, subs, me=0, title=""):
    """subs[i] = agent_cfi가 구독하는 이웃 번호들. 화살표 j → i 하나가 구독 하나(/cfj/pose)."""
    xy = _ring_xy()
    for i, js in enumerate(subs):
        for j in js:
            mine = i == me
            ax.annotate("", xy[i] * 0.86 + xy[j] * 0.14, xy[j] * 0.86 + xy[i] * 0.14,
                        arrowprops=dict(arrowstyle="-|>", lw=2.2 if mine else 1.0, mutation_scale=14,
                                        color=COLORS[me] if mine else "#bbb", shrinkA=0, shrinkB=0,
                                        connectionstyle="arc3,rad=0.12"), zorder=1 if not mine else 3)
            if mine:
                mid = (xy[i] + xy[j]) / 2
                ax.annotate(f"/{NAMES[j]}/pose", mid, xytext=(0, -2), textcoords="offset points", fontsize=8,
                            color=COLORS[me], ha="center", va="top", zorder=4,
                            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))
    for i in range(N):
        ax.plot(*xy[i], "o", ms=30, color=COLORS[i], mec="k" if i == me else "white", mew=2 if i == me else 1, zorder=5)
        ax.annotate(f"agent\n{NAMES[i]}", xy[i], ha="center", va="center", fontsize=7, color="white", zorder=6)
    ax.set_xlim(-1.45, 1.45); ax.set_ylim(-1.35, 1.35); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=10)


def check_neighbors(MyAgent, graph="ring"):
    """① 그래프마다 이웃 목록이 맞는지 보고, 그 graph의 구독을 화살표로 그린다."""
    ros_up()
    subs, made = [], []
    try:
        for nm in NAMES:
            a = MyAgent(nm, graph=graph)
            made.append(a)
            _check_error(a)
            subs.append([NAMES.index(x) for x in a.neighbors if x in NAMES])
        A = GRAPHS[graph](N)
        fig, (am, ag) = plt.subplots(1, 2, figsize=(10, 4.4), gridspec_kw={"width_ratios": [1, 1.25]})
        am.imshow(A > 0, cmap="Greys", vmin=0, vmax=1.6)
        am.add_patch(plt.Rectangle((-0.5, -0.5), N, 1, fill=False, ec=COLORS[0], lw=3))
        for i in range(N):
            for j in range(N):
                am.text(j, i, int(A[i, j] > 0), ha="center", va="center", fontsize=10,
                        color="white" if A[i, j] > 0 else "#999")
        am.set_xticks(range(N), [f"/{n}/pose" for n in NAMES], rotation=45, ha="right", fontsize=8)
        am.set_yticks(range(N), [f"agent_{n}" for n in NAMES], fontsize=8)
        am.set_title(_t(f"인접행렬 A ({_g(graph)}): i행 = agent_cfi의 구독", f"Adjacency A ({_g(graph)}): row i = agent_cfi's subscriptions"),
                     fontsize=10)
        _draw_subscriptions(ag, subs, 0, _t("내 find_neighbors로 만든 구독 (화살표 = 메시지가 가는 쪽)",
                                            "Subscriptions from my find_neighbors (arrow = where messages go)"))
        plt.tight_layout(); plt.show()
        a = made[0]
        print(_t(f"agent_cf1 구독: {[s.topic_name for s in a.subscriptions]}", f"agent_cf1 subscribes to: {[s.topic_name for s in a.subscriptions]}"))
        print(_t(f"agent_cf1 타이머: {[f'{t.timer_period_ns / 1e6:.0f} ms' for t in a.timers]}",
                 f"agent_cf1 timer: {[f'{t.timer_period_ns / 1e6:.0f} ms' for t in a.timers]}"))
    finally:
        for a in made:
            a.destroy_node()
    cases = [("ring", "cf1", ["cf2", "cf6"]), ("star", "cf3", ["cf1"]), ("star", "cf1", ["cf2", "cf3", "cf4", "cf5", "cf6"])]
    rows = []
    for g, name, want in cases:
        a = MyAgent(name, graph=g)
        try:
            _check_error(a)
            got = sorted(a.neighbors)
            rows.append((_t(f"{_g(g)} 그래프의 {name}", f"{name} in the {_g(g)} graph"), str(got), str(want), got == want))
        finally:
            a.destroy_node()
    table(rows, header=_t(("agent", "내 이웃", "답", ""), ("agent", "my neighbours", "answer", "")))


# 2. 콜백 ---------------------------------------------------------------------------

def _pose(p, stamp=0.0):
    return np_to_pose(np.asarray(p, float), stamp=stamp)


def check_callback(MyAgent):
    """② 이웃 위치가 오면 (위치, 받은 시각)을 저장하는지 본다. 메시지의 stamp는 일부러 아주 옛날(0초)로 둔다."""
    ros_up()
    a = MyAgent("cf2", graph="ring")
    try:
        a.on_neighbor_pose("cf1", _pose([0.3, -0.2, 1.1], stamp=0.0))
        _check_error(a)
        now = now_s(a)
        v = a.nb.get("cf1")
        ok_shape = isinstance(v, tuple) and len(v) == 2
        p, t = (v if ok_shape else (None, None))
        rows = [(_t("self.nb['cf1']이 (위치, 시각) 두 칸", "self.nb['cf1'] holds (position, time)"),
                 _t("예", "yes") if ok_shape else repr(v)[:40], _t("예", "yes"), ok_shape)]
        if ok_shape:
            rows.append((_t("위치", "position"), np.array2string(np.asarray(p), precision=2), "[0.3, -0.2, 1.1]",
                         bool(np.allclose(p, [0.3, -0.2, 1.1]))))
            rows.append((_t("시각이 지금 내 시계인가", "is the time my clock, now?"),
                         _t(f"{now - float(t):.3f} s 전", f"{now - float(t):.3f} s ago"),
                         _t("0초 전 (stamp인 0초가 아니라)", "0 s ago (not the stamp, 0 s)"), abs(now - float(t)) < 1.0))
        table(rows, header=_t(("확인", "내 결과", "답", ""), ("check", "my result", "answer", "")))
    finally:
        a.destroy_node()


# 3. 타이머 ---------------------------------------------------------------------------

EXPECT_SP = np.array([0.902, 0.199, 1.000])          # 아래 상황에서 손으로 푼 setpoint


def _timer_picture(O, own, nb, x_new, held):
    """③을 위에서 본 그림. 왼쪽: 핀(위치 − 오프셋)끼리의 작은 합의. 오른쪽: cf2 소식이 끊겼을 때."""
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.0))
    pins = {"cf1": own - O[0], "cf2": nb["cf2"] - O[1], "cf6": nb["cf6"] - O[5]}
    cols = {"cf1": COLORS[0], "cf2": COLORS[1], "cf6": COLORS[5]}
    for k, ax in enumerate(axs):
        for n in ("cf2", "cf6"):
            stale = k == 1 and n == "cf2"
            ax.plot(*np.c_[pins["cf1"][:2], pins[n][:2]], color="#bbb", lw=1.2, ls=":" if stale else "-", zorder=1)
            ax.plot(*pins[n][:2], "o", ms=16, color="white" if stale else cols[n], mec=cols[n], mew=2, zorder=3)
            ax.annotate(n + (_t(" (1초 전)", " (1 s ago)") if stale else ""), pins[n][:2], xytext=(10, 4),
                        textcoords="offset points", fontsize=9, color=cols[n])
        red = k == 1 and held
        ax.plot(*pins["cf1"][:2], "o", ms=16, color=cols["cf1"], mec="#d62728" if red else "white", mew=3 if red else 1, zorder=4)
        ax.annotate(_t("나 (cf1)", "me (cf1)"), pins["cf1"][:2], xytext=(-14, -18), textcoords="offset points", fontsize=9)
        if k == 0 and x_new is not None:
            step = (x_new - pins["cf1"])[:2]
            ax.annotate("", pins["cf1"][:2] + 40 * step, pins["cf1"][:2],
                        arrowprops=dict(arrowstyle="-|>", color="k", lw=2, mutation_scale=16), zorder=5)
            ax.annotate(_t("한 걸음 (40배로 키움)", "one step (x40)"), pins["cf1"][:2] + 40 * step, xytext=(4, -14),
                        textcoords="offset points", fontsize=8)
        ax.set_xlim(0.02, 0.3); ax.set_ylim(0.04, 0.32); ax.set_aspect("equal")
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    axs[0].set_title(_t("핀 = 위치 - 그 드론의 오프셋. 나는 이웃 핀 쪽으로", "pin = position - that drone's offset. I step toward my neighbours' pins"),
                     fontsize=9)
    axs[1].set_title(_t("cf2 소식이 끊김: 빨간 테두리, 제자리" if held else "cf2 소식이 끊겼는데 계속 움직임",
                        "cf2 went quiet: red ring, hold still" if held else "cf2 went quiet but I kept moving"), fontsize=9)
    plt.tight_layout(); plt.show()


def check_timer(MyAgent):
    """③ 타이머를 손으로 한 번 돌려 setpoint를 손 계산과 비교하고, 이웃 소식을 1초 전으로 바꿔 제자리 유지를 본다."""
    ros_up()
    a = MyAgent("cf1", graph="ring")
    sent = []
    a.publish_setpoint = lambda p: sent.append(np.asarray(p, float).copy())
    try:
        O = FORMATIONS["hexagon"](N)
        a.o, a.active = O, True
        now = now_s(a)
        own = O[0] + [0.1, 0.2, 1.0]
        nb = {"cf2": O[1] + [0.2, 0.1, 1.05], "cf6": O[5] + [0.1, 0.25, 0.95]}
        a.own = (own, now)
        a.nb = {n: (p, now) for n, p in nb.items()}
        a.on_timer(); _check_error(a)
        sp1 = sent[-1] if sent else np.full(3, np.nan)
        x1 = None if a.x is None else np.asarray(a.x, float).copy()
        a.nb["cf2"] = (a.nb["cf2"][0], now_s(a) - 1.0)            # cf2 소식이 1초 전에 끊겼다
        a.own = (a.own[0], now_s(a))
        a.on_timer(); _check_error(a)
        sp2 = sent[-1] if len(sent) > 1 else np.full(3, np.nan)
        hold = a.holding or []
        held = bool(np.allclose(sp2, sp1)) and "cf2" in hold
        _timer_picture(O, own, nb, x1, held)
        table([(_t("합의 한 걸음 → setpoint", "one consensus step → setpoint"), np.array2string(sp1, precision=4),
                np.array2string(EXPECT_SP, precision=4), bool(np.allclose(sp1, EXPECT_SP, atol=1e-3))),
               (_t("cf2 소식이 1초 전 → 제자리", "cf2 last heard 1 s ago → hold"),
                _t(f"setpoint {'그대로' if np.allclose(sp2, sp1) else '바뀜'} · holding = {hold}",
                   f"setpoint {'unchanged' if np.allclose(sp2, sp1) else 'changed'} · holding = {hold}"),
                _t("그대로 · ['cf2']", "unchanged · ['cf2']"), held)],
              header=_t(("상황", "내 결과", "답", ""), ("case", "my result", "answer", "")))
    finally:
        a.destroy_node()


# 4~6. 비행 -------------------------------------------------------------------------

def fly(MyAgent, graph="ring", formation="hexagon", hold=15.0, cut=None, init="scatter", seed=0, center=None,
        timeout=None, pj=False):
    """내 Agent 여섯 개로 이륙 → 대형 유지(hold초) → 착륙. 그래프를 실시간으로 그린다.

    cut="cf3"이면 대형 유지 4초 뒤에 cf3의 위치 발행을 5초 동안 끊는다 (/mocap/disable).
    pj=True면 토픽이 생긴 뒤 PlotJuggler를 연다 (Yes, OK). 비행 중에 다른 터미널에서
    `ros2 param set /agent_cf1 k 0.05`나 `rqt_reconfigure`로 값을 바꿔 볼 수 있다.
    """
    timeout = timeout or hold + 75.0
    from IPython.display import display
    O = FORMATIONS[formation](N)
    A = GRAPHS[graph](N)
    from dsp_ros.commander_node import W4Machine
    run = NotebookSwarm(lambda nm: MyAgent(nm, graph=graph), W4Machine(formation, hold, center=center), init, seed)
    fig, (ax, ae) = plt.subplots(1, 2, figsize=(10, 4.3), gridspec_kw={"width_ratios": [1, 1.3]})
    handle = display(fig, display_id=True)
    plt.close(fig)
    hold_log, cut_times, png = [], [], None
    t_start = time.monotonic()
    try:
        last = 0.0
        while time.monotonic() - t_start < timeout:
            time.sleep(0.05)
            _check_error(*run.agents)
            st = run.mon.state
            if pj is True and run.mon.truth_t:            # 토픽이 생긴 뒤에 열어야 목록에 미리 골라져 있다
                plotjuggler("week04"); pj = "opened"
            if st == "FORM" and png is None:
                png = run.dir / "rosgraph.png"
                try:
                    from dsp_ros.graph_capture import capture
                    capture(run.mon, str(png))
                except Exception:  # noqa: BLE001
                    png = False
            t_form = next((t for s, t, *_ in run.mon.states if s == "FORM"), None)
            if cut and t_form is not None:
                el = time.monotonic() - t_form
                if not cut_times and el > 4.0:
                    run.mon.dis.publish(_S(cut)); cut_times.append(time.monotonic())
                elif len(cut_times) == 1 and el > 9.0:
                    run.mon.dis.publish(_S("")); cut_times.append(time.monotonic())
            holding = sorted(a.name for a in run.agents if a.holding)
            if holding:
                hold_log.append((time.monotonic(), holding))
            if time.monotonic() - last > 0.5:
                last = time.monotonic()
                _draw(ax, ae, run, A, O, holding, t_start, cut_times)
                handle.update(fig)
            if st == "DONE" or run.proc.poll() is not None:
                break
        _draw(ax, ae, run, A, O, [], t_start, cut_times)
        handle.update(fig)
    finally:
        run.close()
    _summary(run, O, hold_log, cut, t_start)
    if png:
        from IPython.display import Image
        print(_t("지금 떠 있던 노드와 토픽 (rqt_graph와 같은 그림):", "Nodes and topics that were running (the same picture as rqt_graph):"))
        display(Image(filename=str(png)))


def _top_view(ax, P, A, holding, trail=None):
    cur = P[-1]
    for i in range(N):
        for j in range(i + 1, N):
            if A[i, j] or A[j, i]:
                ax.plot(*cur[[i, j], :2].T, color="#ccc", lw=1, zorder=1)
        if trail is not None:
            ax.plot(P[trail, i, 0], P[trail, i, 1], color=COLORS[i], lw=1, alpha=0.6)
        red = NAMES[i] in holding
        ax.plot(cur[i, 0], cur[i, 1], "o", ms=11, color=COLORS[i], mec="#d62728" if red else "white", mew=3 if red else 1)
        ax.annotate(NAMES[i], cur[i, :2], xytext=(6, 6), textcoords="offset points", fontsize=8)
    ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.set_aspect("equal")
    ax.set_title(_t("위에서 본 여섯 대 (회색 선: 서로 구독, 빨간 테두리: 제자리 유지)",
                    "Six drones from above (grey: subscribed to each other, red ring: holding)"), fontsize=9)


def _draw(ax, ae, run, A, O, holding, t0, cut_times):
    t, P = run.mon.truth_t, run.mon.truth_p
    n = min(len(t), len(P))                 # ROS 스레드가 쓰는 중이라 두 기록의 길이가 잠깐 다를 수 있다
    t, P = t[:n], P[:n]
    ax.clear(); ae.clear()
    if P:
        T = np.asarray(t) - t0
        Pa = np.asarray(P)
        _top_view(ax, Pa, A, holding, trail=T > T[-1] - 3.0)
        e = formation_error(Pa, O)
        ae.plot(T, 100 * e, color=COLORS[0], lw=1.5)
        for s, ts, *_ in run.mon.states:
            ae.axvline(ts - t0, color="#999", lw=0.7, ls=":")
            ae.annotate(s, (ts - t0, 0.95), xycoords=("data", "axes fraction"), fontsize=7, rotation=90, va="top")
        for k in range(0, len(cut_times), 2):
            ae.axvspan(cut_times[k] - t0, (cut_times[k + 1] if k + 1 < len(cut_times) else time.monotonic()) - t0,
                       color="#d62728", alpha=0.12, lw=0)
        ae.set_ylim(0, min(150, max(20, 110 * float(e.max()))))
    else:
        _top_view(ax, np.zeros((1, N, 3)) + np.nan, A, [])
    ae.set_xlabel("t [s]"); ae.set_ylabel(_t("대형 오차 [cm]", "formation error [cm]"))
    ae.set_title(_t(f"상태: {run.mon.state}", f"state: {run.mon.state}"), fontsize=10)
    ae.figure.tight_layout()


def _summary(run, O, hold_log, cut, t0):
    n = min(len(run.mon.truth_t), len(run.mon.truth_p))
    t, P = np.asarray(run.mon.truth_t[:n]), np.asarray(run.mon.truth_p[:n])
    states = {s: ts for s, ts, *_ in run.mon.states}
    rows = []
    if "FORM" in states and len(P):
        t_end = states.get("LAND", t[-1])
        m = (t > t_end - 5.0) & (t < t_end)
        e = float(formation_error(P[m], O).mean()) if m.any() else np.nan
        rows.append((_t("대형 유지 마지막 5초 대형 오차", "formation error, last 5 s of the hold"), f"{100 * e:.1f} cm", "< 10 cm", e < 0.10))
        mf = (t > states["FORM"]) & (t < t_end)
        rows.append((_t("대형 비행 중 가장 가까운 두 대", "closest pair while in formation"),
                     f"{100 * min_pair_distance(P[mf]).min():.0f} cm", _t("참고", "for reference"), None))
        r_pose = rate(run.mon.counts["/cf1/pose"], states["FORM"], t_end)
        r_sp = rate(run.mon.counts["/cf1/setpoint"], states["FORM"], t_end)
        rows.append((_t("/cf1/pose 발행 빈도", "/cf1/pose rate"), f"{r_pose:.0f} Hz", "≥ 60 Hz", r_pose >= 60))
        rows.append((_t("/cf1/setpoint 발행 빈도 (내 타이머)", "/cf1/setpoint rate (my timer)"), f"{r_sp:.1f} Hz", "45~55 Hz", 45 <= r_sp <= 55))
    rows.append((_t("거친 상태", "states"), " → ".join(s for s, *_ in run.mon.states), _t("DONE까지", "through DONE"), "DONE" in states))
    if cut:
        who = sorted({n for _, h in hold_log for n in h})
        rows.append((_t(f"{cut} 위치를 끊었을 때 제자리 유지한 agent", f"agents that held while {cut}'s position was cut"),
                     str(who), _t("끊긴 드론과 그 이웃", "the cut drone and its neighbours"), None))
    table(rows)


# 7. 실시간 비행 ----------------------------------------------------------------------

def live(MyAgent, graph="ring", duration=180.0, seed=0, pj=False):
    """내 agent 여섯 개를 띄워 두고, 날면서 k, 대형, 카메라 끊기, 노드 고장, 중심 끌림을 바꾼다.

    agent와 지휘자가 이 노트북 안에서 돌아서 슬라이더가 바로 노드에 닿는다. pj=True면 PlotJuggler도 연다.
    다른 `dsp` 터미널의 `ros2 param set /agent_cf1 k 0.1`도 그대로 된다 (슬라이더를 다시 움직이면 슬라이더 값으로).
    """
    from dsp.realtime import LiveSession
    from dsp_ros.commander_node import W4Machine
    ros_up()
    probe = MyAgent("cf1", graph=graph)                 # 빈칸이면 시뮬레이터를 띄우기 전에 안내
    try:
        _check_error(probe)
    finally:
        probe.destroy_node()

    class _Machine(W4Machine):
        """대형 유지 중에 슬라이더의 대형과 중심 끌림이 바뀌면 새 명령을 낸다."""

        def __init__(self, s):
            super().__init__("hexagon", hold=1e9, center=None)
            self.s = s

        def step(self, t, obs):
            acts = super().step(t, obs)
            if self.state == "FORM" and not acts:
                center = [0.0, 0.0, 1.0] if self.s.values["pin"] else None
                if self.s.values["formation"] != self.formation or center != self.center:
                    self.formation, self.center = self.s.values["formation"], center
                    acts = [("formation", self.formation, self.center)]
            return acts

    def fly_(s):
        run = NotebookSwarm(lambda nm: MyAgent(nm, graph=graph), _Machine(s), "scatter", seed)
        cf3 = run.agents[NAMES.index("cf3")]
        applied = {"k": None, "cam": False, "dead": False}
        t0 = time.monotonic()
        try:
            while not s.stopped and time.monotonic() - t0 < duration:
                time.sleep(0.1)
                _check_error(*run.agents)
                if pj is True and run.mon.truth_t and applied.get("pj") is None:
                    plotjuggler("week04"); applied["pj"] = True
                v = s.values
                if v["k"] != applied["k"]:
                    for a in run.agents:
                        a.k = float(v["k"])
                    applied["k"] = v["k"]
                if v["cam_cf3"] != applied["cam"]:
                    run.mon.dis.publish(_S("cf3" if v["cam_cf3"] else "")); applied["cam"] = v["cam_cf3"]
                if v["dead_cf3"] != applied["dead"]:
                    for tm in cf3.timers:
                        tm.cancel() if v["dead_cf3"] else tm.reset()
                    applied["dead"] = v["dead_cf3"]
                n = min(len(run.mon.truth_t), len(run.mon.truth_p))
                if n == 0 or run.proc.poll() is not None:
                    continue
                P = np.asarray(run.mon.truth_p[n - 1])
                O = FORMATIONS[v["formation"]](N)
                c = (P - O).mean(axis=0)
                holding = sum(1 for a in run.agents if a.holding)
                s.emit(time.monotonic() - t0, form_err_cm=100 * float(formation_error(P, O)),
                       holding=holding, center_z=float(c[2]), center_xy=float(np.hypot(c[0], c[1])),
                       dmin=float(min_pair_distance(P)))
        finally:
            run.close()

    return LiveSession(
        fly_, group="swarm4", duration=duration,
        sliders={"k": (0.02, 0.0, 0.3, 0.005)},
        checkboxes={"cam_cf3": False, "dead_cf3": False, "pin": False},
        choices={"formation": ([(_t("육각형", "hexagon"), "hexagon"), (_t("삼각형", "triangle"), "triangle"),
                                (_t("일렬", "line"), "line")], "hexagon")},
        labels={"k": _t("합의 이득 k (여섯 노드 모두)", "consensus gain k (all six nodes)"),
                "cam_cf3": _t("cf3 카메라 끄기 (/cf3/pose 끊김)", "cf3 camera off (/cf3/pose stops)"),
                "dead_cf3": _t("agent_cf3 노드 멈춤 (고장)", "agent_cf3 node stops (crash)"),
                "pin": _t("중심 끌림 (지휘자가 중심을 알려 줌)", "centre pinning (commander gives the centre)"),
                "formation": _t("대형", "formation"),
                "form_err_cm": _t("대형 오차", "formation error"), "holding": _t("제자리 유지 중인 agent 수", "agents holding"),
                "center_z": _t("대형 중심 높이", "centre height"), "center_xy": _t("중심이 원점에서 벗어난 거리", "centre's distance from origin"),
                "dmin": _t("가장 가까운 두 대", "closest pair")},
        panels=[(_t("대형 오차: 대형과 k를 바꿔 보세요", "Formation error: change the formation and k"), ["form_err_cm"], "cm"),
                (_t("제자리 유지 중인 agent 수: cf3을 끊어 보세요", "Agents holding: cut cf3"), ["holding"], ""),
                (_t("대형 중심: 중심 끌림을 켜면 어디로 갈까", "Formation centre: where does it go with pinning on?"),
                 ["center_z", "center_xy"], "m")],
    ).start()
