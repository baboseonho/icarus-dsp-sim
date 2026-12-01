"""3회차 기준 구현: 오프셋 대형, 통신 그래프, 합의.

Week-3 reference: offset formations, communication graphs and consensus.
"""
import numpy as np

from ..formation import (triangle_offsets, ring_graph, star_graph, complete_graph,  # noqa: F401
                         split_graph, GRAPHS, FormationCentral as _FormationCentral)


def hexagon_offsets(n=6, radius=0.8):
    """대형 중심을 기준으로 한 정n각형 꼭짓점 (n, 3). 드론 k의 각도는 2πk/n 이다.

    Vertices of a regular n-gon around the formation centre, shape (n, 3).
    Drone k sits at angle 2πk/n, i.e. [r cos, r sin, 0]; cf1 (k = 0) is at angle 0.
    """
    ang = 2 * np.pi * np.arange(n) / n
    return np.stack([radius * np.cos(ang), radius * np.sin(ang), np.zeros(n)], axis=1)


def line_offsets(n=6, spacing=0.8):
    """x축 위 일렬, 간격 spacing, 가운데가 원점 (n, 3).

    A line along x with the given spacing, centred on the origin, shape (n, 3).
    """
    x = (np.arange(n) - (n - 1) / 2) * spacing
    return np.stack([x, np.zeros(n), np.zeros(n)], axis=1)


FORMATIONS = {"line": line_offsets, "hexagon": hexagon_offsets, "triangle": triangle_offsets}


def follower_targets(leader_pos, offsets, leader=0):
    """리더 위치와 오프셋으로 모두의 목표를 구한다 (n, 3). 리더 자신의 목표는 리더 위치다.

    Everyone's target from the leader's position: target_i = p_leader + (o_i − o_leader).
    The leader's own target is its own position.
    """
    offsets = np.asarray(offsets, float)
    return np.asarray(leader_pos, float) + (offsets - offsets[leader])


def consensus_step(X, A, k):
    """합의 갱신 한 번: x_i ← x_i + k·Σ_j a_ij (x_j − x_i)

    X는 (n, 3) 상태, A는 (n, n) 인접행렬(a_ij > 0 이면 i가 j를 듣는다), k는 이득이다.
    행렬로 쓰면 Σ_j a_ij (x_j − x_i) = (A X)_i − (Σ_j a_ij) x_i 라서 한 줄이면 된다.
    입력 X는 그대로 두고 새 배열을 돌려준다.

    One consensus update. X: (n, 3) states, A: (n, n) adjacency (a_ij > 0 means
    i listens to j), k: gain. In matrix form the sum is (A X)_i − (Σ_j a_ij) x_i,
    so the whole update is X + k(AX − DX). Return a new array; leave X unchanged.
    """
    X = np.asarray(X, float); A = np.asarray(A, float)
    D = np.diag(A.sum(axis=1))
    return X + k * (A @ X - D @ X)


def is_connected(A):
    """그래프가 한 덩어리로 이어져 있는지 (방향은 무시한다).

    0번에서 출발해 이웃을 따라 퍼지는 BFS로 확인한다. 모두 방문하면 연결이다.

    Is the graph connected, treating edges as undirected? Run a BFS from node 0
    (start with seen = {0}, frontier = [0]); the graph is connected if every node is reached.
    """
    A = np.asarray(A) > 0
    A = A | A.T
    n = len(A)
    seen = {0}
    frontier = [0]
    while frontier:
        i = frontier.pop(0)
        for j in np.nonzero(A[i])[0]:
            if j not in seen:
                seen.add(int(j))
                frontier.append(int(j))
    return len(seen) == n


class FormationCentral(_FormationCentral):
    """중앙형 지상국 (dsp/formation.py). 합의 한 걸음은 위의 consensus_step을 쓴다."""

    def __init__(self, offsets, A, **kw):
        kw.setdefault("consensus_step", consensus_step)
        super().__init__(offsets, A, **kw)
