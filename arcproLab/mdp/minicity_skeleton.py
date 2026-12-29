"""Pure-CPU Morphological Skeletonization & Road-Median Graph Tracing (M010).

CRITICAL: Zero top-level `isaaclab`, `omni`, `pxr`, `carb`, `gsplat`, or `torch` imports.
"""

from __future__ import annotations

import math
import sys
from typing import Any

import networkx as nx
import numpy as np
from scipy.spatial import cKDTree


def zhang_suen_thin(binary_mask: np.ndarray, max_iters: int = 200) -> np.ndarray:
    """Exact vectorized Zhang-Suen thinning returning a 1-pixel-wide boolean skeleton."""
    img = np.pad((np.asarray(binary_mask) > 0).astype(np.uint8), 1, mode="constant", constant_values=0)
    for _ in range(max_iters):
        changed = False
        for step in (0, 1):
            p1 = img[1:-1, 1:-1]
            p2, p3, p4 = img[0:-2, 1:-1], img[0:-2, 2:], img[1:-1, 2:]
            p5, p6, p7 = img[2:, 2:], img[2:, 1:-1], img[2:, 0:-2]
            p8, p9 = img[1:-1, 0:-2], img[0:-2, 0:-2]
            B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            A = (
                ((p2 == 0) & (p3 == 1)).astype(np.uint8)
                + ((p3 == 0) & (p4 == 1)).astype(np.uint8)
                + ((p4 == 0) & (p5 == 1)).astype(np.uint8)
                + ((p5 == 0) & (p6 == 1)).astype(np.uint8)
                + ((p6 == 0) & (p7 == 1)).astype(np.uint8)
                + ((p7 == 0) & (p8 == 1)).astype(np.uint8)
                + ((p8 == 0) & (p9 == 1)).astype(np.uint8)
                + ((p9 == 0) & (p2 == 1)).astype(np.uint8)
            )
            if step == 0:
                cond = (p1 == 1) & (B >= 2) & (B <= 6) & (A == 1) & ((p2 * p4 * p6) == 0) & ((p4 * p6 * p8) == 0)
            else:
                cond = (p1 == 1) & (B >= 2) & (B <= 6) & (A == 1) & ((p2 * p4 * p8) == 0) & ((p2 * p6 * p8) == 0)
            if np.any(cond):
                img[1:-1, 1:-1][cond] = 0
                changed = True
        if not changed:
            break
    return img[1:-1, 1:-1] > 0


def compute_polyline_kinematics(xy: np.ndarray, is_closed: bool = False) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return `(yaw_rad, kappa_inv_m, arc_s_m)` along a 2D polyline."""
    if is_closed:
        dx = np.roll(xy[:, 0], -1) - np.roll(xy[:, 0], 1)
        dy = np.roll(xy[:, 1], -1) - np.roll(xy[:, 1], 1)
        seg = np.hypot(np.roll(xy[:, 0], -1) - xy[:, 0], np.roll(xy[:, 1], -1) - xy[:, 1])
        s = np.concatenate([[0.0], np.cumsum(seg[:-1])])
    else:
        dx, dy = np.gradient(xy[:, 0]), np.gradient(xy[:, 1])
        seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
        s = np.concatenate([[0.0], np.cumsum(seg)])
    yaw = np.arctan2(dy, dx)
    kappa = np.clip(np.gradient(np.unwrap(yaw)) / np.maximum(np.gradient(s), 1e-4), -4.0, 4.0)
    return yaw, kappa, s


def skeleton_to_polylines_world(
    skel_mask: np.ndarray,
    *,
    cx: float,
    cy: float,
    w_img: int,
    m_per_px: float,
    min_spur_m: float = 0.35,
    min_edge_m: float = 0.55,
    min_cycle_m: float = 2.00,
    junction_merge_m: float = 0.25,
    resample_ds_m: float = 0.04,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Convert a 1-px yellow-median skeleton into clean, micro-loop-free metric polylines."""
    ys, xs = np.nonzero(skel_mask)
    if ys.size < 10:
        return [], []

    G = nx.Graph()
    pixel_set = set(zip(xs.tolist(), ys.tolist()))
    G.add_nodes_from(pixel_set)
    for x, y in pixel_set:
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            nb = (x + dx, y + dy)
            if nb in pixel_set:
                G.add_edge((x, y), nb, weight=math.hypot(dx, dy) * m_per_px)

    # Break microscopic cycles (< 0.75 m) from tape thickenings or split smears
    for _ in range(4):
        removed = False
        for cyc in nx.cycle_basis(G):
            cyc_edges = [(cyc[i], cyc[(i + 1) % len(cyc)]) for i in range(len(cyc))]
            cyc_len = sum(float(G[u][v]["weight"]) for u, v in cyc_edges if G.has_edge(u, v))
            if cyc_len >= 0.75:
                continue
            rem_e = next(((u, v) for u, v in cyc_edges if G.has_edge(u, v) and G.degree(u) == 2 and G.degree(v) == 2), None)
            if rem_e is None:
                rem_e = next(((u, v) for u, v in cyc_edges if G.has_edge(u, v)), None)
            if rem_e is not None:
                G.remove_edge(*rem_e)
                removed = True
        if not removed:
            break

    # Iteratively prune short dead-end spurs attached to junctions
    pruned = True
    while pruned:
        pruned = False
        for leaf in [n for n, d in G.degree() if d == 1]:
            if leaf not in G or G.degree(leaf) != 1:
                continue
            path, length, curr, prev = [leaf], 0.0, leaf, None
            while True:
                nbs = [nb for nb in G.neighbors(curr) if nb != prev]
                if not nbs:
                    break
                nxt = nbs[0]
                length += float(G[curr][nxt]["weight"])
                if G.degree(nxt) >= 3:
                    if length < min_spur_m:
                        G.remove_nodes_from(path)
                        pruned = True
                    break
                if G.degree(nxt) == 1:
                    path.append(nxt)
                    if length < min_edge_m:
                        G.remove_nodes_from(path)
                        pruned = True
                    break
                path.append(nxt)
                prev, curr = curr, nxt

    for comp in list(nx.connected_components(G)):
        if sum(d["weight"] for _, _, d in G.subgraph(comp).edges(data=True)) < min_edge_m:
            G.remove_nodes_from(comp)
    if G.number_of_nodes() < 5:
        return [], []

    # Cluster nearby degree >= 3 pixels into super-junction centroids
    junc_nodes = [n for n, d in G.degree() if d >= 3]
    merge_px = max(2.0, junction_merge_m / m_per_px)
    node_to_key: dict[Any, Any] = {}
    key_xy_px: dict[Any, tuple[float, float]] = {}
    junctions_world: list[np.ndarray] = []

    if junc_nodes:
        j_arr = np.asarray(junc_nodes, dtype=np.float64)
        j_tree = cKDTree(j_arr)
        visited: set[int] = set()
        for idx_j in range(len(junc_nodes)):
            if idx_j in visited:
                continue
            q, cluster = [idx_j], []
            while q:
                ci = q.pop()
                if ci in visited:
                    continue
                visited.add(ci)
                cluster.append(junc_nodes[ci])
                q.extend(nb_i for nb_i in j_tree.query_ball_point(j_arr[ci], r=merge_px) if nb_i not in visited)
            jkey = f"J{len(junctions_world)}"
            arr = np.asarray(cluster, dtype=np.float64)
            mx, my = float(arr[:, 0].mean()), float(arr[:, 1].mean())
            key_xy_px[jkey] = (mx, my)
            for p in cluster:
                node_to_key[p] = jkey
            junctions_world.append(np.array([cx + (mx - w_img / 2.0) * m_per_px, cy - (my - w_img / 2.0) * m_per_px]))

    for n in G.nodes():
        if n not in node_to_key:
            node_to_key[n] = n
            key_xy_px[n] = (float(n[0]), float(n[1]))

    H = nx.Graph()
    for u, v in G.edges():
        ku, kv = node_to_key[u], node_to_key[v]
        if ku != kv:
            ux, uy = key_xy_px[ku]
            vx, vy = key_xy_px[kv]
            H.add_edge(ku, kv, weight=math.hypot(vx - ux, vy - uy) * m_per_px)

    key_nodes = {n for n, d in H.degree() if d != 2}
    visited_edges: set[tuple[Any, Any]] = set()
    raw_chains: list[list[Any]] = []

    def _ek(a: Any, b: Any) -> tuple[Any, Any]:
        return (a, b) if repr(a) <= repr(b) else (b, a)

    for kn in key_nodes:
        for nb in H.neighbors(kn):
            ek = _ek(kn, nb)
            if ek in visited_edges:
                continue
            chain, prev, curr = [kn, nb], kn, nb
            visited_edges.add(ek)
            while curr not in key_nodes:
                nbs = [x for x in H.neighbors(curr) if x != prev]
                if not nbs or _ek(curr, nbs[0]) in visited_edges:
                    break
                visited_edges.add(_ek(curr, nbs[0]))
                chain.append(nbs[0])
                prev, curr = curr, nbs[0]
            raw_chains.append(chain)

    for u, v in H.edges():
        ek = _ek(u, v)
        if ek in visited_edges:
            continue
        chain, prev, curr = [u, v], u, v
        visited_edges.add(ek)
        while True:
            nbs = [x for x in H.neighbors(curr) if x != prev]
            if not nbs:
                break
            nxt = nbs[0]
            if _ek(curr, nxt) in visited_edges:
                if nxt == u:
                    chain.append(u)
                break
            visited_edges.add(_ek(curr, nxt))
            chain.append(nxt)
            prev, curr = curr, nxt
        raw_chains.append(chain)

    polylines: list[np.ndarray] = []
    for chain in raw_chains:
        if len(chain) < 5:
            continue
        pts_px = np.asarray([key_xy_px[n] for n in chain], dtype=np.float64)
        pts = np.column_stack([
            cx + (pts_px[:, 0] - w_img / 2.0) * m_per_px,
            cy - (pts_px[:, 1] - w_img / 2.0) * m_per_px,
        ])
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        pts = pts[np.concatenate([[True], seg > 1e-6])]
        if pts.shape[0] < 5:
            continue
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        cum_s = np.concatenate([[0.0], np.cumsum(seg)])
        total_len = float(cum_s[-1])
        is_closed = float(np.hypot(pts[0, 0] - pts[-1, 0], pts[0, 1] - pts[-1, 1])) < 0.16
        if (is_closed and total_len < min_cycle_m) or ((not is_closed) and total_len < min_edge_m):
            continue

        n_resamp = max(10, round(total_len / resample_ds_m) + 1)
        s_uni = np.linspace(0.0, total_len, n_resamp, endpoint=not is_closed)
        rx = np.interp(s_uni, cum_s, pts[:, 0])
        ry = np.interp(s_uni, cum_s, pts[:, 1])
        k_rad = 6
        if rx.size > 2 * k_rad + 2:
            gk = np.exp(-0.5 * (np.arange(-k_rad, k_rad + 1) / 2.2) ** 2)
            gk /= gk.sum()
            mode = "wrap" if is_closed else "edge"
            rx = np.convolve(np.pad(rx, k_rad, mode=mode), gk, mode="valid")
            ry = np.convolve(np.pad(ry, k_rad, mode=mode), gk, mode="valid")
            if not is_closed:
                rx[0], ry[0], rx[-1], ry[-1] = pts[0, 0], pts[0, 1], pts[-1, 0], pts[-1, 1]
        polylines.append(np.column_stack([rx, ry]))

    return polylines, junctions_world


sys.modules.setdefault("mdp.minicity_skeleton", sys.modules[__name__])
sys.modules.setdefault("arcproLab.mdp.minicity_skeleton", sys.modules[__name__])
