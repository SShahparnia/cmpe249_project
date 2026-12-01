#!/usr/bin/env python3
"""Module 7 Step B: ARiADNE policy load time, inference latency and memory on this machine.

Loads the pinned checkpoint (methods/ARiADNE-ROS-Planner/.../model/checkpoint.pth) into the
planner's own PolicyNet and times forward passes on synthetic graphs shaped like the planner's
observation (Agent.get_observation in agent.py): N nodes with 4 features, an N x N edge mask
(0 = edge), K_SIZE = 25 neighbours of the current node. Graph values are random, so this
measures compute cost only, not decisions.

    python3 scripts/jetson/ariadne_infer_bench.py [--nodes 100 300 1000] [--reps 50] [--threads N]

Run on the Jetson inside the container (scripts/jetson/ros.sh exec ...) and on the sim PC.
Results go to docs/ariadne_log.md (Step B table).
"""
import argparse
import os
import platform
import resource
import statistics
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PKG = os.path.join(REPO, "methods", "ARiADNE-ROS-Planner", "src", "rl_planner")
sys.path.insert(0, PKG)

import numpy as np  # noqa: E402
import torch  # noqa: E402
from rl_planner import parameter  # noqa: E402
from rl_planner.model import PolicyNet  # noqa: E402

CKPT = os.path.join(PKG, "rl_planner", "model", "checkpoint.pth")


def rss_mb():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0  # Linux: KiB


def observation(n, k, rng):
    node_inputs = torch.FloatTensor(rng.standard_normal((1, n, parameter.NODE_INPUT_DIM)))
    edge_mask = np.ones((n, n), dtype=np.int64)
    cur = 0
    nbrs = np.concatenate([[cur], rng.choice(np.arange(1, n), size=k - 1, replace=False)])
    for j in nbrs:
        edge_mask[cur, j] = edge_mask[j, cur] = 0
    for i in range(n):                      # a few edges everywhere, as in a sparse graph
        js = rng.choice(n, size=min(k, n), replace=False)
        edge_mask[i, js] = 0
    edge_mask = torch.tensor(edge_mask).unsqueeze(0)
    current_index = torch.tensor([cur]).reshape(1, 1, 1)
    current_edge = torch.tensor(nbrs).reshape(1, k, 1)
    edge_padding_mask = torch.zeros((1, 1, k), dtype=torch.int16)
    edge_padding_mask[0, 0, 0] = 1
    return [node_inputs, None, edge_mask, current_index, current_edge, edge_padding_mask]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nodes", type=int, nargs="+", default=[100, 300, 1000])
    ap.add_argument("--reps", type=int, default=50)
    ap.add_argument("--threads", type=int, default=None, help="torch intra-op threads (default: torch's)")
    a = ap.parse_args()
    if a.threads:
        torch.set_num_threads(a.threads)

    print(f"host={platform.node()} machine={platform.machine()} torch={torch.__version__} "
          f"threads={torch.get_num_threads()} cuda={torch.cuda.is_available()}")
    rss0 = rss_mb()
    t0 = time.perf_counter()
    net = PolicyNet(parameter.NODE_INPUT_DIM, parameter.EMBEDDING_DIM)
    net.load_state_dict(torch.load(CKPT, map_location="cpu")["policy_model"])
    net.eval()
    load_s = time.perf_counter() - t0
    print(f"checkpoint load: {load_s:.2f} s, params={sum(p.numel() for p in net.parameters())/1e6:.2f} M, "
          f"peak RSS after load {rss_mb():.0f} MB (+{rss_mb() - rss0:.0f})")

    rng = np.random.default_rng(0)
    print("| nodes | median ms | p95 ms | peak RSS MB |")
    print("|---|---|---|---|")
    for n in a.nodes:
        obs = observation(n, parameter.K_SIZE, rng)
        with torch.no_grad():
            for _ in range(3):
                net(*obs)                    # warm-up
            ts = []
            for _ in range(a.reps):
                t = time.perf_counter()
                net(*obs)
                ts.append((time.perf_counter() - t) * 1000)
        ts.sort()
        print(f"| {n} | {statistics.median(ts):.1f} | {ts[int(0.95 * (len(ts) - 1))]:.1f} | {rss_mb():.0f} |",
              flush=True)


if __name__ == "__main__":
    main()
