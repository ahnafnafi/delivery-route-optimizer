"""Plan van routes for 100 deliveries with time windows.

Run:  python routes.py      (about 6 minutes)
"""
import json, random, time
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from ortools.constraint_solver import pywrapcp, routing_enums_pb2 as E

BEST_KNOWN = 776.1       # published best distance for this benchmark (RC208), in data/RC208.sol


def load(path="data/RC208.vrp"):
    """Read the benchmark. Distances and times are stored in tenths so everything is a whole number."""
    sec, p = None, {"xy": [], "demand": [], "tw": []}
    for line in open(path):
        t = line.split()
        if not t: continue
        if t[0] in ("CAPACITY", "SERVICE_TIME", "VEHICLES"): p[t[0].lower()] = int(t[-1])
        elif t[0] in ("NODE_COORD_SECTION", "DEMAND_SECTION", "TIME_WINDOW_SECTION", "DEPOT_SECTION", "EOF"): sec = t[0]
        elif sec == "NODE_COORD_SECTION": p["xy"].append((float(t[1]), float(t[2])))
        elif sec == "DEMAND_SECTION": p["demand"].append(int(t[1]))
        elif sec == "TIME_WINDOW_SECTION": p["tw"].append((int(t[1]) * 10, int(t[2]) * 10))
    xy = np.array(p["xy"]); d = np.sqrt(((xy[:, None] - xy[None]) ** 2).sum(-1))
    p["dist"] = np.floor(d * 10 + 1e-9).astype(int).tolist(); p["service"] = [0] + [p["service_time"] * 10] * (len(xy) - 1)
    return p


def check(p, routes):
    """Independent referee. Returns total distance, or raises if any rule is broken."""
    seen, total = [], 0
    for r in routes:
        assert sum(p["demand"][c] for c in r) <= p["capacity"], "van overloaded"
        t, at = p["tw"][0][0], 0
        for c in r + [0]:
            t = max(t + p["service"][at] + p["dist"][at][c], p["tw"][c][0]); total += p["dist"][at][c]
            assert t <= p["tw"][c][1], f"late at stop {c}"
            at = c
        seen += r
    assert sorted(seen) == list(range(1, len(p["xy"]))), "a stop was missed or visited twice"
    return total / 10


def route_cost(p, r):
    """Distance of one route, or None if it breaks a rule."""
    if sum(p["demand"][c] for c in r) > p["capacity"]: return None
    t, at, d = p["tw"][0][0], 0, 0
    for c in r + [0]:
        t = max(t + p["service"][at] + p["dist"][at][c], p["tw"][c][0]); d += p["dist"][at][c]
        if t > p["tw"][c][1]: return None
        at = c
    return d


def nearest_first(p):
    """What a person might do: always drive to the closest stop that can still be served on time."""
    left, routes = set(range(1, len(p["xy"]))), []
    while left:
        r = []
        while True:
            last = r[-1] if r else 0
            ok = [c for c in sorted(left, key=lambda c: p["dist"][last][c]) if route_cost(p, r + [c]) is not None]
            if not ok: break
            r.append(ok[0]); left.remove(ok[0])
        routes.append(r)
    return routes


def improve(p, routes, seconds=30, seed=0):
    """My own improver: remove some nearby stops, then put each back in its cheapest place. Repeat.
    Sometimes accepts a slightly worse plan, so that it does not get stuck."""
    rng = random.Random(seed); cur = [r[:] for r in routes]; cost = lambda rs: sum(route_cost(p, r) for r in rs)
    c0 = best_c = cost(cur); best = cur; end = time.time() + seconds; start = time.time()
    while time.time() < end:
        temp = 0.01 * c0 * (1 - (time.time() - start) / seconds)
        a = rng.randrange(1, len(p["xy"])); out = sorted(range(1, len(p["xy"])), key=lambda c: p["dist"][a][c] * rng.uniform(.7, 1.3))[:rng.randint(4, 15)]
        new = [[c for c in r if c not in out] for r in cur]; new = [r for r in new if r]; rng.shuffle(out)
        for c in out:
            options = [(p["dist"][0][c] * 2, None, 0)]
            for i, r in enumerate(new):
                for j in range(len(r) + 1):
                    x, y = (r[j - 1] if j else 0), (r[j] if j < len(r) else 0)
                    options.append((p["dist"][x][c] + p["dist"][c][y] - p["dist"][x][y], i, j))
            for add, i, j in sorted(options, key=lambda o: o[0]):
                if i is None: new.append([c]); break
                t = new[i][:j] + [c] + new[i][j:]
                if route_cost(p, t) is not None: new[i] = t; break
        c = cost(new)
        if c < c0 or rng.random() < np.exp(-(c - c0) / max(temp, 1e-9)): cur, c0 = new, c
        if c < best_c: best, best_c = new, c
    return best


def ortools(p, vans, seconds=30):
    """Google's open-source solver, given a fixed number of vans."""
    tw = p["tw"]; n = len(p["xy"]); m = pywrapcp.RoutingIndexManager(n, vans, 0); r = pywrapcp.RoutingModel(m); N = m.IndexToNode
    d = r.RegisterTransitCallback(lambda i, j: p["dist"][N(i)][N(j)]); r.SetArcCostEvaluatorOfAllVehicles(d)
    q = r.RegisterUnaryTransitCallback(lambda i: p["demand"][N(i)]); r.AddDimension(q, 0, p["capacity"], True, "load")
    t = r.RegisterTransitCallback(lambda i, j: p["dist"][N(i)][N(j)] + p["service"][N(i)]); r.AddDimension(t, tw[0][1], tw[0][1], False, "time"); T = r.GetDimensionOrDie("time")
    for c in range(1, n): T.CumulVar(m.NodeToIndex(c)).SetRange(*tw[c])
    s = pywrapcp.DefaultRoutingSearchParameters(); s.first_solution_strategy = E.FirstSolutionStrategy.PARALLEL_CHEAPEST_INSERTION
    s.local_search_metaheuristic = E.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH; s.time_limit.seconds = seconds
    sol = r.SolveWithParameters(s)
    if not sol: return None
    out = []
    for v in range(vans):
        i, path = sol.Value(r.NextVar(r.Start(v))), []
        while not r.IsEnd(i): path.append(N(i)); i = sol.Value(r.NextVar(i))
        if path: out.append(path)
    return out


def main():
    p = load(); R = {"stops": len(p["xy"]) - 1, "best_known": BEST_KNOWN}
    plans = {"Nearest stop first": nearest_first(p)}
    runs = [improve(p, plans["Nearest stop first"], 20, s) for s in range(3)]; scores = [check(p, r) for r in runs]
    plans["My improver (20 s)"] = runs[int(np.argsort(scores)[1])]; R["my_improver_3_runs"] = scores      # the middle run, not the luckiest
    plans["OR-Tools (20 s)"] = ortools(p, 6, 20)
    R["plans"] = {n: {"distance": check(p, r), "vans": len(r), "above_best_pct": (check(p, r) / BEST_KNOWN - 1) * 100} for n, r in plans.items()}
    # What would looser delivery times save? Same improver, same time, middle of 3 runs.
    R["wider_windows"] = {}
    for extra in (0, 15, 30, 60):
        q = {**p, "tw": [p["tw"][0]] + [(max(0, a - extra * 10), b + extra * 10) for a, b in p["tw"][1:]]}
        R["wider_windows"][extra] = float(np.median([check(q, improve(q, nearest_first(q), 20, s)) for s in range(3)]))
    json.dump(R, open("results.json", "w"), indent=2); print(json.dumps(R, indent=1))
    xy = np.array(p["xy"]); fig, ax = plt.subplots(1, 2, figsize=(9.5, 4.6)); col = plt.cm.tab10.colors
    for a, n in zip(ax, ("Nearest stop first", "My improver (20 s)")):
        for i, r in enumerate(plans[n]): q = xy[[0] + r + [0]]; a.plot(q[:, 0], q[:, 1], "-o", ms=3, lw=1.1, color=col[i % 10])
        a.plot(*xy[0], "ks", ms=9); a.set(title=f"{n}: distance {R['plans'][n]['distance']:.0f}", xticks=[], yticks=[])
    fig.tight_layout(); fig.savefig("figures/routes.png", dpi=150)


if __name__ == "__main__":
    main()
