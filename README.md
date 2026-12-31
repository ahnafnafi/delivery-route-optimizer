# Planning van routes for 100 timed deliveries

*Personal portfolio project on public data. Not work for a client or employer.*

**Short answer: a short search cuts driving by 43%** compared with always driving to the nearest stop, and gets within 1.4% of the best published answer for this benchmark.

## Results

100 stops, each with a delivery window, a load and a service time.

| Plan | Distance | Vans | Above best known (776.1) |
| --- | --- | --- | --- |
| Nearest stop first | 1,391.5 | 5 | 79% |
| OR-Tools, basic settings, 20 seconds | 865.5 | 4 | 12% |
| **This improver, 20 seconds** (middle of 3 runs) | **786.7** | 5 | **1.4%** |

![Routes](figures/routes.png)

This does not mean the code here beats OR-Tools in general. OR-Tools ran on its basic settings, on one problem, and it used one van fewer.

## How the improver works

1. Start from the "nearest stop first" plan.
2. Remove 4 to 15 stops that are near each other.
3. Put each one back where it adds the least distance without breaking a rule.
4. Keep the new plan if it is better. Early on, sometimes keep a slightly worse one, to avoid getting stuck.
5. Repeat until time runs out.

A separate `check()` function re-checks every plan from scratch: no overloaded van, no late stop, no missed customer.

## The business question: what do strict delivery times cost?

| Window made wider on each side by | Distance |
| --- | --- |
| 0 | 787 |
| 15 time units | 761 |
| 30 | 731 |
| 60 | 712 |

Widening windows by 30 units saves 7% of driving. A company could offer customers a small discount for a wider slot and compare it with the fuel saved.

## Limits

One benchmark problem with straight-line distances and no traffic. Dhaka would need real travel times by hour of day. The search depends on computer speed, so your numbers will differ slightly.

## Run it

```bash
pip install -r requirements.txt
python routes.py    # about 6 minutes
```

## Credits

Benchmark RC208 by Solomon (1987), as distributed with [PyVRP](https://github.com/PyVRP/PyVRP) (MIT licence).
