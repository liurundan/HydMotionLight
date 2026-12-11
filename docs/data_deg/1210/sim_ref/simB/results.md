# I1 option B study (2026-12-11) — scratch sim, simB/varb.py + run_b.py

## Scenarios

- **Non-stall:** L recording start. The melt rises at k 12.9 bar/mm, then plateaus at Pm 80 or 50 bar. Plant area is ×0.92, 1.00 or 1.08. Plim = P_ss(46=0) + gap, with gap 3, 4, 5, 6 or 8 bar.
- **Speed figure:** the worst ratio against the 46=0 PI with the same Plim, over seeds 1–3. Each seed takes the smaller of two ratios: mean speed over 300–1500 ms, and travel over 0–1500 ms.
- **Stall:** the 91-run robust set (final15 resetP). Base reproduces it exactly: worst 4.82, none over 5.

## Variants

| Variant | What it changes | Non-stall speed vs 46=0 | Stall: worst OS / runs over 5 bar |
|---|---|---|---|
| base (shipped) | — | 83–98 % (also at gap 8: 90–96 %) | 4.82 / 0 |
| B1 (user's option B: cap = Qhold + learned E·min(1, vs/vL)) | learns only on velocity-selected scans, which almost never occur | identical to base | (not run; no effect) |
| E | ERF tracking I = Qv − base, no −kp·e (as the 46=0 PI does) | 85–100 % | 9.85 / 29 |
| EK10 | E plus cap Qhold + 0.10·Kv·vs | 92–100 % | 14.76 / 29 |
| EK10R | EK10 plus release when P < Plim − M and Ṗ ≤ 0 | 99–100 % | 14.76 / 55 |
| R | release rule only | 94–100 % | 9.17 / 51 |
| K10R, E2K10R, E2R | combinations | 94–100 % | 9.2–13.2 / 51–59 |

## Mechanism (from trace.py, Pm 80, area 1.0, Plim 118)

1. **Engagement at start-up.** In the first ~70 ms the start-up pressure rise looks like a stall approach: Ṗ ≈ 650 bar/s gives D ≈ 40 bar, so the brake engages at about 80 bar.
2. **Negative integral seed.** The handover seeds I = q_prev − ṙ/(Kq·G) − … ≈ −294 rpm.
3. **Pressure held low.** The integral unwinds at ki·e ≈ 900 rpm/s, so P is held 15–20 bar below its free value for ~300 ms, and the screw slows with it (v = (P − Pm)/c).
4. **Steady-state hovering.** The tracking I = Qv − base − kp·e leaves the pressure path tied with Qv, so the min-select hovers and P sits a few bar under its free value: speed −3 to −6 %.
5. **Qhold cap.** It binds only when plant flow exceeds Kv·vs by more than Qhold + kp·e (area ×1.08). This is what the reviewer identified, and it is the smallest contributor.

## Conclusion

The same terms that cause the non-stall slowdown are load-bearing for the ≤5 bar stall:
- the −kp·e tracking during braking;
- not releasing while Ṗ dips during braking.

At handover a non-stall pressure rise and a stall approach look the same. A fix needs a new stall/non-stall discriminator and a new sim round.

The 1210 real-data replay shows no trigger in segments 1–3 (Task 6 Step 3), so the 100# machine's current recipe is not exposed.
