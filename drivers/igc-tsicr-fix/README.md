# igc TSICR re-read fix — the time-sync interrupt latch

**Status: NOT wired into any build path.**  Neither `../igc-ppsfix/rebase.sh`
nor `../igc-timehat-edge*/build-and-install.sh` applies this patch.  Apply it
deliberately, or wire it in once validation closes (below).

## What it fixes

`igc_tsync_interrupt()` does a **single read-to-clear** of TSICR.  ICR.TS is
raised only when TSICR's internal value transitions **zero → non-zero**.  A
cause that sets in the same cycle as the handler's read is neither returned nor
cleared, so TSICR goes from the old causes straight to that one **without ever
passing through zero** — and the hardware raises no further time-sync interrupt.
Ever.  Target-time (PEROUT) output stops, EXTTS stops, and AUTTn stays latched
with AUXSTMPn unread.

**Nothing is logged, and the vector looks healthy** — EIMS bit 0 set, EICR 0,
the kernel irq not disabled, TSIM intact.  The dead state is only visible in
TSICR/TSAUXC, which `ethtool -d` **does not dump** (see
`../../docs/igc-kernel-patches.md`).

The fix: re-read TSICR until it reads zero, handling every value read, capped
at 8 passes with a rate-limited warning rather than spinning in hard IRQ.

## Recovery on a wedged host, with no reload

```
read TSICR      0xB66C   (32-bit)
read AUXSTMPL0  0xB65C
read AUXSTMPH0  0xB660
```

The vector resumes at once.  **TT0 then needs re-arming** — re-establishing the
PEROUT does it.

> ⚠ **The one-look rule.**  The read that *diagnoses* the latch is the read that
> *cures* it.  There is no confirming re-read: the first TSICR read is the only
> observation that will ever exist for an occurrence.  Capture it or lose it.

## Attribution

Mechanism and fix are **BBGresearch's** (Caleb, Hardy, and their lead),
measured on TimeHat 2026-12-21 against our `igc/6.18.50-ppsfix.2` build.  This
patch file is regenerated against our tree so it does not overlap the AUTT1
latch fix, which belongs in `../igc-ppsfix/ppsfix.patch` because it repairs our
own edge-check code.  Their original combined patch and the dead-state register
dumps are archived outside this repo (the dumps include MAC address registers
via `IGC_RAL`/`IGC_RAH` and must not be committed here).

## Validation status

| arm | duration | deaths | significance |
|---|---|---|---|
| control, plain ppsfix.2, PHC held in the race zone | 7.8 min | **3** | the baseline |
| tsicr.1, ASPM L1 **off**, same band | 40.8 min | **0** | p = 0.014 |
| tsicr.1, ASPM L1 **on**, ∣E∣ 6.5–8.5 µs | 42.7 min | **0** | p = 0.061 — **suggestive, not 95 %** |
| tsicr.1, exit-read zones, both settings | — | **0** | clean |
| TSICR cap warning | ~55,000 interrupts | **0** | `while (tsicr)` is not misfiring |

Their p = 0.014 at L1-off is **conservative**: the naive Poisson figure against a
0.385/min baseline is 1.5e-7 and the exact conditional test (all 3 events landing
in the first window) gives 0.0041.  Their L1-on bound of **≤ 0.070 deaths/min** is
the assumption-free rule of three on 0 events in 42.7 min, confirmed here.  The
L1-on p must be scaled against the **L1-on** baseline rate, which is sparse — that
is why 42.7 clean minutes buys only p ≈ 0.06 there and not the near-zero the
L1-off rate would imply.

**The L1-on merge band is measured**: about 4 µs further out and 1.6× wider than
at L1 off.

**Read the L1-on row as the one that governs us**: per Bob's H-SW-13 decision the
kernel default (L1 on) is the shipping state.  The fix is **proven at L1-off and
only suggested at L1-on** — the mechanism is the same and the band is merely
shifted outward, but the direct evidence in the shipping configuration does not
reach 95 %.

## Open question for upstream

This patch loops `while (tsicr)`; the alternative is `until (TSICR & TSIM) == 0`.
They differ only on the **unnamed bits 9–11** seen set in the dead state.
Evidence that they are equivalent *on this hardware*: a single-read driver ran
for months, which it could not have done if a non-enabled sticky bit could hold
TSICR non-zero — the zero → non-zero rule would have killed ICR.TS at the first
interrupt after boot.  That shows equivalence here, **not which form the
hardware actually requires.**  Resolve before any netdev submission.

Note `netdev_dbg` is compiled out without dynamic debug, so the per-pass line is
usually invisible; the `netdev_warn` cap message is the only one that appears.

## Relation to our other igc patches

- `../igc-ppsfix/` — Patch 1, the PPS edge filter.  **Also carries the AUTT1
  latch fix**, which is a bug in that patch's own code.
- `../igc-adjfine-fix/` — Patch 2, TIMINCA corruption during `adjfine`.
  **A different fault from this one**, which is a candidate explanation for why
  Patch 2 reduced but never eliminated our wedge.
