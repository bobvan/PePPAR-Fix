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

| arm | result |
|---|---|
| control, plain ppsfix.2, PHC held in the race zone | **3 deaths in 16.4 min**, TSICR `0x00000e29` each time |
| tsicr.1, 63 min / ~15,000 interrupts | no TSICR warning of any kind |
| tsicr.1, positive side at ASPM L1 **off** | **0 deaths in 45 min** |
| tsicr.1 at ASPM L1 **on**, E = −5.5…−9.5 µs | queued 2026-12-21 ~18:45Z |

**The L1-on arm is the one that matters for us**: per Bob's decision the kernel
default (L1 on) is the shipping state, and with L1 on the race zone moves out to
|E| ≈ 7.5 µs.  A pass at L1-off is not a pass at L1-on.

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
