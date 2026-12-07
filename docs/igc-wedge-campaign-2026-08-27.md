# The igc TX-timestamp wedge: 11-arm campaign, 2026-08-27

Host **TimeHat** (Pi 5, i226 on `eth1`, management on `eth0`/macb),
kernel `6.12.75+rpt-rpi-2712`.  PPS IN on SDP1 from PiFace PPS OUT,
EXTTS channel 0.  Rig: `tools/igc_tx_timeout_repro.py`, runner
`tools/igc_arm_campaign.sh`.  Raw artifacts:
`~/gt/igc-wedge-2026-08-27/` (27 files) plus `provenance/` (the two
`.ko` binaries and all three DKMS source trees).

Plan this executes: [igc-wedge-repro-plan.md](igc-wedge-repro-plan.md).
Patch inventory it corrects: [igc-kernel-patches.md](igc-kernel-patches.md).

## Verdict up front

1. **Neither TX load nor production-rate adjfine triggers the wedge.**
   Ten arms on a freshly loaded driver — TX from 1 Hz to 171 kHz,
   adjfine off or 1 Hz, both binaries, up to 90 minutes each — produced
   **zero** `tx_hwtstamp_timeouts` and uninterrupted EXTTS.
2. **The one run that did wedge inherited a already-failing NIC.**  Arm A
   is a clean picture of the wedge's *steady state* and says nothing
   about its *trigger*.
3. **The only run ever observed to enter the failing state was the one
   with unthrottled adjfine.**  That is a single 29 s observation, so it
   is a hypothesis, not a result.
4. **The `~44 min MTBF` in `igc-kernel-patches.md` did not reproduce**
   and should not be quoted as a standing property.
5. **The campaign's "patched" binary no longer ships.**  The rebase to
   `6.18.50-ppsfix.2` dropped the adjfine mitigation while keeping
   ppsfix, so results here do not transfer to the current driver.

## Driver identity

Identity was asserted, never assumed: `--expect-srcversion` is checked
against `/sys/module/igc/srcversion` before an arm runs and stamped into
every CSV row.  The runner reloads the module by absolute path before
**every** arm, so no arm can inherit a wedged predecessor.

| role | srcversion | DKMS lineage |
|---|---|---|
| patched | `34A0F0BF20444879727CD8F` | `igc/6.12.0-ppsfix.1` |
| stock | `6AF1066A96C3EFD60610B4A` | in-tree 6.12.75 |

This protocol exists because the 2026-04 record cannot say which binary
produced its observations.  It earned itself immediately: a shell bug
(`local src="$1" name="$2" dst="$STAGE/$name.ko"` — bash expands the
whole line before assigning, so `$name` was empty) staged both binaries
to the same path.  Every arm would have run whichever was staged last
while its CSV claimed the other.  The srcversion-equality guard aborted
the campaign before any arm ran.  Fixed in `f0a3b22`.

## Results

| arm | driver | adjfine | TX | TX pkts | timeouts | EXTTS/s | window |
|---|---|---|---|---|---|---|---|
| E1 | patched | off | 1 Hz | 1,201 | 0 | 1.00 | 1200 s |
| E2 | patched | off | 5 Hz | 4,505 | 0 | 1.00 | 900 s |
| E3 | patched | off | 20 Hz | 18,015 | 0 | 1.00 | 900 s |
| E4 | patched | off | 100 Hz | 60,008 | 0 | 1.00 | 600 s |
| E5 | patched | off | 1 kHz | 600,041 | 0 | 1.00 | 600 s |
| E6 | patched | off | unthrottled | 102,811,506 | 0 | 1.00 | 600 s |
| B | patched | 1 Hz | 1 Hz | 5,401 | 0 | 1.00 | 5400 s |
| C | stock | 1 Hz | 1 Hz | 5,401 | 0 | 2.00 | 5400 s |
| D | stock | off | 1 Hz | 3,601 | 0 | 2.00 | 3600 s |
| A2 | patched | off | 1 Hz | 3,601 | 0 | 1.00 | 3600 s |
| **A** | patched | off | unthrottled | 141,064,122 | **224** | ~0 | 900 s |

Absence over one window is not an MTBF.  The windows are stated; no rate
is derived from them.

## Arm A: steady state, not trigger

Arm A wedged hard and legibly — 224 timeouts in 112 bursts, metronomic:

```
n=1 burst -> +2.00 s -> n=3 burst -> +14.00 s -> repeat   (x56)
```

Period exactly 16.00 s, intra-burst spans 10–16 µs, max burst `n=3`
against 4 timestamp slots.  That is consistent with H1: the oldest slot
expires alone, `rd32(IGC_TXSTMPH_0)` destroys the hardware state the
other three were waiting on, those three are reaped together at the next
hang check 2 s later, then 14 s of quiet.

**But arm A did not start from a clean NIC.**  Its own baseline line
reads `tx_hwtstamp_timeouts: 12, tx_hwtstamp_skipped: 184172` at
`t=0`.  Counters are cumulative per module load, and the 29 s screening
run immediately before it (adjfine **unthrottled** + TX unthrottled)
ended at `8 / 178800` — a monotonic continuation, so **no reload
happened between them**.  Arm A inherited a NIC already in the failing
regime and merely sustained it under load.

E6 settles what arm A cannot: the *same* workload (102.8 M packets at
171 k/s, adjfine off, same patched binary) on a *freshly loaded* driver
ran 600 s perfectly clean.  Load is not the trigger.

## Hypothesis status

**H1 (orphaned-slot invalidation)** — supported as a *mechanism* of the
wedged state.  The 16.00 s metronome, the `n<=3` burst sizes and the
µs-scale intra-burst spans are what that mechanism predicts.  It does
not explain entry.

**H2 (adjfine TIMINCA race)** — alive, and not for the reason the plan
anticipated.  The plan said "both are dead if arm A wedges"; that is
right for H2 only if arm A's wedge *began* during arm A, and it did not.
The only run ever seen to enter the failing state is the screening run,
the only one with unthrottled adjfine.

One complication worth stating plainly: **the screening run used the
patched build, which contains the adjfine mitigation, and wedged
anyway.**  So either the mitigation is incomplete — it holds
`tmreg_lock` with interrupts disabled across the three register writes,
which narrows a software window but cannot gate a hardware capture — or
the trigger is something other than the TIMINCA race.  Those two are
separable by experiment (below).

## EXTTS findings

- **EXTTS dies ~14 s before the first TX timeout.**  In arm A: one event
  at `t=1 s`, first `>3 s` gap at `t=4.0 s`, first timeout at
  `t=16.0 s`.  Independently confirmed with `testptp`.  The plan's §4
  offered two orderings; this is a third.
- **EXTTS does not self-recover.**  After arm A, with all TX load
  stopped, `testptp` saw nothing in 12 s.  Only an `rmmod`/`insmod`
  cycle restored it.  Operationally: a host that loses EXTTS this way
  stays dead until the driver is reloaded — PPS capture does not resume
  when the traffic stops.
- **Event *counts* are not comparable across binaries.**  Patched
  delivers 1.00 events/s from a 1 Hz PPS IN; stock delivers 2.00.  Stock
  timestamps both edges and ppsfix suppresses one.  Measured over 5400 s
  and 3600 s arms.  Compare "did EXTTS stop", never "how many".

## The campaign's binary no longer ships

Verified 2026-12-06 against the archived DKMS trees.  TimeHat now runs
`igc/6.18.50-ppsfix.2` (`9DF4A8992EB645E54F3E2C4`).

- **ppsfix is intact** — both module parameters (`edge_check_delay_us`,
  `edge_check_invert`) appear identically in both trees.
- **The adjfine mitigation is gone.**  The old
  `igc_ptp_adjfine_i225()` wraps `wr32(IGC_TIMINCA, inca)` in
  `tmreg_lock` plus a `TSYNCTXCTL` ENABLED clear/restore, under the
  comment *"Changing TIMINCA while the hardware is capturing a TX
  timestamp corrupts the timestamp, causing 'Tx timestamp timeout.'"*
  The new function is bare upstream: compute, one write, return.  The
  sequence appears **zero** times anywhere in the new tree.
- The `TXSTMPH_0` missing-interrupt workaround is present in **both**,
  with equivalent race detection; the new one hoists the `TXSTMPL`
  baseline read earlier, narrowing the window.  It was not restored from
  absence.

This is the DKMS package-name misnomer causing a real defect: the
package named `ppsfix` carried **two** patches, and the rebase preserved
the one it is named after.  Checking "all ppsfix hunks present" is true
and is the wrong test.  See [misnomers.md](misnomers.md).

## What remains

**The decisive experiment** (~30 min, needs an i226): unthrottled
adjfine from a freshly loaded driver, repeated, on both the mitigated
(`6.12.0-ppsfix.1`) and unmitigated (`6.18.50-ppsfix.2`) builds.  The
mitigation's presence is then the independent variable:

- wedges sooner/more often unmitigated ⇒ the TIMINCA race is real and
  the dropped patch was load-bearing ⇒ restore it;
- indistinguishable ⇒ the trigger is elsewhere and the patch was
  treating a coincidence.

Blocked on hardware: TimeHat is the only host that has run a ppsfix igc
and is on indefinite loan.  ptBoat and otcBob1 run *stock* in-tree igc
with neither patch — and, incidentally, ptBoat disciplines an i226 PHC
via adjfine with no mitigation at all and showed zero timeouts over
3 d 15 h, which is further evidence against the ~44 min figure.
