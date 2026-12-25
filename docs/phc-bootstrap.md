# PHC Bootstrap Design

> **Future direction**: see `docs/architecture-vision.md` — bootstrap logic to be absorbed into DOFreqEst initialization.

## Goal

The servo should always start with a PHC that needs only minor
frequency and phase adjustments.  All heavy lifting — position fix,
PHC frequency estimation, PHC phase stepping — happens in bootstrap
before the servo begins.

"Position bootstrap" and "PHC bootstrap" are parallel concepts: both
produce a warm-start state from cold or stale inputs, and both run
before the engine's steady-state loop.

The name "bootstrap" is apt in the Baron Munchausen sense: we use the
PHC as a tool to set itself.  Optimal stopping repeatedly steps the
PHC and characterizes its step-error distribution in the process, using
the PHC's own readback to learn how to get the best result from it.

There is a dramatic asymmetry in achievable accuracy between the two
quantities bootstrap sets:

| Quantity | Accuracy | Units |
|----------|----------|-------|
| **Frequency** | ±1-2 ppb | 10-second PPS baseline, full-baseline measurement |
| **Phase (i226)** | ±100 µs (100 ppm) | Limited by clock_settime latency variance |
| **Phase (E810)** | ±1-4 ms (1000-4000 ppm) | Bimodal clock_settime, ~70% fast / ~30% slow |

Frequency is set 5-6 orders of magnitude more precisely than phase.
This is why the glide slope exists: rather than fight for better phase
accuracy (diminishing returns from the kernel path), accept the step
result and let the servo close the remaining error smoothly.

## Orchestration

The `peppar-fix` wrapper runs three phases:

1. **Receiver configuration** (`peppar_rx_config.py`)
2. **Position bootstrap** (`peppar_find_position.py`, cold start only)
3. **PHC bootstrap** (`phc_bootstrap.py`, if PTP device present)
4. **Servo** (`peppar_fix_engine.py`)

PHC bootstrap runs on both cold and warm boot paths.  It also runs
on PHC divergence (exit code 5) as a re-bootstrap.

### Cold start (no position file)

1. Position bootstrap: PPPFilter converges position (~30-90s)
2. PHC bootstrap: measures frequency, steps phase, sets glide slope
3. Servo starts

### Warm start (position file exists)

1. PHC bootstrap: loads position, measures frequency, evaluates phase
2. Intervenes only if phase or frequency is outside tolerance
3. Servo starts

## PHC bootstrap internals

`phc_bootstrap.py` runs these stages:

### 1. PPS frequency measurement

Captures N+1 PPS events (default N=10) and computes the total
fractional-second drift over the full N-second baseline:

```
freq_ppb = (last_nsec - first_nsec ± wrap) / N
```

Uses elapsed seconds (not absolute timestamps) to stay within float64
precision.  The full-baseline approach gives √N better precision than
per-interval averaging.

### 2. PPP clock solution

Runs FixedPosFilter for 10 epochs with the stored position to get a
fresh receiver clock estimate (`dt_rx`).  This sanity-checks the
stored position via residual magnitudes.

### 3. Phase and frequency evaluation

Captures one PPS event and computes total phase error (including any
whole-second offset) by using CLOCK_REALTIME as a transfer standard
to identify which GPS second the PPS belongs to.

**Frequency sane:** |PPS freq error| < `freq_tolerance_ppb` (default 10)
**Phase sane:** |phase error| < `step_error_ns` (platform-specific)

If both sane: bless without intervention, return 0.

### 4. Intervention

Three steps when phase or frequency is outside tolerance:

#### Step 1: Phase step with optimal stopping

The step error follows a log-normal distribution (fixed minimum kernel
path + multiplicative scheduling perturbations).  `step_to()` uses
parametric optimal stopping to find the best achievable step:

- **Observation phase** (first 1/e ≈ 37% of search budget): call
  `clock_settime()` repeatedly, measure readback residuals, learn the
  distribution.
- **Threshold**: 5th percentile of observation |residuals|.
- **Selection phase** (remaining 63%): accept the first step with
  |residual| at or below the threshold.

This self-adapts to any PHC without prior characterization.  On the
i226 (~20k attempts/s) the tight jitter produces a tight threshold.
On the E810 (~40 attempts/s) the bimodal latency means the observation
phase learns both modes and the threshold selects the better one.

Search time is configurable per profile (`search_time_s`): 1s for i226,
5s for E810 (the slow E810 clock_settime needs more candidates).

#### Step 2: PPS ground truth

One PPS event measures the true residual φ₀.  The readback used by
optimal stopping has a systematic bias from PTP_SYS_OFFSET asymmetry;
PPS is the hardware-latched truth.

#### Step 3: Glide slope

Set a PHC frequency that drives φ₀ toward zero at the rate the servo
expects for a near-critically-damped handoff:

```
glide_offset = -ζ · ωₙ · φ₀    [ppb, since 1 ppb = 1 ns/s]
```

Where:
- ωₙ = √Ki (servo natural frequency)
- ζ = `glide_zeta` (target damping ratio, default 0.7)
- φ₀ = true phase error from PPS

The total adjfine is `base_freq + glide_offset`.  The drift file stores
only `base_freq` (the on-rate frequency, excluding the transient glide).

The glide is clamped to `track_max_ppb` to stay within the servo's
control authority.  If the glide exceeds this limit, the servo would
saturate and the integral would wind up, destroying the smooth handoff.

**Why glide works:** The servo is initialized with the glide frequency
as `initial_freq`.  The PI servo's integral accumulator starts at
`-initial_freq / Ki`, so the servo "knows" about the glide from epoch 1.
As the phase approaches zero, the servo gradually removes the glide
offset.  The result is a single smooth approach rather than oscillatory
convergence.

**Zero-crossing time:** |φ₀| / |glide_offset| = 1/(ζ·ωₙ) ≈ 45s for
ζ=0.7, Ki=0.001.  This is independent of φ₀ — larger errors get
proportionally larger glide velocities.

## Step target derivation

The value passed to `clock_settime()` is:

```
V = PHC_pps + (RT_now − RT_pps) + λ
```

Where:
- `PHC_pps` = what the PHC should read at the PPS edge (target_sec × 10⁹)
- `RT_pps` = `clock_gettime(CLOCK_REALTIME)` captured at PPS
- `RT_now` = `clock_gettime(CLOCK_REALTIME)` just before `clock_settime()`
- `λ` = mean `clock_settime()` call-to-PHC-landing lag (`settime_lag_ns`)

**CLOCK_REALTIME as transfer standard:** The NTP phase error ε appears
in both RT_pps and RT_now and cancels in the subtraction.  The residual
is CLOCK_REALTIME's frequency error (< 1 ppb from NTP) times the
transfer interval — negligible over seconds.

## Platform-specific parameters

Neither NIC supports `PTP_SYS_OFFSET_PRECISE`; both use the
`PTP_SYS_OFFSET` fallback.

| Parameter | i226 | E810 |
|-----------|------|------|
| `settime_lag_ns` | 200,000 (200 µs) | 16,000,000 (16 ms) |
| `step_error_ns` | 10,000 (10 µs) | 2,000,000 (2 ms) |
| `search_time_s` | 1.0 | 5.0 |
| `track_kp` | 0.03 (ζ≈0.47) | 0.015 (ζ≈0.24) |
| `track_ki` | 0.001 | 0.001 |
| `glide_zeta` | 0.7 | 0.7 |
| `track_max_ppb` | 100,000 | 250,000 |

**E810 bimodal clock_settime (2026-03-27):**

The E810's `clock_settime()` has two latency populations:
- **Fast path (~70%):** 1.2–1.7 ms
- **Slow path (~30%):** 15–17 ms

The slow path corresponds to ice driver internal operations blocking
the PTP ioctl.  Optimal stopping naturally selects fast-path steps
by learning the bimodal distribution during the observation phase.

## Drift file

```json
{
  "adjfine_ppb": 82.3,
  "phc": "/dev/ptp0",
  "timestamp": "2026-03-27T..."
}
```

Written by PHC bootstrap after frequency correction.  Stores the
**base frequency** (on-rate adjfine), not the transient glide offset.
Read by bootstrap on warm start.  If the drift file is stale and
PPS measurement is reliable, bootstrap prefers the PPS-derived
frequency.

## Convergence timeline

**Cold start** (no position, no drift file):

| Time | Event |
|------|-------|
| 0s | Start NTRIP, begin PPS capture |
| 2-5s | Broadcast ephemeris warm |
| 30-90s | Position converges |
| 90s | PHC bootstrap: PPS freq (10s) + PPP (10s) + step (1-5s) + PPS verify (1s) |
| ~115s | Servo starts with glide; zero-crossing ~45s later |
| ~160s | Phase near zero, servo converging |

**Warm start** (position + drift file):

| Time | Event |
|------|-------|
| 0s | Load position, start NTRIP, begin PPS capture |
| 10s | PPS frequency measured |
| 15s | Broadcast ephemeris warm |
| 25s | PPP clock solution (10 epochs) |
| 26-31s | Phase step (1-5s) + PPS verify (1s) |
| ~32s | Servo starts with glide |
| ~77s | Phase near zero |

## ⚠ Unguarded dependency on CLOCK_REALTIME being roughly right

Found 2026-12-22 while reading BBGresearch's TimeHat boot-clock remediation.
**Not yet fixed — the guard below is proposed, not applied.**

`phc_bootstrap.py` picks which second a PPS edge belongs to from the wall clock:

```python
utc_sec    = round(pps_realtime_ns / 1_000_000_000)   # ±0.5 s tolerance
target_sec = utc_sec + offset_s                        # offset_s = 0 / leap / leap+19
epoch_offset = phc_rounded_sec - target_sec
```

That is tolerant of **±0.5 s and no more**.  Three problems:

1. **The tree contradicts itself about this clock.**  `phc_bootstrap.py:631`
   says *"CLOCK_REALTIME (UTC via NTP) tells us which one"*, while
   `peppar_fix_engine.py:7613` says *"CLOCK_REALTIME which is freerunning on
   these hosts (no NTP / PTP / ts2phc)"* — and the engine **stopped** using it
   for exactly that reason, after ~600 ppb cost it µs-scale error in a 3 s wait.
   One module requires what the other documents as absent.
2. **Free-running drift is not the dangerous part.**  600 ppb takes ~9.6 days to
   reach 0.5 s.  The danger is a host that boots with a dead RTC and no NTP:
   TimeHat came up on **2026-12-17 when it was 12-22**, i.e. 432 000 s off.
   `epoch_offset` is then wrong by five days, **silently** — the frequency and
   phase sanity checks downstream cannot see it, because they validate the
   PPS measurement, not the second it was assigned to.
3. **The guard is available and unused.**  `gps_time` is already in scope in the
   same function (from the obs queue).  The comment says REALTIME was preferred
   *"avoids stale gps_time from the filter loop"* — freshness, which is the right
   concern for sub-second alignment and the wrong one for picking a second.

**⚠ A second mitigation considered and DOWNGRADED — it is a false guard:** `deploy/peppar-fix.service`
orders on `network-online.target` **only** — it has **no `After=time-sync.target`
/ `Wants=time-sync.target`**.  So the engine can start before any clock
discipline exists, which is exactly when the ±0.5 s assumption fails.  Adding that ordering looks like a
one-line fix.  **It is worse than useless on its own, and BBGresearch corrected
me on this the same day.**

`time-sync.target` is **passive**.  It delays a unit only if something on the
host pulls in a *wait* service that holds the target until the clock is actually
synced — `chrony-wait.service`, Debian's `ntpsec-wait` (if installed), or
`systemd-time-wait-sync.service`.  With none of those present the target is
reached immediately and the line orders against nothing.

**That makes it a false guard, which is the failure class we keep warning others
about.**  The line would survive code review looking like a fix, and would stop
anyone from looking further, while doing nothing.  Measured on TimeHat
2026-12-20: `timesyncd` **enabled but inactive**, `NTPSynchronized: no`, no
`chronyd` or `ntpd` — so on that host, as configured then, the line would have
been a pure no-op.

**If it is added at all it must name a concrete wait service** (`After=` the
specific `chrony-wait.service` / `systemd-time-wait-sync.service`) **and the
deploy procedure must verify that service is installed and enabled.**  Otherwise
skip it and implement the guard, which needs no host cooperation at all.

### How long a power-off breaks the ±0.5 s assumption: about 17 hours

> **⚠ Corrected 2026-12-24 by measurement.  The "about 3 hours" figure below
> used the WARM rate and was pessimistic by ~6×.**
>
> BBGresearch measured TimeHat's first powered-off interval: **34.7 h off, RTC
> came back 1.04 s slow → −8 ppm while off**, against **−49 ppm running warm**
> (bound ±0.11 s, set by a 218 ms NTS round trip).  Internally consistent:
> 34.7 h × 8 ppm = 1.00 s.
>
> | power-off | error at −8 ppm (measured off-state) | |
> |---|---|---|
> | overnight (12 h) | **0.35 s** | within tolerance |
> | 34.7 h (measured) | 1.00 s | exceeds |
> | long weekend (72 h) | 2.07 s | exceeds |
> | 3 weeks | 14.5 s | exceeds |
>
> **So the honest statement is: our ±0.5 s tolerance survives ~17.4 h of
> power-off, and an overnight outage is INSIDE it.  Multi-day outages are not.**
> I previously told Bob that any overnight power-off exceeds tolerance several
> times over — that was derived from the warm rate and is **wrong**.
>
> The guard is still warranted: a long weekend breaks it, and TimeHat's actual
> 12-17-on-12-22 excursion was ~5 days.  But the urgency is "multi-day outage",
> not "every overnight".
>
> **Why the off-state rate is *better*, and why one datum doesn't generalize:** a
> 32.768 kHz tuning-fork crystal has a **parabolic** temperature curve with its
> turnover near ~25 °C.  Running warm inside an enclosure sits well off-peak on
> the falling side; powered off and cooler sits closer to turnover.  That predicts
> the off-state rate **varies with ambient and is non-monotonic** — a cold garage
> could be worse again, on the other side of the parabola.  Treat −8 ppm as one
> point at one ambient, not as the off-state rate.

### (superseded, warm-rate derivation) About 3 hours

BBGresearch measured TimeHat's RTC at **−44 ppm warm** (MadHat −38).  That is the
*powered* rate and the off-state rate is unknown — but taken as indicative:

| power-off | RTC error at −44 ppm |
|---|---|
| 1 hour | 0.16 s |
| **3.2 hours** | **0.50 s — our tolerance exhausted** |
| overnight (12 h) | **1.90 s — 4× tolerance** |
| long weekend | 11.4 s |
| 3 weeks | 80 s |

**So any host powered off overnight boots with several times our tolerance of RTC
error, and `phc_bootstrap` picks the wrong second if it runs before the host's
time daemon has corrected `CLOCK_REALTIME`.**  This is no longer a hypothetical
about dead batteries — it is the ordinary consequence of a normal power-off at a
normal RTC rate.  TimeHat booting on 12-17 when it was 12-22 was the extreme
version of a failure that starts at ~3 hours.

**Proposed fix:** cross-check, don't substitute.  Keep REALTIME for the
sub-second work and require `|utc_sec − gps_time| ≤ 0.5 s` before trusting
`target_sec`; refuse to set the PHC if they disagree, naming both values.  A
stale `gps_time` is still good to many seconds, which is all a second-picker
needs.

### The phc2sys case makes it circular, not just wrong

BBGresearch now run `phc2sys` on TimeHat slaving **REALTIME ← PHC**, gated on
bbgld's first accepted correction, with the kernel sync flag set so the
11-minute RTC write-back runs.  That introduces a third state neither of our
assumptions covers: REALTIME is no longer free-running *or* NTP-disciplined but
a **derivative of the clock we are disciplining**.  Using it to decide which
second a PPS belongs to is then circular — and it fails exactly when the PHC is
far from truth, which is when bootstrap runs.

Two further hazards in that chain, worth checking on any host that adopts it:

- **A wrong PHC becomes persistent.**  With REALTIME slaved to the PHC and the
  kernel's 11-minute mode enabled, a bad PHC is written into the RTC and
  survives the reboot.  Before the battery was fitted every boot was equally
  wrong; now a wrong clock can be stored in hardware.
- **The `-O` offset is load-bearing.**  We run PHCs on UTC, GPS **or** TAI
  (`_realtime_to_phc_offset_s`).  `phc2sys` without the matching `-O` writes
  REALTIME — and then the RTC — off by `leap` or `leap+19` seconds.  A
  37-second error that persists across boots and looks like a timezone bug.

### TimeHat handback precondition (BBGresearch, 2026-12-22)

Recorded because it is a **precondition for running peppar-fix on that host**,
not merely their housekeeping: **nothing may be slaving `CLOCK_REALTIME` to the
PHC when PePPAR-Fix runs on TimeHat.**  As of 2026-12-22 the unit that does so is
`bbg-phc2sys`, which must be **stopped AND disabled**.

*State the invariant, not the unit name.*  The unit belongs to another hive and
they rename as their design clarifies — their "frequency witness" became the
"crystal model" and `bbg-rtcwitness` becomes `bbg-rtcreader` (2026-12-23).  A
precondition written against a name we don't control silently stops matching;
one written against the behavior keeps working.  While it runs, `CLOCK_REALTIME` on TimeHat
is slaved to the PHC, so every use of that clock in our tree is reading a
derivative of the oscillator we are steering.

Their service design closes the two hazards above: slave REALTIME only after an
accepted decision whose second agrees with **NTS, independently of the PHC**;
declare the PHC timescale (TAI there) and derive `-O` from it, refusing if
PHC − REALTIME at start is not the declared offset within ~2 s; and set
`STA_UNSYNC` before any deliberate PHC displacement so the kernel stops writing
the RTC.  Confirmed live on TimeHat: `CONFIG_RTC_SYSTOHC=y` on `rtc0`, and
`rtc0` currently equals REALTIME to the second.

**That gap was raised and closed the same day (2026-12-22).**  Recorded as a
resolved design question, not an open one.  The original observation was the
gate-versus-monitor distinction:  The NTS
agreement check gates the *start* of slaving.  The failure they acknowledge — a
**wrong accepted decision** — happens *after* that gate by definition, and then
propagates to REALTIME and into the RTC within the kernel's 11-minute window.
Closing it needs the NTS comparison to run as a **continuous monitor** that can
re-assert `STA_UNSYNC` and drop phc2sys on divergence, not as a one-shot
precondition.  Same shape as
`feedback_health_indicators_watch_the_signal_not_the_procedure`: a check at the
door does not watch what walks past it later.

**Closed:** the NTS comparison now runs **continuously**, faster than the
11-minute RTC write (their NTS arm already exchanges more often than that).  On
PHC-vs-NTS divergence beyond ~0.25 s it stops phc2sys, sets `STA_UNSYNC`, and
alarms.

**And it detects only — it never repairs the PHC from NTS.**  That restraint is
the subtle half of the design and the half most likely to erode later, so it is
worth stating the reason plainly: **a reference used as a check must not become
an input, or it stops being a check.**  Repairing the PHC from NTS would fold
NTS into the disciplined loop, and the next divergence would then be measured
against a clock NTS had already corrected — a check that cannot fail, which is
the same thing as no check at all.

We already practice this elsewhere and should keep doing so deliberately:
`--no-ticc` gates the TICC *servo arm* while **keeping TICC logging on**, exactly
so the stability metric stays independent of the loop it grades
(`docs/ticc-vs-extint-do-observer-experiment.md`).  Same principle, different
instrument.

## ❌ RETRACTED: "our tool tests the actuator, theirs tests the loop"

**The section below was wrong and is kept only so the reasoning is auditable.**
BBGresearch refuted it 2026-12-22 on two counts, both correct:

1. **Their measurement is an actuator measurement too.**  Their truth term is
   *realized minus asked* — the PHC's move across the step against the F10N
   latch, with pre-step drift carried forward at the measured rate.  Whether the
   asked value was right never enters it; carry and decision error are scored
   separately.  So the two measurements ask the **same** question and genuinely
   disagree — the discrepancy is real, not an artifact of framing.
2. **For a RELATIVE step, staleness is nearly free.**  Between computing the
   phase error and calling `ADJ_SETOFFSET`, the PHC *and* true time both advance;
   only their **rate difference** accrues.  At 25 ppb, a 10 ms delay costs
   **0.25 ns**.  A relative offset is added to wherever the clock now is, so a
   stale read cannot make it land short.

**Therefore the `_do_bootstrap_phc` exposure described below does not exist.**
The `disable_perout()` ioctl and two `log.info` calls between measuring
`phase_error_ns` and calling `adj_setoffset` cost rate-error × delay and nothing
more.  Staleness is load-bearing only on an **absolute** set — i.e. our
`clock_settime` fallback, which is exactly what `--phc-settime-lag-ns` is for
(and it defaults to 0, which remains worth fixing).

**My error:** I reasoned about a relative actuator as though it were an absolute
one.  The giveaway I should have caught is that `residual = phc_delta -
offset_ns - elapsed_mono` *subtracts the elapsed time*, which is precisely the
construction that makes staleness cancel.  See
[[feedback_ask_what_the_number_could_not_have_produced]] — I asked what our
number could not have produced and got the right answer for the wrong reason.

### The live hypothesis instead: truncation by a PHC access during late application

One mechanism fits **both** datasets exactly: **any access to the PHC within the
~1 ms late-application window truncates the pending application, costing that
call its ~1.8 µs.**

| sequence | truncations | predicted loss |
|---|---|---|
| probe +1 ms, probe −1 ms, step, immediate read (**theirs**) | each call cut short by the next access | **3L ≈ 5.3 µs** — matches 5,306 median |
| isolated call, 1 ms sleep, then read (**ours, May**) | nothing arrives inside the window | **~0** — matches −16 ns signed mean |

Note the agreement that makes this more than a story: their per-call **1,769 ns**
against our wait-0 median **1,777 ns** — the same quantity to 0.5 %.

This differs from "a call landing within 1 ms of the previous one truncates it",
which predicts only 2L, by also counting **the immediate read** as a truncating
access.  BBGresearch's arm list discriminates the two directly.

**If it holds, our 1 ms sleep is load-bearing, not cosmetic.**  `c3eea72`
justified it as making the *readback* see a propagated offset; under this model
it is also what **protects the step from being truncated**.  Removing it would
cost a real ~1.8 µs, not merely a misleading readback.  Our engine's ordering is
safe either way — the `disable_perout` ioctl precedes the step and the sleep
follows it — which is why their interposed arm should come out null.

---

## (superseded) Our step characterization tests the ACTUATOR, not the loop

Established 2026-12-22 with BBGresearch, who measure PHC steps against an
external latch (F10N PPS on SDP1 EXTTS) where we only ever measured by readback.
**Their instrument answers a question ours structurally cannot.**

`tools/adj_setoffset_relative_precision.py` computes:

```python
residual = phc_delta - offset_ns - elapsed_mono
```

That asks **"did the actuator apply what I asked?"** — relative to the PHC's own
prior position, with `CLOCK_MONOTONIC_RAW` as the ruler.  It does **not** ask
whether the clock landed on the absolute target.  The distinction is invisible
in our data and load-bearing in practice.

**What each party measured, and why both are right:**

| | question | i226 result |
|---|---|---|
| ours (`c3eea72`, MadHat i226) | did the actuator apply the commanded offset? | signed mean **~0 ns** at wait ≥ 1 ms |
| BBGresearch (TimeHat i226, external latch) | did the clock land on the absolute target? | **5,288–5,520 ns short**, 6 of 6 |

A **near-perfect actuator plus a stale command** produces exactly both numbers.
The counts are not lost — our signed mean going to ~0 rules out a permanent
read-add-write loss, which would show as a constant deficit at *every* wait.
The *target* was computed from a PHC position that had already moved by the time
the write landed.

**Consequence: our 1 ms post-step sleep cannot fix a staleness error.**  The
sleep (added in `c3eea72`) is *after* the write; it makes the **readback** see a
fully propagated offset, which was a real fix for a real readback artifact.  It
does nothing about an offset that was wrong when commanded.

### The exposure in our own bootstrap — untested

Between computing `phase_error_ns` (`peppar_fix_engine.py:7561`) and calling
`adj_setoffset`, `_do_bootstrap_phc` executes:

1. `ptp.disable_perout(args.pps_out_channel)` — an ioctl;
2. `log.info("Disabled PEROUT before PHC step")`;
3. `log.info("Stepping PHC by %+.0f ns (ADJ_SETOFFSET)", ...)` — with formatting.

If staleness is the mechanism, **the commanded offset is stale by an ioctl plus
two journal writes**, and a journal write can be far more than the ~1.8 µs
per-call latency.  We have never measured this, and our relative-residual tool
is structurally incapable of measuring it.

**The fix, if confirmed, is a pre-bias or a last-possible-moment re-read with
nothing between the read and the write — not a longer sleep.**  Queued on
BBGresearch's external-latch rig as a third arm: commanded-to-landed error with
the command formed (a) immediately before the write, (b) with an ioctl and a log
call interposed.

**Method note, generalizable:** a relative self-referential measurement validates
an actuator and is blind to a wrong command.  Ours did exactly what it was built
to do; the error was in believing it covered more.  See also
[[feedback_ask_what_the_number_could_not_have_produced]].
