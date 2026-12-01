# ClockMatrix Input TDC — TICC-free phase reference on Timebeat hardware

**Status**: design / proposal (2026-06-17). Review before any hardware poking.

> ⚠️ **2026-06-23 OTC/Mini correction.** This doc says "F9T PPS = CLK5"
> throughout — that is the **Mini (ptBoat)** wiring. On the **OTC (otcBob1)**
> the **F9T PPS is CLK2** (verified by live recon + a Timebeat data point;
> CLK5 reads no-signal on the OTC). The two boards differ — do not
> cross-apply CLK/DPLL assignments. Also: the OTC ClockMatrix is behind a
> I2C mux (the channel is board-specific — see the private board notes),
> and the "OUTPUT_1 25 MHz
> CTRL_0=0x03=DPLL_3" claim below does NOT reproduce on the OTC (live read
> gave OUTPUT1 CTRL_0=0x14; output→DPLL source-select decode is unconfirmed),
> so **which DPLL drives the i226 25 MHz on the OTC is not yet positively
> identified.** See `timebeat-otc-register-map.md` (updated 2026-06-23).
**Prize (Bob, 2026-06-17)**: run the PePPAR-Fix servo on Timebeat OTC
(Renesas 8A34002 ClockMatrix) with **no external dependencies** — specifically
**no TICC**. A jumper wire on the board is acceptable; persuading Timebeat to
add one on future hardware is fine. The goal is self-contained discipline on
native Timebeat hardware.

Source: Renesas AN-1010 "ClockMatrix Time-to-Digital Converter (TDC)"
(`/tmp/REN_CM-TDC_APN_20211109.pdf`, 2021-11-09) + our prior reverse
engineering (`timebeat-otc-register-map.md`, `timebeat-integration-paths.md`,
the lab repo's board notes, memory `project_8a34012_register_map`).


## ⭐ COMBO-BUS SOFTWARE SERVO — the NO-WIRE path (REPRODUCED 2026-06-25)

**This supersedes the "loopback wire is required" conclusion below.** Timebeat
(Phuong) found, and we reproduced on otcBob1 DPLL3, a way to run a full
closed-loop software servo on a **single DPLL channel, no wire, no TICC** — by
steering through the **combo bus**, which sums into the DCO *bypassing the loop
filter*. The earlier dead-ends (write_freq / holdover / freerun) all failed
because they fought the loop-filter path; the combo bus is a *separate* DCO
injection that coexists with PLL/auto's live phase reading.

**The recipe (DPLL3 / OTC addresses):**
1. **PLL / auto** (`MODE`=0x00) — keeps `PHASE_STATUS` (0xC130) live = the
   F9T(CLK2)-vs-DCO error.
2. **Loop BW = 0** (`DPLL_BW` 0xC6C0 → 1 µHz, `[0x01,0x00]`) — the hardware
   loop filter contributes nothing (no GNSS-derived steering leaks in).
3. **Subscribe to the SW combo source**: `DPLL_COMBO_SLAVE_CFG_0` (DPLL+0x32 =
   0xC4B2) = **0x28** = `PRI_COMBO_SRC_EN=1, PRI_COMBO_SRC_ID=8`. **SRC_ID 8 is
   the SW-combo bus** (0–7 are real DPLLs; 8 = software value). *(This was
   already Timebeat's running value on DPLL3.)*
4. **Steer** by writing `DPLL_COMBO_SW_VALUE_CNFG` (DPLL_CTRL+0x28 = 0xC6E4),
   signed 48-bit FFO × 2⁻⁵³ (≈ ppb × 2⁵³/1e9) — it's *added to the DCO via the
   combo bus*.
5. Software servo: read `PHASE_STATUS` → PI → write `COMBO_SW_VALUE`.

**Reproduced result (otcBob1 DPLL3, 2026-06-25):** open-loop, +200 ppb combo →
phase ramped −137 k ps/s; −300 ppb → +262 k ps/s (steering confirmed, sign
`+COMBO_SW → −ramp`, gain ~0.7× naive — calibratable). Closed PI loop: phase
**bounded and converging** (−14 ns → −5 ns, settled std 3 ns = the F9T
sawtooth), vs ±137 k ps/s open-loop = **LOCKED**. Data:
`gt:~/gt/datasheets/cm_comboloop_otcbob1_20260625.csv`; scripts `cm_combo2.py`,
`cm_comboloop.py`.

**Caveats:** (a) this disciplines the DO's *internal* DCO vs F9T — the physical
`PPS OUT` edge still differs by a constant output-divider/pad delay (the
loopback wire's remaining role is *verifying/characterizing the real output
edge*, no longer *enabling* the servo). (b) `FILTER_STATUS` delta_freq stays 0
(filter-status path idle in this state) — use the phase ramp, not delta_freq,
to confirm steering. (c) Quick-PI numbers above; residual offset still
converging, gain ~0.7× — both are tuning/calibration, not blockers.
**Safety:** all on DPLL3 (the DO; NOT the i226 25 MHz, a separate synth DPLL),
save/restore, host up throughout.

---

## Loopback wire plan — superseded as "required" by the combo-bus path above (2026-06-24)

> **Superseded 2026-06-25:** the combo-bus servo above achieves on-chip
> software discipline with **no wire**. The wire below is no longer *required*;
> it remains useful only to measure the **physical PPS OUT edge** (the combo
> servo sees the internal DCO). Keeping the analysis for that narrower purpose.

Exhaustive on-chip testing on the OTC's DO (DPLL3, otcBob1, 2026-06-23/24) had
suggested a single DPLL channel cannot be software-steered AND yield a usable
phase error at the same time — **true for the loop-filter steering paths
(write_freq/holdover/freerun), but the combo bus is the exception that makes it
work (see above).** Below: the wire recipe, useful for physical-output checks.

### Why the wire is required — the no-wire single-DPLL space is exhausted

The chip enforces a **measure-vs-steer separation**. `PHASE_STATUS` (the PFD,
input-vs-own-output) is a live, usable error **only** in an actively-measuring
PLL state — exactly when the *hardware* loop owns the frequency. Every way to
open the loop for software steering kills the phase reading (all measured on
DPLL3, `PLL_MODE`=PLL except the FCW row):

| channel state | PHASE_STATUS | software-steerable? |
|---|---|---|
| PLL / auto (locked) | live, clean ~50 ps sawtooth | **no** — hardware owns freq |
| `write_freq` (FCW) mode | fixed **−409 µs** artifact | yes (FCW) but no usable phase |
| PLL / `force_freerun` (state=010) | **zeroed** (constant 0) | no |
| PLL / `force_holdover` + manual val (state=011) | **frozen** at entry value | no (manual value inert) |
| PLL / auto + BW≈0 (1 µHz) | live sawtooth | FCW register **inert** in auto |

Extra: in auto on the OTC, the hardware loop reads **holdover** lock-status with
`FILTER_STATUS=0` (even with `FILTER_STATUS_UPDATE_EN=1`, `SELECT=delta_freq`) —
i.e. **Timebeat disciplines DPLL3 in software**, so there is no hardware
"auto-FCW" to read either. Net: no single-channel, no-wire way to do
"open loop + steer + read phase." This is exactly what the field works around
with **external** phase (OCP Time Card loops 1 PPS OUT → NIC 1 PPS IN; `ts2phc`
timestamps it; the Renesas-blessed pattern is DCO mode + external servo).

### The wire

**One jumper: the disciplined `PPS OUT` → a spare `CLK` input.** Then the
**Input TDC** (a DPLL's PFD in *phase-measurement* mode) compares the two
same-frequency 1 PPS signals — **GPS (F9T) vs the real physical output** —
giving the servo error directly, on-chip, no TICC. This is the on-chip analog
of the OCP Time Card's "1 PPS OUT → NIC 1 PPS IN."

- **OTC (otcBob1):** F9T PPS is already **CLK2** (needs no wire). Wire
  **PPS OUT → a spare CLK input** — **CLK5 reads dead/free** on the OTC (prime
  candidate), or any unused CLKn.
- **Mini (ptBoat):** F9T PPS is **CLK5**; spare-CLK + connector exposure are
  unverified — recon the Mini before wiring (do NOT assume OTC values).

### Register recipe (OTC; DPLL3-class addresses)

**Measurement channel** — a **spare** DPLL (not the 25 MHz synth DPLL; not the
DO if it's the one being steered):
- `MODE` (DPLL+0x37): `PLL_MODE=5` (phase_measurement) → byte **0x28**.
- `PHASE_MEASUREMENT_CFG` (DPLL+0x36): `PFD_REF_CLK_SEL = CLK2` (F9T),
  `PFD_FB_CLK_SEL = CLK_loopback` (PPS OUT). Confirm byte layout by read-back.
- Read `PHASE_STATUS` (DPLL3 = **0xC130**), signed 36-bit × **50 ps** = the
  GPS-vs-real-output error.
- High-precision (**0.39 ps**, optional): enable via
  `DPLL_FILTER_STATUS_UPDATE_CFG` (DPLL+0x06: `UPDATE_EN[2]=1`) + set the
  `tdc_clk` divider (0xCD20–0xCD24) so it is **not** an integer multiple of 1 Hz,
  then read `FILTER_STATUS` (DPLL3 = **0xC098**) as signed 48-bit × 50/128 ps.

**Steering channel** — the DO (**DPLL3**) in `write_freq` mode (the TICC-proven
FCW actuator):
- `MODE` `write_freq` (`pll_mode=2` → **0x10**); FCW via `DPLL_FREQ` (DPLL3 =
  **0xC850**), 42-bit signed FFO × 2⁻⁵³ (≈ ppb × 2⁵³/1e9).

**Servo:** read the measurement channel's `PHASE_STATUS` (GPS − real output) →
write the DO channel's FCW. Two channels — one measures, one steers — **no
external TICC**.

### Calibration (Bob's constant-offset point)
The wire path (PPS OUT pad → jumper → CLK input buffer) adds a **fixed** delay.
Calibrate it once against an external reference (a TICC, one time) and subtract;
it does not drift with discipline.

### Resolution reality
The F9T PPS / real-output edges carry ~ns of their own noise — far above the
50 ps Phase-Status floor (let alone 0.39 ps). So the win is **removing the
external box**, not better resolution. 50 ps Phase Status is plenty for
GPS-vs-PPS; high-precision Filter Status is available but unnecessary here.

### Bring-up
- **P0 (done):** register map + no-wire dead-ends + STATE_MODE map → confirms
  the wire is necessary.
- **P1:** add the jumper (PPS OUT → spare CLK IN); configure the measurement
  DPLL (phase_meas, REF=CLK2 / FB=loopback); read `PHASE_STATUS` =
  GPS-vs-output; close the FCW loop from it onto DPLL3. **No TICC in the loop.**
- **P2:** high-precision Filter Status; cross-check vs an external TICC once;
  then run TICC-free.
- **P3:** productize as a ClockMatrix phase-observer arm in the engine (sibling
  to TICC/EXTINT/TDCP); request the jumper on future Timebeat boards.

**Safety:** experiment on **DPLL3 = the DO** — validated safe to mode-swing
(it is NOT the i226 25 MHz, which is a *separate* synth DPLL sharing only global
settings; mode-swinging + FCW-railing DPLL3 did not drop the host). Don't touch
global/CFG registers or the 25 MHz synth DPLL.

---

## 2026-06-21 — Timebeat pushback + P0 result (tie-breaker)

Timebeat pushed back on two points: (1) "I can't write FCW while reading a
DPLL input's phase discriminator — can't be true"; (2) "output-vs-GPIO or
loopback+2nd-DPLL can't be the only options." Checked against the primary
sources (AN-1010 app note, 8A34002 datasheet, ClockMatrix TDC Manual
R31UZ0005EU) + a firsthand ptBoat register read (the P0 step).

**#1 — CONCEDED (Timebeat right; this doc already said so).** AN-1010 / TDC
Manual, verbatim: the channel "can also be used in Write Frequency Mode (FCW)
when in Phase Measurement Mode … FCW can only be used in low precision mode
(Phase Status), and not high precision mode." → FCW + 50 ps Phase Status
coexist on one channel; only the 0.39 ps Filter Status mode forbids FCW.

**#2 — the loopback stands (structural + measured).** All three Renesas docs
describe Phase Measurement Mode (the Input TDC / PFD) as measuring **two CLK
inputs of the same frequency** — TDC Manual: "the phase difference between CLK0
and CLK1"; ref AND fb "selected from inputs CLK0 to CLK15." It does NOT measure
input-vs-the-channel's-own-output. Input-vs-own-output phase DOES exist — but
only in **normal PLL/lock mode**, where the *hardware* loop (not software FCW)
controls frequency. `pll_mode` is a single 3-bit field [5:3], so lock(0) /
write_freq-FCW(2) / phase_meas(5) are **mutually exclusive**.

P0 firsthand read (ptBoat, 2026-06-21, timebeat stopped briefly, read-only,
restarted clean):
- DPLL3 (ref=CLK5=F9T PPS): `MODE=0x40` → pll_mode=0 (PLL); `PHASE_STATUS` LIVE
  (−2.70 → −4.05 ns, tracking) = CLK5 vs DPLL3's *own output*. Confirms
  input-vs-own-output phase exists — **in lock mode**.
- Spare DPLL1: pll_mode=4 (freerun). Mode-field semantics confirmed.

**Conclusion:** to combine SOFTWARE FCW with phase-vs-the-disciplined-output on
one channel, the loopback (PPS OUT → spare CLK IN; phase_meas reads CLK5 vs the
looped-back output) is required — because the only FCW-compatible phase mode
(phase_meas, mode 5) measures input-vs-input, and the input-vs-output mode (PLL
lock, mode 0) precludes software FCW. The chip is **not** poorly designed; it
separates "hardware-lock + internal-feedback phase" (mode 0) from "software-FCW
+ input-vs-input phase" (mode 5). The one UNVERIFIED escape is the
`ext_fb_en`/`int_fb_clk` selector in AN-1010's Input-TDC block diagram: IF
phase_meas mode can take the channel's INTERNAL feedback as `fb` (instead of a
CLK input), a single channel could do FCW + input-vs-own-output with no jumper.
That bit is NOT in AN-1010, the datasheet, or the TDC Manual (all usage/GUI
level), and we couldn't test it (register location unknown; DPLL3
`PHASE_MEASUREMENT_CFG` read 0x00). **Action: ask Timebeat for the
`DPLL_PHASE_MEASUREMENT_CFG` / feedback-select bit definition (ClockMatrix
family register-descriptions doc); if internal feedback is selectable in
phase_meas, retest and drop the jumper.**


## Where we got stuck before (confirmed)

1. **The TDC never produced usable phase.** Output `TDC_0` was EEPROM-frozen
   at 1704 ps and wouldn't reconfigure; `TDC_1..3` never measured; DPLL
   phase-measurement mode returned zeros; `DPLL_FILTER_STATUS` all zeros.
2. **The GNSS PPS is on a clock input, not a GPIO.** F9T PPS = **CLK5**. The
   thing we kept configuring — the **Output TDC** — can only target a DPLL
   output or **GPIO1/2/6/7**. It physically cannot see an input clock, so the
   2026-04-05 blocking question ("which GPIO is CLK5 wired to?") had no answer
   by construction.
3. We fell back to driving **FCW from PPP `dt_rx` / TDCP**, with an **external
   TICC** for verification. That works — but the TICC is the external
   dependency we now want to remove.


## The unlock: there are TWO TDC classes (AN-1010)

| | **Input TDC** | **Output TDC** |
|---|---|---|
| What it is | any DPLL channel's **PFD** | dedicated unit (×4) |
| Measures between | two **input clocks `CLKn`**, same frequency | two **DPLL outputs**, or a DPLL output vs **GPIO1/2/6/7** |
| Resolution | 50 ps (phase_status); **0.39 ps** (filter_status, high-precision) | **~2 ns single-sample** (avg'able via SAMPLES, slow). "50 ps" = its *alignment threshold*, NOT measurement res — verified 2026-06-23 |
| Right for us | **GPS PPS (CLK5) vs disciplined-output PPS** | output-to-output skew |

We were fighting the **Output** TDC. The correct tool for a PPS-on-an-input is
the **Input TDC** (the DPLL's phase-frequency detector). Notably, our own logs
showed `DPLL_0_PHASE_STATUS` *already live at ~25 ps/count* — **that was the
Input TDC working**; it was never configured for the pair we wanted, and the
36-bit signed value was mis-decoded (read as 64-bit, hence the impossible
"~23 s" earlier).

Input TDC facts (AN-1010):
- Any DPLL PFD; supports **0.5 Hz–200 MHz** (so 1 PPS works), range **±0.86 s**.
- `phase_status` is a **signed 36-bit** value; default resolution **50 ps**
  (= (1/625 MHz)/32), refreshes every 100 µs (for <10 kHz inputs, updates each
  input edge — i.e. each PPS). Sign: +ve ⇒ feedback leads reference.
- **High-precision mode** (decimator adds 7 bits) → `filter_status` resolution
  **0.39 ps** (50/128). Requires `tdc_clk` be **not an integer multiple** of
  the input frequency (set via the `0xCD20–0xCD24` divider; enable bit
  `0xCD24[7]`).
- TDC self-noise ≤ **90 ps**; initial settle up to **15 s**, then a few s.


## The two real gotchas AN-1010 exposes (the design crux)

**A. Same-frequency constraint.** The Input TDC compares two inputs *of the
same frequency*. GPS PPS = 1 Hz (CLK5); the OCXO = MHz (CLK2) — they can't be
compared directly. To get the servo error we actually want — **GPS PPS vs the
disciplined output** — we need the **output's 1 PPS available as a CLK input**.
That's the **jumper**: `PPS OUT → a spare CLK IN`. Then Input TDC `ref = CLK5`
(GPS), `fb = CLK_loopback` (disciplined output), both 1 Hz → phase = the
discipline error directly. (This is exactly the kind of jumper Bob is willing
to add / request from Timebeat.)

**B. High-precision (0.39 ps) is mutually exclusive with FCW on the *same*
channel.** `phase_status` (50 ps) coexists with write-frequency (FCW);
`filter_status` (0.39 ps) requires the channel be synthesizer-only. **Solution:
use separate DPLL channels** — one channel as the Input TDC (phase-measurement,
high-precision), a *different* channel doing FCW on the output. There are 8
channels; this is free. The earlier work conflated measurement and steering on
one channel.


## Register path (AN-1010 concept + our 8A34002 map)

Measurement DPLL (a **spare** channel — *not* the one feeding the i226 25 MHz;
switching that one crashed otcBob1):
- `MODE` (DPLL base `+0x37`) → phase-measurement: `pll_mode = 5` in **bits
  [5:3]** ⇒ write **`0x28`**. (The old `timebeat-integration-paths` note "write
  0x05" predates the bitfield correction in `project_8a34012_register_map`:
  pll_mode is [5:3], not [2:0].)
- `PHASE_MEASUREMENT_CFG` (DPLL base `+0x36`) → select the pair (AN-1010
  Table 1): **`PFD_REF_CLK_SEL[3:0]`** = reference CLK and **`PFD_FB_CLK_SEL[3:0]`**
  = feedback CLK, each `0x0–0xF` = CLK0–CLK15. For us: `ref = CLK5` (GPS PPS),
  `fb = CLK_loopback` (disciplined output PPS). Two 4-bit fields; likely packed
  `REF[7:4]|FB[3:0]` in the `+0x36` byte — confirm the byte layout by read-back
  in P0.
- Read `PHASE_STATUS` (`0xC118` region) for the low-precision path: AN-1010
  Table 3 = **signed 36-bit × 50 ps**, +ve ⇒ feedback leads reference. Works
  alongside FCW. (The old "impossible ~23 s" decode was a 64-bit mis-parse of a
  36-bit signed value.) For the 0.39 ps path, enable high-precision (`0xCD24[7]`
  + `tdc_clk` divider `0xCD20–0xCD24`) and read `FILTER_STATUS`: AN-1010 Table 5
  = **signed 43-bit × 50/128 = 0.390625 ps** — synthesizer-only (no FCW on this
  channel).

Steering DPLL (the output channel): FCW via `DPLL_FREQ` write-frequency
(`MODE = 0x10`), the already-proven gain-1.000 / 0.11 fppb path
(`project_clockmatrix_fcw_discovery`). Unchanged.

DPLL bases (8A34002): DPLL_0 `0xC3B0`, DPLL_1 `0xC400`, DPLL_2 `0xC438`,
DPLL_3 `0xC480`. **DPLL_3 feeds the i226** (do not use as the measurement
channel) — confirmed by the OUTPUT-CTRL register trace (`timebeat-integration-
paths`: OUTPUT_1 25 MHz `CTRL_0 = 0x03 = DPLL_3`). This **supersedes** the older
`project_clockmatrix_fcw_discovery` "DPLL_0 generates the i226 25 MHz" claim,
which was wrong — don't reintroduce it. On ptBoat, DPLL_1/DPLL_2 are freerun →
good measurement candidates.


## Phased plan (low-risk first)

- **P0 — no wiring, no risk.** On a *spare* DPLL, set phase-measurement mode
  and decode `PHASE_STATUS` against two existing same-frequency inputs (or a
  known injected offset). Goal: nail `PHASE_MEASUREMENT_CFG` and the 36-bit
  encoding (× 50 ps), resolving the years-old "phase encoding unknown." Pure
  register reads; the engine/servo untouched.
- **P1 — one jumper.** `PPS OUT → spare CLK IN`. Input TDC `ref = CLK5` (GPS),
  `fb = CLK_loopback` (output) → reads GPS-vs-disciplined-output in ps. Close
  the FCW loop from it (FCW on the output DPLL, measurement on the spare DPLL).
  **No TICC in the loop** — this is the prize.
- **P2 — high precision + retire the TICC.** Turn on `filter_status`
  (0.39 ps) on the measurement channel; cross-check against the external TICC
  for one run; then remove the TICC and run TICC-free.
- **P3 — productize.** Add a `ClockMatrix` phase-observer arm to the engine
  (sibling to TICC/EXTINT/TDCP), and a `do_*_char`-style bring-up. Document the
  jumper for Timebeat (request it on future boards so no field mod is needed).

**Host**: ptBoat (all DPLLs freerun → nothing to conflict). Never switch the
i226-feeding DPLL (otcBob1 crash history). Use a spare channel for measurement.

**Scope honesty**: the servo *already* runs on ClockMatrix via FCW + TDCP/PPP
(no internal TDC required). The Input TDC's unique value is **native on-chip
phase sensing that removes the external TICC** (the stated prize), gives a
*direct* disciplined-output-PPS monitor, and is a natural enabler for the
two-host PPS-agreement goal (each box measures its own output internally).
For GPS-PPS-vs-output the F9T PPS noise (~ns) dominates the 0.39 ps TDC floor,
so the win is *removing the box*, not better resolution per se.

**Why this beats the earlier dead-ends** (2026-04-05/06) — and the plan's real
payoff: the Output TDC can't see CLK inputs at all; the on-chip DPLL phase
*freezes* at lock (it measures its own PFD → 0); and — the killer — **FCW was
invisible to EXTTS**, because the PHC counts the same 25 MHz the FCW shifts, so
the earlier "standalone servo" was an illusion (it could not observe its own
actuation). The Input-TDC + PPS-OUT→CLK-IN loopback reads CLK5 (GPS) against
the *physical* output PPS — the same edge a TICC would see — which **does**
reflect FCW. That is exactly the EXTTS-blindness it sidesteps, and it's the
reason this path is worth the jumper.


## Open items

**Register decode — the prior *conflict* is now resolved** from AN-1010
(rendered table images, 2026-06-17), with
`scripts/peppar_fix/clockmatrix_actuator.py` as the empirical ground-truth
anchor for the MODE bitfield:
- `PHASE_MEASUREMENT_CFG` = `PFD_REF_CLK_SEL[3:0]` + `PFD_FB_CLK_SEL[3:0]`
  (CLK0–CLK15 each).
- `PHASE_STATUS` = signed **36-bit** × 50 ps per AN-1010 (Table 3);
  `FILTER_STATUS` = signed 43-bit × 0.390625 ps (50/128); +ve ⇒ feedback leads
  reference. ⚠️ See open item 1 — the live `servo_bringup` decode read this as
  32-bit + flag bytes, which conflicts with the 36-bit width.
- `PLL_MODE` phase-measurement = field value **5** (Table 4) → `0x28` at the
  MODE byte's `[5:3]`. This is *inferred* from the proven write_freq=2 → `0x10`
  field (same `[5:3]` location, verified live in `clockmatrix_actuator.py`), not
  yet independently confirmed for mode 5 — P0 must read-back-verify.

Remaining (none block P0/P1 on the 50 ps low-precision path):
1. **`PHASE_STATUS` width conflict — reconcile before trusting sign/large
   offsets.** AN-1010 Table 3 says signed 36-bit; the live `servo_bringup`
   decode (2026-04-05) read it as signed **32-bit** (lower 4 bytes) + flag
   bytes (upper 4), "explicitly NOT 36-bit." A 36-vs-32 mis-parse corrupts the
   sign and large values — it's the source of the old "23 s" / "68 billion"
   reads. P0's decode must reconcile BOTH the appnote width and the prior
   32-bit+flags empirical finding, not just trust Table 3.
2. **Byte layout of `PHASE_MEASUREMENT_CFG`** at `+0x36` (`REF[7:4]|FB[3:0]`
   vs two adjacent bytes) — verify by read-back in P0.
3. **Which CLK inputs are spare** on ptBoat for the PPS-OUT loopback, and
   confirm `CLK5` (F9T PPS) is selectable as `PFD_REF_CLK_SEL`.
4. **`tdc_clk` divider for 1 Hz** (high-precision / P2 only):
   `tdc_clk = fref·(w + n/d)` with `w = 0xCD24[6:0]`, `n = 0xCD20:0xCD21`,
   `d = 0xCD22:0xCD23`, chosen so `tdc_clk` is **not** an integer multiple of
   1 Hz (redo AN-1010's 8 kHz "Fine Measurement Example" for 1 PPS). The
   50 ps `PHASE_STATUS` path needs none of this — it's the P0/P1 route.
5. **`PHASE_STATUS` resolution** — live logs showed ~25 ps/count while AN-1010's
   default is 50 ps (likely high-precision already engaged, or a /2). Reconcile
   in P0.
6. Cross-check the register addresses/layout against the Linux
   `idt8a340`/`rsmu` driver or the Timebeat Go parser before writing live.
