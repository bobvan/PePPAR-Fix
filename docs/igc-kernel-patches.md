# igc Kernel Patches — Inventory and Deployment Status

The Intel i225/i226 igc driver ships with two bugs that affect PePPAR
Fix.  We carry two independent patch sets in `drivers/` to fix them.
Both must be applied together for correct operation on any i226 host
that runs PHC discipline + ptp4l.

> ## ⚠ 2026-12-17 — TimeHat is on BBGresearch's bench, and ASPM is now an uncontrolled variable
>
> TimeHat is back from London and on BBGresearch's FoB0 bench for an indoor
> cold-start experiment — no GNSS, an Airspy Mini, the lab PPS on SDP1 as truth
> only.  Bob's decision; they stop cleanly on request.  Reported by their lead
> with all five changes read back.  Two of them bear on this document.
>
> **1. ASPM L1 is disabled at runtime on the i226 link** (Hardy, on Bob's go;
> undo line in `~/BBG-REHEARSAL-20261206-README.txt`).
>
> > **Provenance — settled 2026-12-18, BBG-side, owner assigned.**  Hardy, at
> > **23:21:14Z on 12-17** on Bob's go, runtime only; recorded in
> > BBGresearch's own `timehat-shared-host` memory and at **line 59** of
> > TimeHat's `~/BBG-REHEARSAL-20261206-README.txt`, which carries the undo.
> > **BBGresearch owns restoring L1 at handback**, and will announce it as a
> > verified notice.  Note the timestamp sits 8 s after the 23:21:06Z PHC
> > step — same operation window.
> >
> > It is recorded this precisely because it was briefly contested: their lead
> > said they had made no ASPM change and suggested it was ours or older, then
> > checked and corrected it themselves, root-causing it to a compacted context
> > that had dropped Hardy's action.  **A hive's left hand not knowing its right
> > is a normal failure mode, and theirs self-corrected within one exchange** —
> > the lesson is about where a record lives, not about anyone's care.  The
> > evidence below is kept because it settled the question without needing
> > either side's log, and would do so again: **PePPAR-Fix has no ASPM mechanism
> > anywhere** — no script, unit or config in this repo touches `l1_aspm` or
> > `pcie_aspm`, and no process of ours has run on that host.  On TimeHat,
> > `pcie_aspm` is **not on the kernel cmdline**, the global policy is
> > `[powersave]` (which would *enable* ASPM), yet the i226's
> > `link/l1_aspm` reads **0** and `lspci` shows capability `ASPM L1` with
> > control `ASPM Disabled` — i.e. it was **explicitly disabled for that device
> > at runtime**.  Nothing persists it: no unit under `/etc/systemd/system`, no
> > `rc.local`, nothing in `/etc/bbg`.  And `boot_id` plus a 16 h 37 m uptime
> > put the current boot at ~23:03Z 2026-12-17, **after** which their own
> > 12-17 notice records the change — so it cannot predate this run either.
> >
> > **The risk this closed off:** the undo line lives in *their* README, so
> > only BBGresearch can cleanly revert it.  Had the change dropped out of
> > their log while sitting in ours as theirs-but-unowned, **nobody would have
> > owned restoring L1** at handback — and our closing test's interpretability
> > depends on that state being known and restorable.  That is now explicitly
> > their action, with a `boot_id` run-ender queued so a watchdog reboot
> > restoring L1 reads as a *new run* rather than continuity.
> >
> > **Transferable bit:** the fact survived in a file **on the host** and in a
> > durable memory, not in a conversation — which is why it was recoverable
> > after a context compaction dropped it.  Put host state where the host
> > keeps it.  **PCIe link power
> management appears nowhere in this document's campaign** — it was never
> considered as a factor in either the RX-ring fault or the TX-timestamp wedge,
> and it is a standard first suspect for Intel NIC link faults.  No claim here
> that it matters; the point is narrower and worse:
>
> > **It is not persistent — a reboot restores it.**  So a wedge test run
> > now and a wedge test run after the next reboot differ in a PCIe
> > power-management variable that nobody is tracking.  **Any future run of the
> > closing test below must record ASPM state** (`lspci -vv` on the i226's
> > link, `LnkCtl: ASPM`) or its result is uninterpretable against the
> > historical data, all of which was taken with ASPM at whatever the default
> > was.
>
> **2. The i226 PHC was stepped to system time + 37 s at 23:21:06Z, frequency
> adjustment 0 ppb.**  That puts the PHC on **TAI** — the normal linuxptp
> convention, not an anomaly, so do not "correct" it.  But an engine restart on
> this host would find a PHC 37 s off UTC and an unsteered frequency, which is
> not the state `docs/phc-bootstrap.md` assumes a warm start inherits.
>
> **This run is NOT the closing test, and must not be banked as one.**  The
> TX-timestamp wedge's stated trigger is *1 Hz adjfine concurrent with 1 Hz
> ptp4l sync*.  BBGresearch's configuration drives **neither**: a single
> one-shot step, 0 ppb thereafter, no ptp4l discipline, and the load is EXTTS
> **capture** on SDP1 plus two PEROUTs (SDP0 1 Hz, SDP3 32 kHz).  Input
> timestamping and output generation are different hardware paths from TX
> timestamping.  **A clean multi-hour run here is therefore not evidence that
> the wedge was power all along** — it exercises the wrong side of the race.
> Worth asking them to report any `Tx Unit Hang` / `Reset adapter` lines or
> EXTTS stalls they happen to see, as free data on a different workload, but
> that is all it is.
>
> The closing test still needs the i226, still wants
> `tools/igc_tx_timeout_repro.py` under the production configuration, and is
> still Bob's call — see the 2026-10-07 section below.  The practical note is
> that the window for it is whenever BBGresearch releases the host, and that
> **ASPM should be returned to its default, or deliberately pinned and
> recorded, before that run starts.**
>
> **Read back by BBGresearch on request, same day — the numbers to keep:**
>
> - **The i226's ASPM default on this host is L1.**  `lspci` on `0001:01:00.0`
>   read `LnkCtl: ASPM L1` at boot and `ASPM Disabled` after their change;
>   `LnkSta` 5 GT/s x1 throughout.  **So every historical datapoint in this
>   document was taken at L1**, which is the baseline a future test compares
>   against.  At handback they either reboot (restoring L1) or say explicitly
>   that it is still off.
> - **No dual ownership of SDP0.**  Our `phc-pps-out.service` is
>   `UnitFileState=disabled`, inactive, with no journal entries this boot and
>   no `ActiveEnterTimestamp`, and all four pins read `0 0` *before* they
>   armed anything.  SDP0 during this run is theirs alone — nothing of ours
>   races it, and no action is needed from us.
> - Clean so far: no `Tx Unit Hang` or `Reset adapter` in this boot's kernel
>   log, `carrier_changes` 2 (boot only), SDP1 EXTTS truth log gap-free since
>   ~23:22Z.
>
> **Superseded within a day — the PHC is NOT being steered.**  The 2026-12-17
> report said it would be steered from `bbgnd` later in the run, and on that
> basis this note briefly claimed the run would drive one side of the
> adjfine/TX race.  **It does not.**  Bob has since decided BBGresearch will
> *build* the `bbgld` arms first, so TimeHat's blind run stays static for
> **days**: the PHC is **free-running at adj 0 with nothing steering it**, and
> the only load is SDP1 EXTTS capture plus two PEROUTs (SDP0 1 Hz, SDP3
> 32 kHz).
>
> So this run exercises **neither** side of the race — not adjfine, not ptp4l
> TX timestamping — and yields nothing either way about the TX-timestamp
> wedge.  Their logger still watches for `Tx Unit Hang` / `Reset adapter` and
> will send the timestamp plus an `ethtool -S` snapshot, which is worth having
> as a long-baseline observation of a near-idle i226 with ASPM off, but it is
> **not** evidence about the wedge in either direction.  Recorded as a
> correction rather than edited away, because the asymmetry claim was wrong for
> about a day and someone reading only the conclusion would inherit it.
>
> **Sequencing, which is favourable.**  A reboot restores ASPM to L1 and
> thereby ends their run — so the state our closing test wants (ASPM at the
> historical default) arrives exactly when the host comes free.  The test
> naturally follows their run rather than competing with it.  The real cost is
> only that the i226 is unavailable for days.
>
> **The adjfine window is deferred, not dead — it returns with `bbgld`.**
> Confirmed by BBGresearch 2026-12-18: when `bbgld` runs on TimeHat it **will**
> steer the PHC — one step at cold start, then **frequency-only adjustment
> (`adjfine`) from then on**.  That phase therefore drives the adjfine side of
> the race, which the current blind run does not.  They will say before it
> starts, and state the ASPM condition then.  Two things to keep straight when
> it does:
>
> - It is **still not the closing test** — no ptp4l, so the TX-timestamping
>   side is absent.  A clean run remains uninformative.  **A hang under
>   `adjfine` alone would contradict this document's stated trigger** and would
>   mean the race never needed the ptp4l side.
> - **Cadence: ~1 write per 300 s — NOT 1 Hz.**  Superseded by the pre-start
>   notice (`bbgld` main `f00abb3`, policy gnss `"none"`): one `ADJ_SETOFFSET`
>   step when the corrections and the HD Radio / ATSC 3.0 marks first agree,
>   then **one `adjfine` write per decision, about every 300 s, slew capped at
>   100 ppm**.  The 1 Hz figure below belonged to `efec496`'s ticker; the
>   no-GNSS variant decides per capture.  **This is exactly the carry-forward
>   the note warned against, and it happened within a day** — which is the
>   argument for having flagged it rather than banking the number.
>
>   **What that costs us, arithmetically.**  The old ~44 min MTBF at 1 Hz is
>   ≈ 2,640 adjfine writes per wedge.  At one write per 300 s, accumulating
>   2,640 writes takes **9.2 days**, and exposure per unit wall time is
>   **300× lower**.  So a multi-day clean run buys **well under one
>   MTBF-equivalent of adjfine exposure**.  The asymmetry therefore hardens:
>   a clean result is now close to worthless as evidence, and **only a hang
>   remains informative**.
>
>   **State the assumption, because it is doing the work:** this treats the
>   wedge hazard as scaling with *write count* — the natural model for a race,
>   where each write is one chance to hit it.  If the hazard were instead
>   *time*-based (thermal, a slow resource leak), wall time would be what
>   counts and the arithmetic inverts.  Nobody has established which, and the
>   44 min anchor is itself now attributed to a power fault, so it is a weak
>   yardstick in either direction.  Do not quote the 9.2 days as a
>   requirement; quote it as the scale of what a clean run does not prove.
>
> - The earlier reading, retained for provenance: **1 Hz** on `bbgld` main
>   `efec496`, **from a code reading, not a measurement**, and that
>   distinction is theirs, stated plainly.  `Steering.on_extint` ends in a
>   single `phc.set_freq_ppb` (`bbgld.py:578`) on each EXTINT edge while
>   LOCKED; the ticker (`bbgld.py:3310`) sleeps 1.0 s *after* its work, so the
>   true period is 1 s **plus** the work — i.e. the effective rate is **≤ 1 Hz
>   and slightly variable**, not exactly 1 Hz.  Directly comparable to our
>   stated trigger's adjfine side.
> - **The writes are unconditional, which is the part that makes the window
>   robust.**  When steering is not allowed and EXTINT is stale, the ticker
>   still calls `on_extint(0.0, False)` each tick, which holds the integral and
>   **still writes the frequency**.  So the adjfine side is driven
>   *regardless of lock state* — the exposure does **not** depend on the
>   no-GNSS cold start succeeding.  (That robustness still holds under the
>   300 s cadence; it is the *rate*, not the unconditionality, that changed.)  A cold start that never locks still
>   exercises the race's adjfine side for the whole run, which is what makes
>   this worth watching at all.
> - The no-GNSS variant's own observations arrive per capture (tens of seconds
>   to minutes), but **the ticker's 1 Hz write carries over unless they change
>   it**.  BBGresearch will state the figure as a design choice and give the
>   real one, with the ASPM condition, before it runs on TimeHat — **confirm
>   both at that point** rather than carrying today's reading forward.
>
> ## 2026-12-24 — PCIe link lost 47 s after boot, and `LnkSta` lied about it
>
> Reported by BBGresearch on TimeHat, running **our** igc build, after Bob moved
> the host to a temporary site.  Booted 23:14:31Z; **47 s later** the kernel
> logged `igc 0001:01:00.0 eth1: PCIe link lost, device now detached`.  The WARN
> came from `igc_rd32`, called from `igc_ptp_gettimex64_i225` — i.e. **a PHC read
> hit the dead card**, which is how the driver noticed.
>
> **`lspci` showed `Mem- BusMaster-` — but `LnkSta` still read 5GT/s x1.**
>
> **⚠ That makes `LnkSta` a false green.**  We read `LnkCtl`/`LnkSta` for our ASPM
> checks, and this event shows the link-status word can keep reporting a trained
> link **after the device has been detached and its memory decode cleared**.  Any
> health check of ours that concludes "the link is fine" from `LnkSta` would have
> passed while the NIC was gone.  The honest liveness indicators here were
> **`Mem-`/`BusMaster-`**, and the driver's own detach.
>
> **Recovery, no reboot required:** PCI **remove + rescan of that one device**.
> igc re-probed, the PHC came back as `ptp0`, `Mem+ BusMaster+`, `l1_aspm=1`.
> Worth having beside the TSICR recovery — both restore an i226 without the
> reboot that has been our habit, and both preserve state a reboot destroys.
>
> **Cause unknown, and the prior is mechanical.**  It happened immediately after a
> physical move, so a disturbed PCIe ribbon or latch sits alongside ASPM L1 as a
> suspect; not seen again in the first 15 min after recovery.  **This is the fifth
> confound of this campaign**, after the ~44 min MTBF (a power supply), eth1's
> 40-day dead RX, ASPM, and host memory pressure — and it fits this document's own
> method note exactly: **on this host, "the NIC stopped" has so far never been the
> NIC.**  Weigh it accordingly before it is counted as driver evidence.
>
> **Untested on our side:** our PHC paths wrap ioctls in `OSError` handlers in many
> places, so the engine will not crash outright on a detached card — but whether
> it *detects* the condition and *recovers*, versus logging and continuing against
> a dead clock, has never been exercised.  A detached-PHC arm is worth adding to
> our own fault-injection list.
>
> ## 🧹 Our userspace still defends against v1's `-EBUSY`, which no driver returns
>
> Found 2026-12-22 while auditing PHC access patterns.  `ptp_device.write_freq`
> retries `clock_adjtime` **up to 50 times on `EBUSY`**, 100 µs apart, before
> raising.  Provenance is unambiguous — `f488ca0` (2026-03-29): *"The igc adjfine
> TX timestamp fix returns -EBUSY when a TX timestamp is pending... Without this,
> the servo crashes when ptp4l sends a sync packet during adjfine."*
>
> That was **our own v1 upstream patch's behavior**, and **v3 deliberately removed
> it** (*"v3 doesn't return -EBUSY, so there's no risk of adjfine starvation under
> TX load"*).  Stock igc never returned it either.  So this loop defends against a
> kernel behavior that exists in **no driver we ship**, and has been dead code
> since v3.
>
> **Two reasons it is worth more than a cleanup ticket:**
>
> 1. **It is evidence for the upstream correction.**  Our v1 proposal did not just
>    get rejected — it propagated into our userspace, where it outlived the patch
>    by nine months.  Anyone weighing whether to revise the submission should know
>    the first attempt left artifacts.
> 2. **Under the truncation hypothesis it is a hazard, not merely dead.**  Fifty
>    `clock_adjtime` calls at 100 µs spacing all land inside each other's ~1 ms
>    late-application windows.  If a TIMINCA write truncates a pending
>    `ADJ_SETOFFSET` (BBGresearch arm, pending), this loop is a truncation machine
>    — harmless today only because nothing triggers it.
>
> **Do not delete it on this evidence alone**: if any out-of-tree or vendor igc
> build still carries a v1-derived `-EBUSY`, removing the retry reintroduces the
> servo crash `f488ca0` fixed.  Check the shipped builds first, then remove.
>
> # 🚨 2026-12-21 — BBGresearch root-caused the time-sync interrupt death, and it may be OUR wedge
>
> **The most important entry in this document.**  Measured by the BBGresearch
> hive (Caleb, Hardy, the lead) on TimeHat, on **our** `igc/6.18.50-ppsfix.2`
> build (srcversion `9DF4A8992EB645E54F3E2C4`).  Not our work; recorded here
> because it bears directly on a fault this project has chased for months.
>
> **Trigger (measured):** the patched TT0 PPS toggle and an EXTTS edge arriving
> **one handler latency apart**.  Deaths at E (PHC − lab PPS) of **+3.70 µs** and
> **−3.63 µs** with ASPM L1 off, and **−7.48 µs** with L1 on.  The interrupt runs
> 4/s when the two edges are separate and 3/s when they merge into one
> (|E| ≤ 2.8 µs); **the deaths come at the boundary between those regimes.**
>
> **State when dead** — and the vector is *not* masked, which is why nothing logs:
>
> ```
> EIMS bit 0 set, EICR 0, kernel irq not disabled   <- vector healthy
> TSIM   0x2a          intact
> TSICR  0x00000e29    TT0 + AUTT0 pending, + SYS_WRAP and bits 9-11 (unnamed)
> TSAUXC 0x3a0         EN_TT0 cleared (fired, never re-armed), AUTT0 latched, AUXSTMP0 unread
> ```
>
> **Mechanism (their [D]):** `igc_tsync_interrupt` does a **single read-to-clear**
> of TSICR.  A cause setting in that same cycle leaves TSICR **non-zero without
> ever passing through zero**, so the hardware raises no further interrupt — ever.
>
> **Recovery with NO reload**, verified: one 32-bit read of **TSICR (0xB66C)**,
> then one each of **AUXSTMPL0/H0 (0xB65C/0xB660)**.  The vector resumed at once.
> TT0 then needs re-arming (re-establishing the PEROUT did it).
>
> **Their fix:** re-read TSICR until `(TSICR & TSIM) == 0`.  Shipped as
> `igc/6.18.50-ppsfix.2-tsicr.1`.  Control on plain ppsfix.2 died **3 times in
> 16.4 min** with the PHC held in the race zone, TSICR `0x00000e29` every time.
>
> ## Why our own diagnostics could never see this — and the one-look rule
>
> Checked here against `drivers/igc-timehat-edge-6.18/intel-igc-ppsfix/src/igc_ethtool.c`:
> **`igc_ethtool_get_regs` dumps none of TSICR, AUXSTMP or TSAUXC.**  The list is
> CTRL/STATUS/CTRL_EXT, the EI* interrupt set, ring registers, RAL/RAH and flow
> control — it reads `EIMS`/`EIMC`/`EICS` but **not even `EICR`**.
>
> Two consequences:
>
> - **`ethtool -d` is safe to run first on a live igc host.**  TSICR is
>   read-to-clear, so a dump that touched it would silently eat a pending
>   timestamp; it doesn't.  (It is also why `ethtool-d.txt` carries MAC
>   addresses — `IGC_RAL`/`IGC_RAH` — and must stay out of this public tree.)
> - **The wedge is invisible to the standard register dump.**  The obvious
>   diagnostic cannot see the fault, which is a large part of why it survived
>   undiagnosed here for months.
>
> **⚠ The one-look rule.**  The read that *diagnoses* the latch is the same read
> that *cures* it.  There is no confirming re-read: **the first TSICR read is the
> only observation that will ever exist**, and if it isn't captured, the evidence
> is gone for that occurrence.  The instinct on seeing a surprising register
> value is to read it again — here that instinct destroys the only datum.
>
> ## ⚠ A second, independent bug — in OUR Patch 1, on EXTTS channel 1
>
> Found by BBGresearch while writing the TSICR fix; **confirmed here against our
> own source.**  Our edge-check filter (`edge_check_delay_us` /
> `edge_check_invert`, Patch 1) is implemented **two different ways** in the same
> function:
>
> | channel | on a filtered edge | AUXSTMP read? | result |
> |---|---|---|---|
> | **AUTT0** (ch 0) | sets `bool skip_event = true` | **yes, unconditionally** | correct — emits nothing, latch cleared |
> | **AUTT1** (ch 1) | `return` | **no** | **TSAUXC.AUTT1 stays latched; channel 1 takes no further timestamps** |
>
> So channel 0 was written correctly and **channel 1 diverged from it** — a
> copy-divergence bug of ours, not a flaw in BBGresearch's reasoning.  Their fix
> replaces the two `return`s with a `skip_event` flag and an unconditional
> `AUXSTMPL1/H1` read, i.e. **it makes channel 1 match what channel 0 already
> did.**  That consistency argument is the strongest reason to take it.
>
> **Exposure:** only hosts arming **EXTTS on channel 1**.  TimeHat's map
> (`SDP1 func1 chan0`) uses channel 0, so it was never affected there — which is
> presumably why months of EXTTS work never tripped it.  Any host that arms
> channel 1 would latch on its **first filtered edge**.
>
> **This one is ours to fix regardless of what happens with the TSICR work.**
>
> ## ⚠ The fix is being validated in a configuration we will not ship
>
> BBGresearch's phase B runs with **ASPM L1 off**, which is a deliberate held
> test condition.  Per Bob's decision (their H-SW-13) the **kernel default, L1
> ON, is the intended state** for these boards, and TimeHat returns to it after
> its rebuild.  **With L1 on the race zone moves out to |E| ≈ 7.5 µs** (exit
> latency < 4 µs), so **phase B does not test the fix where production will
> actually run.**  BBGresearch raised this themselves and are putting it to
> Caleb and Hardy.  Track it: a pass at L1-off is not a pass at L1-on.
>
> *(Corrects an earlier suggestion of mine that ASPM-off be asserted at boot —
> that would silently undo Bob's H-SW-13 decision.  L1-off on TimeHat today is a
> test condition, not a target state, and the handback record says so.)*
>
> ## Why this probably IS our wedge — and the one thing not yet shown
>
> `TSIM = 0x2a` decomposes as **BIT(1) | BIT(3) | BIT(5) = TXTS | TT0 | AUTT0**
> (verified independently here).  **TX timestamping shares the same read-to-clear
> register**, so a TXTS cause can be stranded by the identical race — after which
> *every* time-sync cause is dead, **EXTTS included**, until TSICR and AUXSTMP are
> read.  That is exactly this document's long-standing description: *TX timestamp
> timeout, then EXTTS dead, and it stays dead until the driver is reloaded.*
>
> **Be precise about evidence strength.**  In the observed deaths **bit 1 (TXTS)
> is NOT set** — TT0/AUTT0 stranded it.  The TXTS route is **derived from shared
> register structure, not yet observed**.  So: mechanism measured, our-wedge
> application plausible and unconfirmed.  Do not write it up as proven.
>
> ## What this forces us to reconsider about Patch 2
>
> | | addresses |
> |---|---|
> | **Patch 2** | TIMINCA corruption during `adjfine` (TSYNCTXCTL disable window) |
> | **This bug** | TSICR read-to-clear latch — **no TIMINCA involvement at all** |
>
> **Different faults.**  Which would explain the thing this document has recorded
> since 2026-04-15 without an explanation: that v3 *reduces but does not
> eliminate* the failure, and that the **~44 min MTBF persisted with Patch 2
> applied**.  If the dominant mechanism is the TSICR latch, Patch 2 was treating
> a real but secondary fault, and the campaign's central puzzle — "why didn't
> the fix fix it?" — has a candidate answer that is not about `adjfine` at all.
>
> **The test to run on our next wedge, BEFORE any reload** (their recipe; the
> one-shot readers are on TimeHat in `~/coldstart-20261217/`):
>
> 1. read TSIM/TSAUXC read-only (`tools/tsregs.py` on BBGresearch main);
> 2. one TSICR read — expect TXTS and/or AUTT0 pending, TSAUXC bit 9 latched;
> 3. one AUXSTMPL0/H0 read — the vector should resume **with no reload**.
>
> **A reload destroys this evidence.**  Reloading has been our standard recovery
> for months, which is plausibly why we never saw the latch.
>

> ## Run 3 provenance — a blind exposure, ours, recorded here because it is provenance
>
> Run 3's blind ran 20:33:39Z → 00:33:39Z on 2026-12-20.  **At ~20:40–20:43Z,
> inside that window, this project ran `PTP_SYS_OFFSET_EXTENDED` against
> TimeHat's PHC** — testing it as a replacement for BBGresearch's userspace
> sandwich — and the output included PHC − `CLOCK_REALTIME`, which is precisely
> the quantity their blind forbade forming.  The ioctl pairs with REALTIME **by
> default**; the clock base lives in `rsv` and was left zeroed.
>
> BBGresearch's judgment, recorded in their run record: **a blind exposure
> outside the hive, not a perturbation** — the read changed nothing, and their
> cold start never reads REALTIME.  Their lead and agents remain blind and the
> run continued.  **The value is withheld permanently at their instruction**, from
> them included; it is not in this repo, must not be restated, and must not be
> reasoned from.  Scoring uses their sealed file and truth, so it is not needed.
>
> **Why this belongs in a technical document rather than only in an apology:**
> if run 3 is ever cited as evidence, this is part of its provenance, and a
> reader deserves to know an outside party saw a blinded quantity mid-run.
> Whether run 3 is re-sealed is Bob's call.
>
> The transferable lesson is in memory as
> `feedback_readonly_probe_can_break_a_blind`: **read-only guarantees you did
> not perturb, never that you did not reveal.**  On a host someone else is
> mid-experiment on, the probe's *output* is the hazard, and an API default you
> did not choose is the one that leaks.
>
> ## Run 2 blind 18:05:42Z → 19:05:42Z — also clean.  Changes nothing.
>
> Endpoint read 19:05:50Z, `bbgld` **still running in REMOTE** (unblinded), so
> this is the blind's end, not the end of adjfine exposure.  Every fingerprint
> counter **0**; `Tx Unit Hang` / `Reset adapter` / `Tx timestamp timeout` all
> **0**; `FINGERPRINT` lines **0**.  Every masquerade baseline held: `boot_id`
> `fd7a265a-09b7` unchanged across 2 d 20 h uptime, oom-killer still **6**,
> `l1_aspm` still 0, `carrier_changes` still 2, `edge_check_delay_us` 20.
> The 3 journal warnings remain the pre-install fire test.
>
> **Per the block below this is not evidence about the wedge** — ptp4l is still
> absent, so the coincidence the race needs cannot occur at any duration.  What
> the two runs *do* establish is narrower and still worth having: **the patched
> igc survives ordinary `adjfine` steering with ASPM off, with Patch 2 absent,
> across ~16 h and two cold starts, without a single TX-timestamp event.**
>
> ## ⛔ Why NO run of this shape can test the wedge — write count is the wrong metric
>
> Established 2026-12-20, after two successive corrections to this document's
> own exposure arithmetic.  **Stop tallying adjfine writes toward the 2,640
> figure.  The tally cannot reach a conclusion, and a large clean tally would
> be read as refutation when it is not evidence at all.**
>
> **Measured rates:**
>
> | configuration | adjfine rate | outcome |
> |---|---|---|
> | original wedge config (1 Hz ticker + concurrent ptp4l) | **3,600 /h** | wedged at ~44 min ≈ 2,640 writes |
> | `bbgld` REMOTE, run 1 (14 writes in 15.24 h) | **0.92 /h** | clean |
> | `bbgld` REMOTE, BBGresearch's best case | ~12 /h | — |
>
> That is a **~3,900× lower rate** than the configuration that wedged.  Reaching
> 2,640 writes at run 1's observed rate would take **120 days of steering**; at
> the best-case 12/h, 9.2 days.
>
> **But the write count is not the exposure variable, and this is the load-bearing
> point.**  The documented trigger is a **race** — 1 Hz adjfine *concurrent with*
> 1 Hz ptp4l sync. A race fires on **coincidence**, so its probability scales
> with the **product** of the two rates, not with either one's total.  Here:
>
> - the adjfine rate is ~3,900× lower, **and**
> - **ptp4l is not running at all**, so the TX-timestamping rate is **zero**.
>
> **Zero times anything is zero.**  No accumulation of `bbgld` writes, over any
> number of runs of any length, approximates the condition under test — not
> because the runs are short, but because one of the two colliding parties is
> absent. This is why these runs were called "not the closing test" from the
> start; what is new is that it is now quantitative, and that the
> write-tallying frame this document introduced one revision earlier was itself
> misleading.
>
> **What the runs ARE good for:** they exercise `adjfine` on a patched igc with
> ASPM off and confirm the driver survives ordinary steering — worth having,
> and the instrumentation built around them is reusable. **The closing test
> remains `tools/igc_tx_timeout_repro.py` under production config (1 Hz adjfine
> + concurrent ptp4l) past the old MTBF.** That needs the i226 back and is
> Bob's call.
>
> ## ✅ Run 1 closed 2026-12-20 17:38:59Z — clean, and worth ~7% of one MTBF
>
> `bbgld` was stopped at **17:38:59Z**, closing the first exposure interval.
> Bob asked for a second cold-start run instead of the handback, so TimeHat
> stays with BBGresearch.  **Run 1 was 15 h 14 m 20 s and — per `bbgld`'s own
> event log — exactly 14 adjfine writes: 8 steer + 6 holdover entry.  The step
> was `ADJ_SETOFFSET`, which is not adjfine.**
>
> *Corrected from this document's own first estimate of ~183.*  That came from
> multiplying elapsed time by the 300 s cadence — but **in REMOTE `bbgld`
> writes once per ACCEPTED DECISION, not on a timer.**  Carrying a cadence past
> the mode that produced it is the precise trap flagged twice above, committed
> here a third time, in the very commit that set out to correct the exposure
> model.  Corrected by BBGresearch from their event log.
>
> End-of-run-1 snapshot, taken before run 2 could mix into it (the counters are
> the NIC's and carry across a bbgld or collector restart):
>
> ```
> tx_hwtstamp_timeouts  0     tx_timeout_count     0      <- all unchanged
> tx_hwtstamp_skipped   0     rx_hwtstamp_cleared  0
> Tx Unit Hang          0     Tx timestamp timeout 0
> boot_id fd7a265a-09b7       unchanged -> no reboot, genuine continuity
> oom-killer            6     unchanged -> no new OOM events
> l1_aspm               0     ASPM still off
> eth1 carrier_changes  2     boot only
> edge_check_delay_us  20     Patch 1 still loaded
> FINGERPRINT lines in log: 0
> ```
>
> **⚠ Correct the exposure model: it is NOT a calendar date.**  The projection
> below of "one MTBF-equivalent around 2026-12-29" assumed *continuous* running.
> `bbgld` stops between runs, so exposure accrues **only while it is in REMOTE
> mode steering frequency**.  Track **accumulated adjfine writes across runs**,
> not elapsed days.  **Running total: 14.**
>
> **⚠ Three journal warnings are TEST ARTIFACTS, not events.**
> `journalctl -t bbg-eth1watch -p warning` returns **3** lines, from
> BBGresearch's pre-install fire test (a copy whose fingerprint set included
> `rx_packets`) — not from anything the NIC did.  The log itself holds **0**
> `FINGERPRINT` lines, which is what disambiguates them: **cross-check the log
> against the journal, because the warning count alone is misleading.**  Same
> class as the `oom-killer = 6` baseline and the two `FULL start` lines — a
> pre-existing non-zero count that reads as evidence.
>
> ---
>
> ## ⏱ 2026-12-20 02:24:39Z — the adjfine window OPENED.  Baseline for reading a hang.
>
> `bbgld` took its one PHC step at **02:24:39Z** and went to REMOTE mode, which
> steers **frequency only**.  So from that instant the race's **adjfine side is
> being driven** on TimeHat, at ~1 write / 300 s, with ASPM off.  This is the
> window the preceding notes anticipated; it is **not** the closing test (no
> ptp4l, so the TX-timestamping side is still absent).
>
> **Exposure clock — superseded twice; read the “why no run of this shape can
> test it” block above the run-1 entry instead.**  The original calendar
> projection (~288 writes/day ⇒ 2026-12-29) assumed a timer that REMOTE mode
> does not use.
>
> **Our own baseline at window-open, read independently of BBGresearch's
> (so a later hang can be read against something):**
>
> ```
> boot_id            fd7a265a-09b7     unchanged since 12-19 -> genuine continuity, no watchdog reboot
> uptime             2 days 3 h 26 min
> i226 link/l1_aspm  0                 ASPM still OFF (Hardy's state, intact)
> Tx Unit Hang       0
> Reset adapter      0
> Tx timestamp timeout 0
> oom-killer lines   6                 <-- PRE-WINDOW COUNT.  See below.
> eth1 carrier_changes 2               boot only
> edge_check_delay_us 20               Patch 1 present and loaded
> /dev/ptp0 holders  2012, 44691, 44731   all BBGresearch's; nothing of ours
> peppar-fix.service not-found         nothing of ours on this host
> ```
>
> **The four counters that ARE the fingerprint, all zero at window-open
> (02:32:02Z, same boot_id):**
>
> ```
> tx_timeout_count      0     <- the TX unit hang / reset cascade
> tx_hwtstamp_timeouts  0     <- THE wedge counter: a TX timestamp never came back
> tx_hwtstamp_skipped   0     <- a timestamp request dropped because one was in flight
> rx_hwtstamp_cleared   0
> ```
>
> `tx_hwtstamp_timeouts` is the one to watch: it is the ethtool-visible form of
> the "Tx timestamp timeout" dmesg line this whole document is about.  Recording
> the zeros matters for the same reason the oom-killer count does — a later
> non-zero reading means nothing without a pre-window value.  BBGresearch's
> `bbg-eth1watch` (every 60 s, change-triggered, to persistent disk with
> REALTIME stamps) logs these; verified active and writing.
>
> **Where the evidence will be, if it fires.**  A change line moving any of the
> four is tagged `FINGERPRINT[<names>]` in that log **and** mirrored to the
> journal at `daemon.warning`, so it lands beside the dmesg line it mirrors:
>
> ```
> journalctl -t bbg-eth1watch -p warning        # on TimeHat
> ```
>
> `skipped`-without-`timeouts` carries its own tag (contention, not loss).
> Note the log holds **two `FULL start` lines on the same boot** — the collector
> was reinstalled at ~02:35Z — which is **not** a reboot; the `boot_id` on each
> line is what separates those two cases, and NIC counters carry across a
> collector restart because they belong to the NIC, not the logger.
>
> **The stats read does not perturb the race.**  Checked against the source the
> running module was built from: `igc_update_stats()` — the `ethtool -S` path —
> takes **only `rcu_read_lock()`**, while the PTP paths take `tmreg_lock` and
> `ptp_tx_lock`.  Intersection of the two lock sets is **empty**, so there is no
> contention mechanism between a stats read and either adjfine or TX
> timestamping.

> **⚠ "TimeHat goes dark" is NOT the wedge signal — it is evidence AGAINST it.**
> Verified 2026-12-20: eth1 is **not** TimeHat's only network.  `wlan0`
> (10.168.61.x, driver **`brcmfmac`**) is up, holds the **default route**, and
> carries Tailscale — every check in this document was read over it, arriving on
> 100.114.84.60, while eth1 (driver **`igc`**, 10.168.13.26) did PTP work.
> `sshd` listens on 0.0.0.0.  Two consequences, in opposite directions:
>
> - **False negative:** a real eth1 wedge **will not** make the host
>   unreachable.  igc can hang while the host stays perfectly responsive over
>   Tailscale.  **Waiting for the host to go dark means missing the event.**
>   `ethtool -S eth1` stays collectable remotely throughout — which is good
>   news for diagnosis, and the reason the hand-off plan works at all.
> - **False positive, the dangerous one:** if TimeHat *does* go dark, that is
>   evidence **against** this wedge, because a fault in `igc` cannot take
>   `brcmfmac` down with it.  Dark ⇒ power, kernel panic, OOM-triggered reboot
>   or an AP/WiFi problem.  Calling darkness "the wedge" would be the
>   masquerade warned about below, inverted.
>
> `/var/log/journal` is persistent, so evidence survives a reboot.  Nothing
> currently snapshots eth1 counters locally (no bbg timers, no collector), so
> *when* counters moved would have to be reconstructed.
>
> **The `oom-killer = 6` line is the one that earns its place.**  BBGresearch
> warned that memory thrash on this host looks like a hang from outside, and
> six such events are *already in the log* from before the window opened.
> Without a pre-window count, a later "there are oom-killer lines" observation
> would be unfalsifiable — it would be true whether or not anything new had
> happened.  **Any post-window investigation must compare against 6, not
> against zero**, and must check timestamps rather than counts alone.
>
> ---
>
> **⚠ Two ways a NON-wedge will look like a wedge on this bench — check both
> before reading any hang.**  Reported by BBGresearch 2026-12-18 15:37Z, and
> the first one is their observation, not ours.
>
> 1. **Memory pressure masquerades as a hang.**  The kernel OOM-killed
>    `bbgad_hdradio` (anon-rss 2.80 GB) at 15:30:58Z while `bbgad_atsc3` held
>    2.1 GB on the same capture.  systemd restarted the arm; no watchdog event,
>    no NIC event, pins unchanged, `bbgld` ran through it.  **A memory thrash
>    on this host looks like a hang from outside** — so if the i226 goes quiet,
>    **grep the kernel log for `oom-killer` / `Out of memory` first** and only
>    then read it as a TX hang.  They have since disabled `bbgad@atsc3` so one
>    decoder arm runs at a time; `MemAvailable` back to 6.3 GB.
> 2. **An OOM-triggered watchdog reboot would silently restore ASPM to L1
>    mid-run.**  MadHat hit the same OOM at 15:11Z and **its hardware watchdog
>    rebooted it** at 15:21Z.  TimeHat is exposed to the identical cascade, and
>    because the ASPM change is runtime-only, a reboot flips the link's power
>    management back to L1 *without anyone deciding to*.  Any portion of the
>    run after such a reboot is therefore **not comparable** to the portion
>    before it.  **Before attributing any hang, confirm the boot has not
>    changed** — `uptime`, or better `cat /proc/sys/kernel/random/boot_id`
>    against the value at run start — and re-read `LnkCtl: ASPM`.
>
> This is the **fourth** confound to land on this campaign after the fact: the
> ~44 min MTBF (a power supply), eth1's 40-day dead RX, ASPM, and now host
> memory pressure.  The pattern is consistent enough to be a method note —
> **on this host, "the NIC stopped" has so far never been the NIC.**
>

> ---
>

> ## ⚠ 2026-10-05 — A CONCRETE TRIGGER FOR THE TX HANG, AND IT IS NOT A SOFTWARE WORKLOAD
>
> **Measured by BBGresearch (Caleb) from TimeHat's dmesg, verified here.**
> On 2026-10-05 the i226 logged **23 `Detected Tx Unit Hang` lines across 6
> `Reset adapter` clusters** between 08:48 and 10:45 local — each within
> minutes of a **USB plug event** — with `hwmon3: Undervoltage detected!` at
> 10:45:16.  The host is a **Pi 5 with `usb_max_current_enable=0`** (USB capped
> at 600 mA) and `vcgencmd get_throttled` = **`0x50000`** (under-voltage *has*
> occurred, soft temperature limit *has* occurred).
>
> In the preceding 27 days there was **exactly one** other cluster: 2026-09-08
> 16:46, which is ~19 minutes before another project's tool ran on that host.
>
> **Why this reframes `igcWedgeAttribution`: the campaign's null result is now
> explained.**  Bravo's 2026-08-26/27 campaign ran ten arms varying adjfine
> rate, TX rate and driver version (patched vs stock), and **every single arm
> returned `rc=0` — no timeouts observed, on any arm, including stock.**  It
> hammered TX timestamping in software and could not reproduce the wedge.  The
> campaign window shows **no Tx Unit Hang at all** in dmesg.
>
> So the campaign varied the wrong axis.  **The correlate is a power/USB
> event, which a scripted software sweep never produces.**
>
> **This also resolves the self-contradiction flagged in this doc in
> September.**  The incident table said *"no adjfine running at time of first
> timeout cascade"* while its root-cause column said the strand happened
> *"during adjfine."*  Both can be true if **adjfine is irrelevant** — which is
> what a power-side trigger implies.  The contradiction was a symptom of
> attributing a power event to whatever software happened to be running.
>
> **Methodological consequence, and it is general: `/sys/class/ptp/ptpN/pins/`
> reports DRIVER CACHE, not hardware state.**  Every igc reset zeroes
> `TSAUXC`/`TSSDP`, so a PEROUT un-arms *in hardware* while sysfs keeps
> printing it armed.  Any decision of the form "the pins read as armed, so X is
> unsafe" is resting on a cached value.  Our own pin reads on this host in
> September were therefore not evidence of hardware state, and the PEROUT
> evidence we thought we were preserving had already been destroyed by resets
> before it was formally released.
>
> **Open:** Caleb has asked Bob for a 5 V 5 A supply.  If the trigger is
> supply margin, that is the fix — and it would mean the ~44 min MTBF this doc
> records is a property of an under-supplied host, not of the part.  **Do not
> quote that MTBF as an i226 characteristic until this is settled.**

> ## ✅ 2026-10-07 — RESOLVED BY A POWER SUPPLY.  THE ~44 min MTBF IS NOT AN i226 PROPERTY.
>
> **A 5 V 5 A supply fixed it completely.**  Measured by BBGresearch's Caleb
> 45 s after a clean boot, and the before/after is unambiguous:
>
> | | before (3 A supply) | after (5 A supply) |
> |---|---|---|
> | `rx_missed_errors` | **32,099,512**, +17/s | **0**, +0 over 10 s |
> | netdev RX packets | **0** | **1252 → 1470 in 10 s — counting** |
> | `vcgencmd get_throttled` | `0x50000` | **`0x0`** |
> | firmware PSU `max_current` | 3000 mA | **5000 mA** |
> | `usb_max_current_enable` | 0 | **1** |
> | Reset adapter / Tx Hang / Undervoltage since boot | 42 / 85 / 40 | **0 / 0 / 0** |
>
> **The i226 is fine.**  The 42-day dead receive ring was a **boot-time brownout
> artifact** — the card came up during an undervoltage six seconds after boot
> and its RX ring never initialised.  On adequate supply it initialises
> correctly and the counters stay clean.
>
> **Therefore the ~44 min MTBF recorded in this document is a property of an
> under-supplied host, not of the part.**  Do not quote it as an i226
> characteristic.  Everything downstream of it needs re-examining — see
> `docs/split-clock-architecture.md` §3.3, where the i226 is disqualified for
> the rooftop-ear design on exactly that figure.
>
> **Honest limit on the evidence: N = 1 host.**  The obvious corroboration —
> does another i226 on a marginal supply show the same thing — **is not
> available**, because MadHat turns out to carry an **Intel I210** (reworked
> I210-T1, `igb`), not an i226, and it is already on an adequate supply
> (`get_throttled = 0x0`, `usb_max_current_enable=1`, 16 days up, zero
> undervoltage, zero resets).  So this is a strong single-host result — same
> host, same card, one variable changed, a 42-day fault cleared completely —
> and not yet a general claim about the part on any host.
>
> **⚠ WHAT THIS DOES *NOT* YET SHOW — and the test that would close it.**
> The before/after proves the **boot-time RX-ring fault** is power-related.  It
> does **not** prove the **TX-timestamp wedge** is, because the wedge's stated
> trigger is a *workload* — 1 Hz adjfine concurrent with 1 Hz ptp4l sync — and
> the post-swap host has been **idle**.  Confirmed healthy at 6 minutes uptime
> (`rx_missed` 0, RX counting 1470 → 7777, `get_throttled` 0x0, zero fault
> lines), but idle minutes are not the same experiment.
>
> **The closing test, which needs no new tooling:** run
> `tools/igc_tx_timeout_repro.py` — it already drives both sides of the race —
> on the healthy host under the production configuration, for **well past the
> old ~44 min MTBF**.  Clean for several hours ⇒ the wedge was power all along
> and the verdict in
> [`split-clock-architecture.md`](split-clock-architecture.md) §3.3 can be
> rewritten rather than merely hedged.  Wedges on good power ⇒ there are two
> distinct faults, the patches keep their justification, and only the *MTBF
> figure* was contaminated.
>
> Needs the i226, which is currently BBGresearch's — so it is Bob's call, not a
> thing to schedule unilaterally.
>
> **What the patches were for is now in question too.**  Both patch sets in
> this document address real, separately-observed defects (the dual-edge
> timestamping bug and the adjfine `TSYNCTXCTL` race).  But the *wedge* they
> were deployed against, and whose MTBF justified the urgency, was a power
> fault.  H1 (orphaned timestamp slots) and H2 (our v3 read-modify-write)
> were never needed to explain it.
>
> ---
>
> ## ⚠⚠ 2026-10-06 — eth1's RX HAS BEEN DEAD FOR 40 DAYS, AND IT CONFOUNDS THE CAMPAIGN
>
> Live wedged state captured before any recovery, at
> `gt:~/gt/peppar-fix-data/timehat-igc-wedge-live-20261006/`.  Reported by
> BBGresearch's Caleb as "dead receive path"; measured here:
>
> ```
> boot            2026-08-26 18:16:51
> undervoltage    2026-08-26 18:16:57    <- SIX SECONDS AFTER BOOT
> uptime          40.6 days
> rx_missed       30,656,721 = 8.74/s averaged over the WHOLE uptime
> RDH[0-3]        0 0 0 0    <- RX descriptor head never advanced, any ring
> ethtool rx_pkts 4477       <- hardware MAC accepted a few frames
> netdev RX pkts  0          <- driver delivered NONE upstream
> ```
>
> **The receive path never initialised.**  The NIC came up during a brownout six
> seconds after boot and `RDH` has sat at zero on all four rings for 40.6 days.
> This is **not** a progressive wedge, **not** the documented TX-timestamp/EXTTS
> failure, and **not** caused by the transmissions that revealed it.
>
> Note the diagnostic trap: `ip -s link` reports RX 0/0 while `ethtool -S`
> reports `rx_packets: 4477`.  **Hardware counters and netdev stats disagree**,
> because the former reads the MAC's register and the latter the driver's ring
> counters.  Reading only one of them gets you the wrong layer.
>
> **⚠ THIS CONFOUNDS `igcWedgeAttribution`.**  Bravo's ten-arm campaign ran
> 2026-08-26 21:28 → 2026-08-27 09:37 — about **three hours after this boot, on
> an adapter whose RX was already dead.**  Every arm ran on half-broken
> hardware.  That is a second, independent reason its `rc=0` results cannot
> support a conclusion, on top of its having varied the wrong axis.  **Any
> re-run must first verify the NIC is healthy** — `rx_missed_errors` near zero
> and netdev RX counting — which nobody checked, including me.
>
> **The power problem is worse and more autonomous than recorded yesterday.**
> Oct 5 alone: **36 `Reset adapter` and 40 `Undervoltage detected`**.  The
> evening events (19:07, 20:37–21:56) happened with **no USB activity**, so the
> brownouts are not merely USB-plug-triggered — the host browns out on its own.
> That strengthens the case for the 5 V 5 A supply from "likely trigger" to
> "this host's power is inadequate, full stop."

## Patch inventory

### Patch 1: TimeHAT PPS dual-edge fix ("ppsfix")

**Source directory**: `drivers/igc-timehat-edge/` (kernel 6.12, aarch64)
and `drivers/igc-timehat-edge-6.8/` (kernel 6.8, x86-64).

**What it fixes**:

1. **EXTTS dual-edge timestamping**: Stock igc delivers both rising
   and falling PPS edges to userspace.  With a 100 ms wide GPS PPS
   pulse, this gives 2 events/sec 100 ms apart, and the engine
   randomly picks the wrong edge half the time.  The patch adds a
   GPIO-level filter in the interrupt handler that drops falling edges
   before they reach userspace.

2. **PEROUT 1 Hz frequency-mode bug**: Stock igc has a special case
   that, when asked for a 1 Hz periodic output, switches to "frequency
   mode" producing a 50% duty-cycle square wave (500 ms HIGH / 500 ms
   LOW) instead of a proper PPS pulse.  The patch removes the special
   case so 1 Hz uses Target Time mode.

**Detection**: The patched driver exposes module parameters
`edge_check_delay_us` and `edge_check_invert` that the stock driver
does not have.  Check with:

```bash
cat /sys/module/igc/parameters/edge_check_delay_us  # → "20" if patched
```

**DKMS package version**: `igc/6.12.0-ppsfix.1` (aarch64) or
`igc/6.8.0-ppsfix.1` (x86-64).

### Patch 2: adjfine TX timestamp race fix

**Source directory**: `drivers/igc-adjfine-fix/`

**What it fixes**: `igc_ptp_adjfine_i225()` writes the `IGC_TIMINCA`
register without synchronization.  When the hardware captures a TX
timestamp while TIMINCA is changing, the captured value is corrupt.
After 15 seconds the driver logs `Tx timestamp timeout` and the skb
is freed.  Repeated timeouts wedge the EXTTS subsystem, breaking PPS
capture and causing ptp4l to cycle through MASTER → FAULTY endlessly.

**Trigger**: Any combination of PHC frequency discipline (peppar-fix
calling `adjfine()` at 1 Hz) and PTP hardware timestamping (ptp4l
sending Sync packets).  At `logSyncInterval -7` (128 Hz): ~30 min
MTBF.  At `logSyncInterval 0` (1 Hz): ~64 hour MTBF.

**The fix** (v3): Hold `tmreg_lock`, temporarily disable TX
timestamping via `TSYNCTXCTL`, write TIMINCA, re-enable.  The disable
window is ~1 µs — any TX packet in that window simply gets no hardware
timestamp (no corruption, no timeout, no wedge).

**Patch file**: `drivers/igc-adjfine-fix/0003-igc-disable-tx-tstamp-around-timinca.patch`

**Detection**: The patched `igc_ptp_adjfine_i225()` contains
`TSYNCTXCTL` references.  The simplest runtime check: if the driver is
patched with the ppsfix AND has adjfine fix, `igc_ptp.c` has 12+
`TSYNCTXCTL` references in the DKMS source (vs 9 for ppsfix-only).
At runtime, the definitive test is absence of `Tx timestamp timeout`
in `dmesg` during PHC discipline + ptp4l operation.

**Upstream status**: Submitted to intel-wired-lan list.  Maintainer
suggested `tmreg_lock` (incorporated in v3).  Discussion ongoing.  See
`drivers/igc-adjfine-fix/upstream-submission.txt` and
`upstream-reply-v3.txt`.

**Patch 2 limitations (discovered 2026-04-15)**: The v3 patch reduces
but does not eliminate TX timestamp failures.  The TSYNCTXCTL disable
window (~1 µs per adjfine call) can strand an in-flight TX timestamp
capture.  A single stranded slot sits occupied for 15 seconds
(IGC_PTP_TX_TIMEOUT).  During those 15 seconds, ptp4l continues
attempting TX timestamps which may also strand, cascading into a
permanent wedge where all 4 TX timestamp slots are occupied and every
subsequent attempt times out.  Observed MTBF on TimeHat: ~44 minutes
at 1 Hz adjfine + 1 Hz ptp4l sync.  Once wedged, the subsystem does
not self-recover — it stays broken until driver reload or reboot.

The timeout handler (`igc_ptp_tx_hang()`) clears stranded slots after
15 seconds, but the cascade happens faster than the recovery.  A more
robust fix would need to either: (a) make `igc_ptp_tx_hang()` clear
ALL pending slots atomically when any timeout fires, preventing the
cascade, or (b) add a brief delay after TSYNCTXCTL re-enable to let
any in-flight capture complete before the next TX attempt.

Additionally, EXTTS stops delivering events after the TX timestamp
subsystem wedges, even though EXTTS uses a different hardware path.
This kills PPS delivery and prevents the servo from running.  The
mechanism linking TX timestamp wedge to EXTTS failure is not yet
understood — it may be shared interrupt or register state.

## How patches are composed

Both patches target `igc_ptp.c` in the same kernel generation (6.12).
The ppsfix is a complete vendored igc source tree.  The adjfine fix is
a patch applied on top.  The intended layering:

```
Stock Raspberry Pi OS igc        (ships with kernel)
└── TimeHAT PPS fix              (drivers/igc-timehat-edge/)
    └── adjfine TX tstamp fix    (drivers/igc-adjfine-fix/0003-*)
```

The adjfine patch must be applied to the ppsfix vendored source tree in
`drivers/igc-timehat-edge/intel-igc-ppsfix/src/igc_ptp.c`, then the
combined tree is built and installed via DKMS as a single module.

## Host applicability

| Host | Has i226? | Needs igc patches? | Notes |
|------|-----------|---------------------|-------|
| TimeHat | Yes (TimeHAT board, PCIe) | **Yes** | Runs ptp4l as GM + PHC discipline.  **The only host where igc actually loads.** |
| MadHat | **No — Intel I210** (reworked I210-T1, `igb`) | No | Corrected 2026-12-06: the row previously read "Yes (TimeHAT board, PCIe)", contradicting this doc's own 2026-10-07 note above.  `igc` never loads here, which is why a DKMS tree on this host sat inert and lost the adjfine patch unnoticed for two months. |
| clkPoC3 | No (Pi 4, bcmgenet only) | No | DKMS tree installed but igc never loads |
| ~~ocxo~~ → ptpmon | Yes (E810-XXVDA4T) | No — uses `ice` driver | Different driver, different bugs.  Host decommissioned as `ocxo` 2026-06-14 and recommissioned as `ptpmon`. |

## Which patches are deployed, and why — decision 2026-11-03

**Bob's call: ppsfix stays everywhere; adjfine is dropped while PTP runs slow.**
Recorded so nobody re-applies adjfine reflexively, and — more importantly — so
nobody drops ppsfix by treating the two as one decision.

### The two patches have different triggers

| | Patch 1 — ppsfix | Patch 2 — adjfine |
|---|---|---|
| Fixes | PPS **input** (EXTTS dual edge) + PEROUT 1 Hz frequency mode | TIMINCA write racing an in-flight **TX timestamp** capture |
| Triggered by | the GPS pulse itself | **PTP transmit rate** |
| Rate-dependent? | **No** | **Yes** |
| Verdict | **keep** | **drop, conditionally** |

**Why adjfine is droppable now.**  The race needs an adjfine call to land while
the hardware is capturing a TX timestamp, and TX timestamps come from PTP
transmit.  When the race was discovered the lab ran **6+ hosts at 128
updates/s** (~768 sync events/s).  Measured 2026-11-03:

```
TimeHat   ptp4l@eth1.service   active 3 weeks 5 days   serverOnly 1
          logSyncInterval 4  ->  one Sync every 16 SECONDS (0.0625/s)
          logAnnounceInterval 1, logMinDelayReqInterval 0
          clients: NONE (journal silent since the Oct 7 boot)
MadHat    ptp4l inactive
ptpmon / otcBob1 / ptBoat / PiFace / PiPuss / bbb : unreachable
```

That is **~12,000× below** the rate that produced the failure.  The engine still
calls adjfine at servo cadence, but there is nothing in flight to collide with.
Corroboration from 26 days of uptime on the patched driver:
`tx_hwtstamp_timeouts: 0`, `tx_hwtstamp_skipped: 0`, zero `Tx timestamp
timeout` in dmesg, and the only two `FAULTY` events are from link-up at boot.

**The decision is conditional on the rate, not permanent.**  `logMinDelayReqInterval
0` lets each client Delay_Req at 1/s, and every Delay_Resp is a TX timestamp —
so returning clients raise the rate directly.  Watch the tripwires in the
checklist below; if they fire, re-apply adjfine.

**Why ppsfix is not droppable.**  It is not a PTP fix at all.  Stock igc hands
userspace **both edges** of the 100 ms GPS pulse — 2 events/sec, 100 ms apart,
and the engine picks the wrong one about half the time — and separately turns a
1 Hz PEROUT request into a 500 ms square wave.  Both sit on the PPS measurement
path, which is the path the lab depends on below 10 ns.  PTP rate is irrelevant
to either.

> Worth noting the shape: "a 100 ms pulse reaches the consumer as two edges and
> the wrong one is taken ~50% of the time" is **the same bug as the TM2 +100 ms
> stray** chased on BBGresearch's hosts through late October — different
> subsystem (igc EXTTS vs F9T TIM-TM2), same 100 ms (the F9T timepulse width),
> same ~50%.  Two independent instances of one failure shape.

### Deployment after this decision

| Kernel line | Tree | Contents |
|---|---|---|
| 6.12 | `drivers/igc-timehat-edge/` | ppsfix + adjfine (TSYNCTXCTL = 12) |
| 6.18 | `drivers/igc-timehat-edge-6.18/` | **ppsfix only** (TSYNCTXCTL = 9, by design) |
| 6.8 (x86-64) | `drivers/igc-timehat-edge-6.8/` | ppsfix |

So the ppsfix-only 6.18 tree — recovered from MadHat and committed 2026-11-03,
see that directory's README for provenance — is **the intended module for a
6.18 host**, not a defective one.  On 6.18, `grep -c TSYNCTXCTL` returning 9 is
the expected result.

## Deployment verification checklist

Run on each i226 host after any driver install or kernel update:

```bash
# 1. Confirm DKMS-installed igc is loaded (not stock)
cat /sys/module/igc/srcversion
# Should match the DKMS-built srcversion, not the stock kernel module.

# 2. Confirm ppsfix patch (edge filter)
cat /sys/module/igc/parameters/edge_check_delay_us
# Expected: "20" — if missing, ppsfix is NOT installed.

# 3. Confirm adjfine patch — IN THE TREE ACTUALLY IN USE, not a hardcoded one.
#    Derive the live tree; do NOT paste a version number here (see the
#    false-pass note below for what hardcoding cost us).
LIVE=$(sudo dkms status | awk -F'[/,]' -v k="$(uname -r)" '/installed/ && $3 ~ k {print $2; exit}')
echo "live tree: /usr/src/igc-$LIVE"
#    Scope the marker to the adjfine function; a whole-file count is not evidence
#    about that code path.
sudo awk '/igc_ptp_adjfine/,/^}/' /usr/src/igc-$LIVE/src/igc_ptp.c | grep -c TSYNCTXCTL
# Expected: 3 on the 6.12 SNAPSHOT lineage.  On the 6.18 REBASED lineage this
# reads 0 — which is an OPEN QUESTION, not a pass and not a confirmed fault.
# See "Patch 2 on the rebased lineage" below before acting on it.

# 4. Runtime confirmation: no TX timestamp timeouts
sudo dmesg | grep -c "Tx timestamp timeout"
# Expected: 0 after reboot with both patches.

# 5. ptp4l is not cycling through FAULTY (if running)
sudo journalctl -u ptp4l --since "1 hour ago" | grep -c FAULTY
# Expected: 0 (or only at startup).
```

## Incident history

| Date | Host | Symptom | Root cause | Resolution |
|------|------|---------|------------|------------|
| 2026-04-01 | TimeHat | Tx timestamp timeout every ~30 min | adjfine race (Patch 2 missing) | Discovered bug, wrote patches |
| 2026-04-07 | MadHat | Dual-edge EXTTS, servo demands 3 Mppb | Missing ppsfix (Patch 1) | Installed ppsfix DKMS |
| 2026-04-14 | TimeHat | 1,266 Tx timestamp timeouts over 18h; ptp4l MASTER→FAULTY loop every 24s; AntPosEstThread correlation gate stall | adjfine race — ppsfix installed but adjfine patch never applied to ppsfix source tree | Applied adjfine patch to ppsfix tree (this fix) |
| 2026-04-15 | TimeHat | TX timestamp timeouts resume 44 min after boot despite v3 patch; EXTTS wedges; ptp4l MASTER→FAULTY every 24s; no adjfine running at time of first timeout cascade | **Not the adjfine race.** v3 patch protects adjfine but the TSYNCTXCTL stranding failure cascades: one stranded slot during adjfine sits for 15s, during which ptp4l TX attempts also strand, wedging the subsystem permanently. Once wedged, every subsequent TX timestamp fails even without adjfine. See "Patch 2 limitations" below. | Investigation ongoing |

## ✅ Patch 2 on the rebased lineage — RESOLVED 2026-12-20: it is ABSENT, and the builder is why

**Found 2026-12-19 while verifying TimeHat after an unrelated package install.**
Two separate problems, one of which manufactured confidence in the other.

**The checklist gave a false pass.**  Step 3 used to hardcode
`/usr/src/igc-6.12.0-ppsfix.1/src/igc_ptp.c` and expect 12+.  On TimeHat that
path reads **12** and passes — but it is the tree for kernel **6.12.75**, which
is not running.  The live module is built from **`igc-6.18.50-ppsfix.2`**
(`modinfo -n igc` → `/lib/modules/6.18.50+rpt-rpi-2712/updates/dkms/igc.ko.xz`),
and that tree reads **9**, which the checklist's own criterion calls "adjfine
patch is NOT applied".  **A verification step that passes by reading a file the
system is not using is worse than no verification step** — it produces a
confident wrong answer, which is the failure mode this document has already
suffered four times.  Step 3 now derives the live tree instead.

**What is actually in the live tree.**  Scoped to the function rather than the
whole file:

| DKMS tree | lineage | kernel | `TSYNCTXCTL` inside `igc_ptp_adjfine` |
|---|---|---|---|
| `igc-6.12.0-ppsfix.1` | snapshot | 6.12.75 (not running) | **3** |
| `igc-6.18.34-ppsfix.1` | rebased | 6.18.50 (built, not installed) | 0 |
| **`igc-6.18.50-ppsfix.2`** | **rebased** | **6.18.50 (LIVE)** | **0** |

So **Patch 2's writes are not in the adjfine path of the running module.**
Patch 1 *is* present and loaded — `edge_check_delay_us` reads 20, srcversion
`9DF4A8992EB645E54F3E2C4`, and `Tx timestamp timeout` count is 0.

**Why this is an open question and not yet a bug report.**  The lineage note in
the 6.18.50 section records that the snapshot approach had *reverted* an
upstream **TX-timestamp interrupt hardware-bug workaround sitting in the same
code path as Patch 2**, and that `rebase.sh` restores it.  So 0 is consistent
with **either**:

- *(benign)* the restored upstream workaround supersedes Patch 2 on 6.18, and
  this document's blanket "both patches must be applied together" is simply
  stale for the rebased lineage; **or**
- *(a real gap)* Patch 2 was dropped in the rebase and the primary i226 host
  has been running without it.

### Resolution — it is the second case.  Patch 2 is absent.

Settled 2026-12-20 by reading the live tree against the patch.  **The benign
reading is dead**: `igc_ptp_adjfine_i225()` still exists in the live tree, at
the same line the patch targets, and its TIMINCA write is **bare**:

```c
/* /usr/src/igc-6.18.50-ppsfix.2/src/igc_ptp.c -- THE RUNNING MODULE */
    inca = rate & INCVALUE_MASK;
    if (neg_adj)
        inca |= ISGN;

    wr32(IGC_TIMINCA, inca);      /* <-- bare: no tmreg_lock, no TSYNCTXCTL */

    return 0;
```

That is byte-for-byte stock upstream.  The 6.12 snapshot tree, by contrast,
carries all six lines of the v3 fix.  Upstream did **not** restructure the
frequency path and nothing supersedes Patch 2 here — **the running igc on
TimeHat has Patch 1 (ppsfix) only.**

**Root cause: the builder changed, and the new one never knew about Patch 2.**
Not a merge conflict, not a dropped hunk.

| builder | applies | used for |
|---|---|---|
| `drivers/igc-timehat-edge*/build-and-install.sh` | ppsfix **+ `adjfine-fix`** | the 6.12 snapshot lineage |
| **`drivers/igc-ppsfix/rebase.sh`** | **ppsfix only** — zero `TSYNCTXCTL` references anywhere in that directory | **the 6.18 rebased lineage (live)** |

**The remedy needs no porting.**  Dry-run against the live tree: *"Hunk #1
succeeded at 65 (offset 2 lines)"*, exit 0 — **`0003-igc-disable-tx-tstamp-
around-timinca.patch` still applies cleanly to 6.18.50.**  What is missing is
an apply step in `rebase.sh`, plus a DKMS rebuild.  **Not done here**: that is
a driver change on a host BBGresearch is mid-experiment on, so it is Bob's
call and theirs to schedule.  Only the dry run was executed.

**Two things this does NOT mean — read before acting:**

- **Patch 2's absence is not the wedge's cause.**  This document's own
  2026-04-15 limitation note records that v3 *reduces but does not eliminate*
  the failure: the ~44 min MTBF was measured **with Patch 2 applied**.  So its
  absence explains no past wedge.  What it does mean is that the TIMINCA
  corruption race is now **entirely unmitigated**, which is a worse exposure
  than the documented post-Patch-2 state, not the same one.
- **The 9-vs-12 detector was right all along.**  The live tree reads 9, which
  the detector's own criterion calls ppsfix-only — correct.  Only the
  checklist's hardcoded *path* was wrong, and it pointed at the one tree that
  passes.  Fixing the path is what exposed the true state: **a correct detector
  aimed at the wrong file reports health indefinitely.**

**Consequence for the wedge data.**  6.12 runs (Patch 2 present) and 6.18 runs
(absent) are different experiments on this axis too — the concrete content of
the lineage note's "must not be pooled," and a second reason beyond the
restored upstream workaround.  **Do not quote "both patches deployed" for any
6.18 host.**

## Old / stale DKMS trees

The Intel out-of-tree driver `igc/5.4.0-7642.46` was used for early
adjfine patch development.  It has the adjfine fix but NOT the ppsfix.
It should be removed from any host where it exists — it's half-patched
and the 5.4.0 source base predates the ppsfix changes, making it
unsuitable as a production driver.  The patch files in
`drivers/igc-adjfine-fix/` preserve the work for posterity.

---

## Kernel 6.18.50 on TimeHat — deployed and verified 2026-12-06

First boot of `6.18.50+rpt-rpi-2712` on TimeHat, at **12:05:32Z 2026-12-06**,
replacing 6.12.75 after 60 days of uptime.  Done deliberately on Bob's word
before the host travelled, for the reason in the next section.

**All checks on the new kernel passed:**

| | |
|---|---|
| `systemctl is-system-running` | running, **0 failed units** |
| i226 | enumerated, `eth1` link up |
| patched igc loaded | `edge_check_delay_us=20`, `edge_check_invert=0` |
| `ptp0` | present, same `clock_name`, `n_per_out=2`, `n_extts=2`, **`adjust_phase=0`** |
| dmesg | **0 igc errors** (no error / fail / timeout / reset lines) |
| pin programming | `SDP0 → 2 0` and `SDP3 → 2 1` both accepted |
| PEROUT | 1 Hz on ch0 **and** 32,000 Hz on ch1 armed **simultaneously** |
| frequency adjust | ±100 ppb set and restored; range ±62,499,999 ppb |

DKMS state: **`igc/6.18.50-ppsfix.2`** for 6.18.50 (the *rebased* build — ppsfix
applied to the stock igc of this exact kernel, so the 16 upstream fixes the old
snapshot lineage reverted are present).  `igc/6.12.0-ppsfix.1` is retained for
the fallback kernel, whose image is still on disk at
`/boot/vmlinuz-6.12.75+rpt-rpi-2712`.

> **Note for anyone comparing wedge data across this date.** TimeHat's module
> changed lineage, not just version: `6.12.0-ppsfix.1` descends from the
> snapshot approach, `6.18.50-ppsfix.2` from `rebase.sh`.  Among the upstream
> fixes the snapshot reverted is a **TX-timestamp interrupt hardware-bug
> workaround sitting in the same code path as Patch 2 (adjfine)**.  So
> pre- and post-2026-12-06 observations from this host are **not the same
> experiment**, and must not be pooled.

### ⚠ The trap this boot walked out of: a staged kernel is already the default

TimeHat ran 6.12.75 from 2026-10-07 to 2026-12-06 **while its boot image was
already 6.18.50** — `/boot/firmware/kernel_2712.img` was replaced on
2026-11-03 when the package was installed, and the metapackage
`linux-image-rpi-2712` pointed at `1:6.18.50-1+rpt1` from that day.

**On a Raspberry Pi there is one kernel image per platform and installing a
kernel overwrites it.**  There is no boot menu.  So "we staged a kernel and
have not rebooted yet" is **not** a held-back state — it means *the next boot,
whoever causes it, lands on the new kernel*.  A host that has not rebooted in
weeks is one power cut away from an untested kernel, at a moment nobody chose.

That matters more here than on an ordinary host: if DKMS has not built the
patched igc for the new version, the host comes up with **stock igc** — no PPS
input path (both edges delivered, so a consumer picks wrong about half the
time) and a 1 Hz PEROUT that is a 500 ms square wave rather than a pulse.
Both failures are quiet.

**The 30-second check, before any reboot and after any `linux-image` update:**

```sh
uname -r                       # what is running
ls /lib/modules                # what a reboot could land on
dkms status | grep igc         # is the patched module built for that version?
```

If the newest entry in `/lib/modules` has no matching DKMS build, **do not
reboot** until `rebase.sh` has run for it.
