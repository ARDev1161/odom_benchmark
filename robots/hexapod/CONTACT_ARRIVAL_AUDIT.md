# Arrival-aware contact-FK validity: offline moving Hexapod
Frozen plan, before running:
- We do not retime or rerun the estimator, and do not copy a future pose. This
  is an offline publication-mask comparison over exact already-recorded output,
  so delay experiments measure eligibility, not end-to-end causal fusion or
  error under delayed inputs. Reference contacts are used only after masks.
- Status is the existing contact-FK production result at each 20 ms clock tick
  (emitted a planar velocity or did not). A modeled explicit no-result status
  does not claim that all feet are in the air. The physical contact tape is
  positive-only, not a stream of negative sensor messages.
- Fixed delivery delays 0, 15, 35 ms and cyclic 35,5,15,0 ms by global stamp
  modulo four; arrive by current publish tick, latest acquisition timestamp
  wins (no reviving stale results after an explicit newer no-result). Compare
  base core valid, exact same-tick policy, latest verdict with acquisition-age
  <=40 or <=60 ms, and positive-only silence with the same age caps.
- Same two exact paired moving Gazebo archives, no tuning and no edits to core,
  contact-FK, hardware, defaults, navigation, workflows or motor commands.
- Compare supported control coverage, pulse false-valid ticks during measured
  no support, and first eligible tick after measured recontact. Confirm numeric
  equality of already computed pose on shared ticks and do not bridge gaps.

## Result, both EKF and UKF
| Modeled status delivery | Control same-tick / latest verdict (40 ms) | Pulse: baseline / verdict40 / silence40 accepted during airborne (16 ticks) | First verdict40 eligible tick after recorded recontact |
| --- | ---: | ---: | ---: |
| 0 ms | 45/45 · 45/45 | 3 · 0 · 2 | 6 ms |
| 15 ms | 0/45 · 45/45 | 3 · 1 · 2 | 26 ms |
| 35 ms | 0/45 · 45/45 | 3 · 2 · 2 | 46 ms |
| Cyclic 35/5/15/0 ms | 11/45 · 45/45 | 3 · 2 · 2 | 46 ms |

Verdict60 matches verdict40 on this tape; positive-only silence60 keeps all
three airborne-valid ticks. Delayed verdict40 preserves 29 pulse ticks total
(all leave a 320 ms longest invalid run), delaying eligibility for recovered
contact rather than allowing older positive status to overtake a newer
no-result. Recorded core was already valid 6 ms after recontact in the
unmodified replay, which is not simulated transport latency. On the control
row the pulse-window and recontact offsets are only a paired time reference.
Exact source data, acquisition order, and finite-sample deadline control matter
if a real always-published source health message is later implemented; it does
not exist in the raw positive-only contact capture. No parameter promotion.

Reproduce via `python3 robots/hexapod/contact_arrival_audit.py CORE.zip CAPTURE_DIR`
on artifact 16672388317 and paired 16668390338/16668270791. Archive SHA-256,
CRC, fixed source pins, accepted FK stamp set and core output grid are verified.
Four focused unittest cases pass. Two full report runs match byte-for-byte.
