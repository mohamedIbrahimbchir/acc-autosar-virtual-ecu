# Stage 11c results: WORK IN PROGRESS, NOT VALID

These FTTI / SM runs were made with the ESC arbitration defect found in Stage 11c:
`esc_arbitration.m` computes `min(a_acc, a_aeb)` and AEB idles at 0, so positive ACC
requests never reach the vehicle (present in acc_aeb_harness since Stage 10, in the
Stage 9 harness since Stage 11a). Consequences:

- SG-01 and SG-03 results are invalid (the stuck-acceleration fault is masked).
- Following cases start at a 1.25-1.42 s gap instead of 1.0 s, so SG-02/04/05/06 FTTI
  values are optimistic.

Do not use these numbers in safety_concept.md. Re-run `stage11c_ftti` after the
arbitration fix (pending approval). `reg_stage10/` (harness-change regression, identical
to results/stage11b/ideal) is valid as a no-change check of the harness edit.
