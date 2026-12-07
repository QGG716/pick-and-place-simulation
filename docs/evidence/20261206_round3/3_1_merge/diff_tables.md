# 合并后变体 20261207 的逐键差异

## 对主线变体 20261206

| key | mainline_20261206 | merged_20261207 |
|---|---|---|
| `batch_preplan_process.basis` | `"<absent>"` | `"User decision 2026-12-05 \"改成独立进程规划\" after field job eb2f57f6 (the UI-process cycle check stalled 0.39 s during an in-process preplan); nice 5: user decision ` |
| `batch_preplan_process.mode` | `"<absent>"` | `"SEPARATE_PROCESS"` |
| `batch_preplan_process.nice` | `"<absent>"` | `5` |
| `field_variant_basis` | `"Task eco65_software_gap_round2_20261205.md section 2.10 (user decisions D1-D7 2026-12-05): the 12-02 field configuration (single_carton.field_step_layout_v2_ca` | `"Round 3 task eco65_software_gap_round3_20261206.md section 3.1: merged variant = the round 2 mainline variant single_carton.field_obsR_software_gap_20261206.js` |
| `tcp_fk_implementation` | `"<absent>"` | `"NATIVE_LIBRARY"` |

## 对独立进程变体 20261206_plan_process（12-05，现场树 20261205-1cf8fed 的同内容，仅外参路径不同）

| key | plan_process_20261206 | merged_20261207 |
|---|---|---|
| `batch_preplan_process.basis` | `"User decision 2026-12-05 \"改成独立进程规划\" after field job eb2f57f6 (the UI-process cycle check stalled 0.39 s during an in-process preplan); nice 5 is the implemen` | `"User decision 2026-12-05 \"改成独立进程规划\" after field job eb2f57f6 (the UI-process cycle check stalled 0.39 s during an in-process preplan); nice 5: user decision ` |
| `box_recovery_processes` | `"<absent>"` | `4` |
| `box_recovery_processes_basis` | `"<absent>"` | `"User decision D8 2026-12-05 \"二是箱体恢复并行，开关要打开\"; 25 field frames byte-identical to the serial recovery (docs/evidence/20261205_round2/3_2_box_recovery)"` |
| `field_variant_basis` | `"Task eco65_software_gap_round2_20261205.md section 2.10 (user decisions D1-D7 2026-12-05): the 12-02 field configuration (single_carton.field_step_layout_v2_ca` | `"Round 3 task eco65_software_gap_round3_20261206.md section 3.1: merged variant = the round 2 mainline variant single_carton.field_obsR_software_gap_20261206.js` |
| `plan_digest_implementation` | `"<absent>"` | `"OPTIMIZED"` |
| `preplan_pool_handback.mode` | `"<absent>"` | `"WAIT_FOR_RETURN"` |
| `preplan_pool_handback.timeout_s` | `"<absent>"` | `30` |
| `release_region_screen_order.basis` | `"<absent>"` | `"Round 2 task section 3.3: result-identical earlier rejection of release region points"` |
| `release_region_screen_order.mode` | `"<absent>"` | `"LINE_FIRST"` |
| `tcp_fk_implementation` | `"<absent>"` | `"NATIVE_LIBRARY"` |
