# T4 17조건 결과

17개 조건은 물리행에서 `evidence/stair-corridor-20261121/refined/walk50.npz` 보행 참조와 terminal overtravel 1.2°를 사용했다. 물리 baseline은 1ms이며, 2.5ms는 별도의 timestep 민감도 행이다. 14개 물리 행은 모두 through-task 범위이고, 3개 기하 행은 참조 생성 단계에서 중단됐다.

집계: 물리 실패 14건, 계획 실패 3건, 성공 0건.

| 조건 | 실행 | 정격 조작(M1) | N1 | 최초 실패 |
|---|---:|---:|---:|---|
| 기준 조건 | physical | PASS | FAIL | stance_slip_m 10.000016 mm (한계 ≤ 10.000000 mm) @ 111.768 s |
| [선박형 경사 60°](slope_60.png) | planning | N/A | N/A | unexpected_overlap_m 0.684302 mm (한계 0.100000 mm) @ 13.600 s |
| [단 높이 165 mm](rise_165.png) | planning | N/A | N/A | max_foot_ik_error_m 2.213606 mm (한계 2.000000 mm) @ 55.960 s |
| [단 높이 200 mm](rise_200.png) | planning | N/A | N/A | max_foot_ik_error_m 6.968600 mm (한계 2.000000 mm) @ 34.520 s |
| 발–계단 마찰 0.50 | physical | PASS | FAIL | stance_slip_m 10.000176 mm (한계 ≤ 10.000000 mm) @ 111.902 s |
| 발–계단 마찰 0.80 | physical | PASS | FAIL | stance_slip_m 10.000115 mm (한계 ≤ 10.000000 mm) @ 111.865 s |
| 밸브 저항 5 N·m | physical | FAIL | FAIL | max_base_shift_m 10.051080 mm (한계 ≤ 10.000000 mm) @ 97.820 s |
| 밸브 저항 15 N·m | physical | FAIL | FAIL | max_base_shift_m 10.003112 mm (한계 ≤ 10.000000 mm) @ 99.781 s |
| 레버 0.10 m | physical | FAIL | FAIL | pad_contact_loss_s 0.021 s (한계 ≤ 0.020 s) @ 97.758 s |
| 레버 0.14 m | physical | PASS | FAIL | stance_slip_m 10.000196 mm (한계 ≤ 10.000000 mm) @ 110.644 s |
| 패드 마찰 0.6 | physical | PASS | FAIL | stance_slip_m 10.000042 mm (한계 ≤ 10.000000 mm) @ 111.959 s |
| 패드 마찰 1.0 | physical | FAIL | FAIL | angle_deg 89.660° (한계 90.000° ± 0.250°) @ 108.851 s |
| 손가락 힘 한계 75 N | physical | FAIL | FAIL | pad_contact_loss_s 0.021 s (한계 ≤ 0.020 s) @ 97.660 s |
| 손가락 미끄럼 손실 15 N | physical | PASS | FAIL | stance_slip_m 10.000139 mm (한계 ≤ 10.000000 mm) @ 111.785 s |
| 팔 관절 한계 LIMS-EX | physical | FAIL | FAIL | requested_torque_ratio 2.006× (한계 ≤ 1.000×) @ 97.601 s |
| 물리 간격 2.5 ms | physical | FAIL | FAIL | start_angle_deg 0.394° (한계 절댓값 ≤ 0.250°) @ 97.602 s |
| 접촉 임피던스 비 10 | physical | FAIL | FAIL | stance_slip_m 10.001475 mm (한계 ≤ 10.000000 mm) @ 4.197 s |

## 판정

- `정격 조작(M1)`은 공식 `result.valve.verified` 판정을 그대로 사용한다. 별도 문자열 추정이나 부분 자세 안정성 판정을 섞지 않았다.
- 물리 행은 M1을 통과해도 N1 누적 미끄러짐 10mm 한계를 넘으면 전체 실패다. nominal도 이 규칙에 따라 실패다.
- 계획 단계에서 중단된 3개 기하 행은 물리 M1/N1에 도달하지 않았으므로 `N/A`로 표시했다.
- 60° geometry 행은 고정 변환 경로가 13.6초에 몸통–3단 0.684mm 겹침으로 계획 실패했다.
- 별도 60° 탐색은 7/156 착지까지 진행했지만 RL swing IK 2.927mm로 중단됐다. 이 진척은 geometry 행의 성공으로 대체하지 않는다.
- raw 수GB는 복제하지 않았다. `replay-manifest.json`의 원본 경로, SHA-256, 명령으로 재검증한다.
- 물리 원본은 controller source revision 2개로 나뉜다(`nominal`, `resistance_5`, `resistance_15`, `sensitivity_lever_m_0_1`, `sensitivity_lever_m_0_14`, `sensitivity_pad_mu_0_6`, `sensitivity_pad_mu_1`, `sensitivity_finger_force_limit_n_75`, `sensitivity_finger_slide_frictionloss_n_15`, `sensitivity_arm_limits_named_lims_ex_joint_limits`, `sensitivity_timestep_s_0_0025`, `sensitivity_impratio_10`; `floor_mu_050`, `floor_mu_080`). 판정기는 revision별로 분리 집계했으며 이 경계를 표에 보존했다.
- 정식 v2 계획 실패 3건과 현재 코드 재실행 3건은 planner hash가 달라도 최초 위반 구간·시각·지표·수치가 모두 일치했다.

fresh checkout 재시험(현재 코드에서 같은 refined 경로의 제어를 재시험하며, 역사적 source 일치를 주장하지 않음): [`replay.py`](../conditions-tracked/replay.py) — `python evidence/stair-corridor-20261121/conditions-tracked/replay.py all --run-root .local/t4-conditions-refined --walk evidence/stair-corridor-20261121/refined/walk50.npz --evidence-root evidence/stair-corridor-20261121/conditions`

[구조화 표](table.json) · [고정 protocol](frozen-protocol.json) · [작은 재현 장면·결과](reproduction.json) · [재현 manifest](replay-manifest.json) · [무결성 검사](verification.json) · [최초 실패 그림](first-failures.svg)
