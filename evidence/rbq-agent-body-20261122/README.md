# 50° 선박형 계단에서의 밸브 개방과 RL 에이전트 평가

## 시험 조건

RBQ-10과 RB1이 높이 190mm의 계단을 오른다. 앞발은 5단, 뒷발은 3단에 있어야 한다. 네 발 각각이 해당 단에 1N 이상의 수직 하중을 연속 0.5초 전달한 첫 구간을 작업 자세 도달로 판정했다. 전체 임무는 보행 중 18회 착지, 10N·m의 수동 힌지를 두 패드로 90±0.25°까지 돌려 5초 유지, 손을 놓고 열린 밸브 앞에서 추가 5초 정지를 모두 요구한다. 보행 중 재질 미끄러짐 10mm와 조작 중 발 중심 이동 5mm 제한도 적용했다. [사전 고정한 조건과 판정 기준](protocol.json)

| 시행 환경 | 시작 자세와 제어 | 해석 범위 |
|---|---|---|
| 체크포인트 9100의 원래 보행 환경 | 계단 1.10m 앞, 동결한 PPO의 50Hz 위치 명령, 19.96초 | 원래 학습된 보행과 실제 지지 접촉. 팔이 고정된 모델 |
| 팔과 밸브가 움직이는 전체 임무 환경 | 계단 0.405m 앞에 선 바닥 자세, 물리 1ms, 모터 5ms, 최대 127.75초 | 같은 출발점에서 무개입 PPO·고정 감속·위상 변경·시범·접촉 보조의 발판 도달과 밸브 개방 |

각 환경 안에서는 모든 제어기에 동일한 횡위치·방향·관절 교란을 적용했다. 두 환경의 시작 자세와 모터 모델이 달라 성공률을 환경 사이에서 빼지 않았다. 전체 임무 환경의 PPO는 실제 측정 상태에서 입력 234개를 계산하고 이름이 일치하는 모터에 학습 당시의 위치 서보 이득을 적용한다. 접촉 보조에는 이전 성공 시범의 몸통·발 궤적과 모터 토크를 제공했다. 매 제어 시점에 하중이 실린 발로 몸통 자세를 보정하고 공중에 든 발의 실제 위치를 목표에 맞춘다. 이 모드가 선택되면 다리 제어권은 시범 기반 제어기로 넘어간다. [제어 코드](../../tools/rbq_articulated_control.py) · [시행 코드](../../tools/rbq_articulated_study.py)

## 개발 중 관측한 실패

원래 보행 환경에서 기본 PPO는 개발 조건 9개 중 7번 차체 접촉으로 종료했고 지정 발판에 도달한 횟수는 0이었다. 보행 위상을 25스텝 이동한 설정은 0/9, 보행 위상과 횡방향 피드백을 함께 바꾼 설정도 0/9였다. 이 세 설정에서 보고된 불법 접촉 16건의 센서는 모두 차체 하부였다. [원래 정책의 개발 시험](frozen-ppo/README.md)

전체 임무 환경의 개발 조건 3개에서 기본 PPO·감속·위상 변경은 엄격한 임무 성공이 각각 0/3이었다. 시범 토크 재생 및 관절각 보정은 각각 1/3, 접촉 보조는 3/3이었다. 무교란 시행은 세 시범 기반 설정에서 모두 성공했다. 두 교란 시행의 접촉 보조에서는 조작 중 발 중심 이동이 각각 4.440mm, 보행 중 최대 재질 미끄러짐이 각각 9.774mm였다. [개발 시행별 기록](articulated/development.json) · [모터·접촉·밸브 재판정](articulated/development-strict.json)

첫 에이전트는 조기 종료 횟수를 원본과 다르게 인용해 검증기에서 보류됐다. 후속 구현은 모델이 고른 관측 ID에서 원래 수치를 조회하고, 선택한 개입의 개발 시행만 공개한다. 시간 제한으로 끝나지 않은 충돌 시행은 원래 저장소의 시간 제한 진단에 넣지 않았다. [첫 실행의 검증 실패](decision/attempt-invalid.json) · [후보 목록](catalog.json)

두 번째 호출은 후보를 골랐지만 해당 환경에 등록되지 않은 진단 순위를 반복해 검증에서 탈락했다. 세 번째 구현은 개입과 관측의 ID를 따로 검사했다. 실제 CPU 모델 Gemma 3 4B가 차체 하부 충돌 3건의 원본 관측을 인용해 첫 번째로 접촉 보조를 제안했다. 자동 검증기가 해당 후보의 개발 시행에서 작업 자세 3/3과 충돌 0건을 확인해 채택했다. 관측을 가린 모델도 같은 후보를 골랐고, 개발 성적이 가장 높은 제어기를 고정하는 규칙도 같은 결과였다. 이후 두 보류 집합을 열기 전에 선택과 제어 소스를 커밋했다. [두 번째 호출 원문](decision-v2/) · [세 번째 호출과 물리 검증](decision-v3/) · [동결 기록](selection-freeze.json)

## 서로 다른 16개 출발 조건에서 두 번 평가한 결과

| 같은 관절형 로봇에 적용한 제어 | 1차 작업 자세 | 1차 엄격 임무 | 2차 작업 자세 | 2차 엄격 임무 | 차체 충돌 |
|---|---:|---:|---:|---:|---:|
| 에이전트가 고른 접촉 보조 | 16/16 | 12/16 | 16/16 | 12/16 | 0/32 |
| 원래 PPO | 0/16 | 0/16 | 0/16 | 0/16 | 32/32 |
| 고정 감속 | 0/16 | 0/16 | 0/16 | 0/16 | 32/32 |
| 보행 위상 25스텝 이동 | 0/16 | 0/16 | 0/16 | 0/16 | 32/32 |
| 시범 토크와 관절각 보정 | 0/16 | 0/16 | 0/16 | 0/16 | 32/32 |
| 시범 토크 재생 | 0/16 | 0/16 | 0/16 | 0/16 | 32/32 |

각 16쌍에서 무개입·고정 감속 대비 작업 자세 도달률은 100%p, 엄격 임무 성공률은 75%p 높았다. 엄격 성공률 차이의 보수적인 95% 구간은 각 집합에서 +20.2~+94.1%p였다. 양측 정확 McNemar 검정은 각 집합에서 p=0.000488이었다. 에이전트의 선택과 개발 최고 고정 선택은 같은 제어이므로 그 둘 사이의 실측 차이는 0%p다. 접촉 보조의 다리 토크는 시범과 접촉 피드백에서 나온다. [쌍별 비교와 통계](paired-results.json)

접촉 보조 32건 모두 밸브를 열어 5초 유지하고, 손을 놓은 뒤 발판에서 추가 5초 정지했다. 완주했지만 엄격 판정에서 탈락한 8건은 모두 출발 약 19.1초에 누적 발 미끄러짐이 10mm를 넘었다. 최초 초과량은 0.021~0.636mm였다. 원래 PPO의 팔 고정 환경에서도 작업 자세 도달은 0/32였다. 이 수치는 PPO용 원래 출발점에서 따로 집계했다. [1차 물리 판정](articulated/holdout-strict.json) · [독립 재시험 판정](articulated/confirmation-strict.json) · [원래 PPO 환경](frozen-ppo/holdout.json)

## 동작 중 응력 표시

첫 보류 시행의 실제 몸통 위치·관절 속도·모터 출력을 물리 기록에서 읽어 매 영상 프레임의 하중을 다시 구했다. 차체에서는 깊이와 메시 식별자로 현재 카메라에 보이는 차체 표면을 찾고, 네 고관절과 RB1 장착부의 하중 추정값을 몸통 좌표에서 공간 보간했다. 다리와 팔의 18개 링크에는 6축 반력과 가정 단면으로 계산한 등가응력을 표시한다. 범례는 차체 0–80MPa, 다리와 팔 0–20MPa로 고정했다. 색은 파랑에서 청록·초록·노랑·빨강 순으로 변한다. 재료·벽 두께·장착판 치수를 가정했으므로 유한요소 응력장이나 실물 설계 허용치로 사용할 수 없다. [단면·색상·시점별 하중](heatmap/link-stress.json)

| 첫 평가 시행 | 보기 |
|---|---|
| 바닥 출발부터 밸브 개방·해제·정지까지 8배속 | [전체 동작](heatmap/agent-holdout.mp4) · [등반 장면](heatmap/agent-holdout.png) |
| 같은 시행에서 팔 접근부터 마지막 정지까지 2배속 | [밸브 확대](heatmap/agent-holdout-valve.mp4) |

35.201초에는 보이는 차체 14,685픽셀에서 2.17–66.00MPa, 66.241초에는 13,862픽셀에서 1.64–23.64MPa로 변했다. 두 장면 모두 원래 차체 메시의 픽셀만 사용했다. 영상·프레임별 물리 시점·자막·최종 상태를 같은 시행의 해시로 추적할 수 있다. [실제 메시 측정](heatmap/agent-holdout.surface.json) · [전체 영상과 물리 상태 대응](heatmap/agent-holdout.receipt.json) · [별도 기준 시범](heatmap/body-stress-follow.mp4)

## 재현

PowerShell에서 아래 명령은 보관한 체크포인트 9100의 CPU 번들과 원본 시범을 사용한다. 각 실행의 원시 상태는 새 디렉터리에 기록한다. 두 보류 집합의 조건 파일, 행별 해시와 엄격한 판정은 이 디렉터리에 보관한다.

보관한 시범 조각 여섯 개에서 259,115,531바이트를 복원해 첫 보류 조건의 무개입과 접촉 보조를 다시 실행했다. 두 시행 모두 전체 물리 상태 SHA-256과 엄격 판정의 측정값이 원래 실행과 일치했다. 재생성한 판정 캐시에는 입력 파일 해시 세 개가 추가되어 압축 파일의 해시가 달라진다. 계산에 쓰인 시각·구간·자세·지지발의 네 배열은 원본과 비트 단위로 일치했다. [재현 대조 기록](articulated/reproduction.json)

```powershell
Set-Location "$HOME/go2-wall-reach-lab"
$py = '.venv/Scripts/python.exe'
$e = 'evidence/rbq-agent-body-20261122'
$nom = 'evidence/stair-open-20261122/nominal'
$walk = 'evidence/stair-mission-20261121/full/walk50.npz'
$out = '.omx/reproduce-rbq-agent-body'
New-Item -ItemType Directory -Force "$out/nominal" | Out-Null
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
Copy-Item -LiteralPath "$nom/scene.json","$nom/result.json" -Destination "$out/nominal"
& $py tools/stair_trace_parts.py restore "$nom/raw-parts" "$out/nominal/mission.npz"
& $py tools/rbq_articulated_study.py prepare "$out/nominal" $walk "$out/servo.npz"
& $py tools/rbq_articulated_verdict.py prepare-reference "$nom/scene.json" "$out/nominal/mission.npz" $walk "$out/judge.npz"
$protocol = Get-Content -Raw "$e/protocol.json" | ConvertFrom-Json
foreach ($split in @('holdout','confirmation')) {
    $hash = $protocol.case_set_commitments.$split.sha256
    $cases = "$e/articulated/$split-cases.json"
    & $py tools/rbq_articulated_study.py run "$nom/scene.json" "$out/servo.npz" $cases "$out/$split.json" --bundle "$e/frozen-ppo/t1-v8-cpu-9100" --modes contact_gated_reference no_intervention phase_25 edge_slow_rule joint_reference_pd teacher_open_loop --expected-sha256 $hash --workers 4 --state-dir "$out/$split-states"
    & $py tools/score_rbq_agent_cohort.py "$nom/scene.json" "$out/judge.npz" $walk "$out/$split.json" "$out/$split-states" "$out/$split-strict.json" --workers 4
    & $py tools/triage_rbq_host_ab.py "$e/frozen-ppo" $cases "$out/$split-native.json" --candidates no_intervention phase_25 edge_slow_rule --expected-cases-sha256 $hash
}
& $py tools/verify_rbq_agent_study.py $e
```
