# RBQ-10 계단에서 두 패드로 밸브 잠그기

50°·단 높이 190mm 계단에서 RBQ-10과 RB1이 바닥에서 출발해 패드 두 개로 10N·m 밸브를 돌렸다. 기준 시행의 최고 각도는 90.063°였다. 97.625초에 아래 패드가 접촉 유지 기준을 처음 벗어났고, 유지와 해제 뒤에도 각도 기준을 벗어났다. 아래 결과는 MuJoCo 4.0 CPU 접촉 시뮬레이션에서 측정했다. [기준 시행](../evidence/stair-mission-20261121/conditions/physical-b/nominal/through-task/result.json) · [첫 실패 확대 영상](../evidence/stair-mission-20261121/conditions/physical-b/nominal/through-task/pad-loss.mp4)

## 파지와 회전

작업 자세에서 두 앞발은 5단, 두 뒷발은 3단에 놓였다. 레버 길이는 0.12m, 바닥 마찰계수는 0.6, 패드 마찰계수는 0.8로 두었다. 손가락은 100N 구동기 하나에 연동했다. 힌지는 수동이며 각도와 접촉력은 물리 스텝마다 기록했다. 패드와 레버 이외의 기체 부위도 충돌한다. [고정 조건과 입력 출처](../evidence/stair-mission-20261121/protocol.json) · [모델 구성](../src/go2_wall/stair_valve.py)

- **저부하** 시험에서 1N·m 저항을 받으며 20.422° 회전했다. 두 패드는 0.360초 연속 각각 1N 이상을 유지했고, 레버 길이 방향의 미끄러짐은 최대 0.388mm였다. 열린 손 대조군에서는 한쪽 접촉으로 38.35° 움직였고 양패드 파지 시간은 0초였다. [양성·음성 원시 기록과 판정](../evidence/stair-mission-20261121/low-grip/results.json)
- **정격** 시험에서 5~85°를 5°씩 나눈 16개 구간 전부에 양패드로 저항을 이긴 표본이 있다. 이 조건에 해당하는 1,281개 표본의 패드 전달 토크는 9.99985~10.00027N·m, 접선 방향 합력은 80.93~84.83N이었다. 접선력은 두 패드가 레버에 가한 힘 벡터를 접선 방향으로 투영해 계산했다. 동일한 장면을 별도 프로세스에서 재생해 종전 계측과 공통인 원시 배열 39개가 모두 일치하는지 확인했다. [토크·접선력·접촉 위치](../evidence/stair-mission-20261121/conditions/physical-b/nominal/through-task/raw-check.json) · [두 재생의 원시 배열 대조](../evidence/stair-mission-20261121/conditions/physical-b/nominal/through-task/matched-five-ms.json)
- **첫 접촉 이탈과 해제**를 원시 기록에서 다시 판정했다. 97.600초의 위·아래 패드 법선력은 94.66N과 15.43N이었다. 아래 패드는 97.605초부터 145ms 연속 1N 미만이었다. 97.625초에 허용치 20ms를 처음 넘었다. 5초 유지 시작 시 밸브각은 88.997°였다. 113.605초부터 손을 놓았고, 두 패드가 모두 5mm 이상 떨어진 115.175초에는 87.095°, 기록이 끝난 126.50초에는 69.409°였다. [25,300스텝 재판정](../evidence/stair-mission-20261121/conditions/physical-a/nominal/through-task/raw-check.json) · [하중과 영상 시각 대조](../evidence/stair-mission-20261121/conditions/physical-b/nominal/through-task/pad-loss.verify.json)

조건표에 사용한 제어기로 저부하와 열린 손 대조도 다시 실행했다. 명령을 보낸 시각으로 단계를 구분하면 1N·m에서 양패드가 0.395초 연속 접촉했고 21.660° 회전했다. 열린 손의 양패드 파지 시간은 0초였다. 옛 단독 재생기는 물리 스텝 종료 시각으로 단계명을 붙였다. 두 기록에서 각각 경계 표본 4개의 단계명이 달라지며 저부하 통과와 대조군 실패 판정은 같다. [같은 제어기의 원시 기록](../evidence/stair-mission-20261121/conditions/physical-b/low-control/results.json) · [명령 시각 재판정](../evidence/stair-mission-20261121/conditions/physical-b/low-control/aligned-clock.json)

### 해제 뒤 각도와 물리 스텝

작업 자세에서 시작한 별도 시험은 같은 코드, 10N·m 힌지, 5ms 구동 주기로 물리 스텝만 바꿨다. 5ms와 2.5ms에서는 두 패드가 떨어진 뒤 밸브가 허용 각도를 벗어났다. 1ms에서는 손을 뗀 뒤 5.784초 동안 각도가 유지됐고 마지막 값은 90.001°였다. 회전·유지 중 패드 이탈 시간은 0초였다. 다만 유지 첫 표본이 89.613°로 허용 하한 89.75°보다 낮았고, 최대 발 이동 5.129mm도 한계 5mm를 넘었다. 이 세 시행은 모두 정격 판정에서 실패했다. [세 시간 간격의 원시 기록과 판정](../evidence/stair-mission-20261121/grip-c/results.json)

1ms에서 손가락 목표를 닫힘 접선 방향으로 0.5mm 옮긴 뒤, 바닥부터 129.500초를 연속 재생했다. 5~85° 부하 16구간을 모두 채웠고 패드 이탈은 0초였다. 두 패드가 떨어진 뒤 13.690초를 관찰했으며 마지막 각도는 90.000°였다. 회전·유지 구간의 최고 각도는 89.985°였다. 5초 유지 시작각 89.050°와 최대 발 이동 5.107mm도 기준을 벗어났다. 129,500스텝에서 전복, 구동기 포화, 힘 분배 실패·완화는 모두 0회였다. [판정과 접촉 위치](../evidence/stair-mission-20261121/floor-grip-refinement/raw-check.json) · [입력·원시 복원 정보](../evidence/stair-mission-20261121/floor-grip-refinement/inputs.json)

### 작업 자세에서 통과한 두 패드 정격 조작

앞발 5단·뒷발 3단의 작업 자세에서 회전 명령을 9초로 설정했다. 회전과 유지 중에는 지지발의 평면 이동에 따라 다리 모터 토크를 보정했다. 1ms 물리 스텝·5ms 명령 주기에서 두 번 모두 10N·m 밸브를 잠그고 5초간 90.066~90.068°를 유지했다. 최대 발 이동은 4.981mm, 몸통 이동은 4.952mm였다. 두 패드가 떨어진 뒤 5.767초에 밸브각은 90.001°였다. 두 독립 시행의 원시 파일이 바이트 단위로 같았다. 같은 명령의 5ms 물리 스텝에서는 패드 이탈이 130ms 지속했고 종료각은 35.483°였다. [입력·원시 기록·시간 간격별 판정](../evidence/stair-mission-20261121/grip-refinement/RESULTS.md)

### 잠긴 밸브 옆에서 다시 걷기

닫힌 레버 옆을 통과할 공간이 있는지 확인하려고 밸브를 처음부터 90°로 놓고 바닥에서 출발했다. 기존 보행은 100.307초에 몸통이 레버와 90.62N으로 충돌했다. 몸통을 낮추고 위치·기울기를 조정한 경로는 107.400초까지 예상 밖 접촉과 전복이 없었다. 이 구간의 최대 몸통 추종 오차는 18.87mm, 지지발 미끄러짐은 6.77mm였다. 원래 보행으로 돌아갈 때 107.412초에 추종 오차가 32.50mm로 30mm 한계를 넘었다. 따로 계획한 연장 구간도 107.270초에 추종 기준을 넘었다. [바닥 출발 우회 경로와 접촉 기록](../evidence/stair-mission-20261121/bypass/floor-route/README.md)

명목 보행의 112.02초 자세에서 시작해 뒷발 순서를 바꾼 별도 시험에서는 열린 손을 유지한 526개 계획 자세가 정적 검사를 통과했다. 같은 구간을 물리 재생하자 3.521초에 오른쪽 뒷발 지지력이 1N 아래로 내려갔고, 7.333초에 레버와 101.42N으로 충돌했다. 두 시각은 구간 시작 뒤 경과한 물리 시간이다. 바닥부터 이 시작 자세까지 연속으로 도달한 기록은 없다. [순서 변경 계획·물리 재생·독립 반복](../evidence/stair-mission-20261121/bypass/swing-order/README.md)

## 50°와 60°를 포함한 조건 비교

경사 비교는 사용자가 선택한 60° 선박형 계단에서 단 높이를 190mm로 유지했다. 각 행에서 변수 하나만 바꿨다. 동일한 계획기에서 세 형상은 기하 검사를 통과하지 못했다. 나머지 14개는 각각 새 CPU 프로세스로 바닥에서 시작했고, 모두 작업 직후까지의 연속 재생에서 이미 필수 조건을 위반했다. 이 제어기의 전체 임무 성공은 **0/17**이다. 성공·실패가 맞닿은 두 조건이 없어 전환 경계의 범위는 산출하지 않았다. [조건별 입력·최초 실패·장면 17개](../evidence/stair-mission-20261121/conditions/physical-b/condition-results.json)

| 주 조건 | 첫 위반 시각 | 측정값과 판정 기준 |
|---|---:|---|
| 기준 50°·190mm·10N·m | 97.625초 | 아래 패드 하중 1N 미만이 25ms 지속. 허용 20ms |
| 60°·190mm | 13.600초 | 계획 자세의 몸통이 3단에 0.684mm 겹침. 허용 0.10mm |
| 50°·165mm | 55.960초 | 오른쪽 뒷발 역기구학 오차 2.214mm. 허용 2mm |
| 50°·200mm | 34.520초 | 왼쪽 뒷발 역기구학 오차 6.969mm. 허용 2mm |
| 바닥 마찰 0.5 / 0.8 | 두 조건 모두 97.625초 | 패드 접촉 끊김 25ms. 허용 20ms |
| 밸브 저항 5N·m | 97.860초 | 몸통 이동 10.160mm. 허용 10mm |
| 밸브 저항 15N·m | 97.600초 | 양패드 하중 연속 유지 95ms. 최소 200ms |

| 민감도 조건 | 첫 위반 시각 | 측정값과 판정 기준 |
|---|---:|---|
| 레버 0.10m | 97.600초 | 양패드 하중 연속 유지 135ms. 최소 200ms |
| 레버 0.14m | 108.605초 | 유지 구간 시작각 89.366°. 허용 89.75~90.25° |
| 패드 마찰 0.6 / 1.0 | 두 조건 모두 97.625초 | 패드 접촉 끊김 25ms. 허용 20ms |
| 손가락 구동력 상한 75N | 97.600초 | 양패드 하중 연속 유지 160ms. 최소 200ms |
| 손가락 슬라이드 마찰 손실 각 15N | 97.625초 | 패드 접촉 끊김 25ms. 허용 20ms |
| LIMS-EX 팔 축별 한계 | 97.605초 | 요청 토크가 적용한 모델 한계의 216.08%. 허용 100% |
| 물리 스텝 2.5ms | 97.6025초 | 조작 시작각 0.275°. 허용 ±0.25° |
| 접촉 솔버 마찰 임피던스 비 10 | 4.195초 | 추정 지지발 미끄러짐 10.0023mm. 허용 10mm |

기준 물리 스텝은 5ms다. 2.5ms 시험에서도 18축과 손가락의 명령은 5ms 동안 유지했다. 시계열에서 두 명령 갱신 사이의 값이 같은지 검사했다. RB1 축별 한계와 패드 마찰계수에는 모델 가정이 들어가며, 60° 결과는 이번에 고정한 보행 경로 생성 규칙에 대한 판정이다. [시간 간격 재판정](../evidence/stair-mission-20261121/conditions/physical-b/sensitivity_timestep_s_0_0025/through-task/raw-check.json) · [모델 한계 출처](valve-capacity.md)

물리 스텝이 5ms인 13개 조건은 계측 코드를 바꾸기 전후 두 프로세스에서 공통 원시 배열이 모두 일치했다. 2.5ms 물리 스텝에서 구동기까지 2.5ms마다 갱신한 예비 시행은 시작각이 0.373°였다. 조건표에는 5ms 동안 명령을 유지해 얻은 0.275°를 사용했다. [13조건 원시 대조와 제어 주기 영향](../evidence/stair-mission-20261121/conditions/physical-b/fixed-rate-crosscheck.json)

## 재현

보행 계획 원본 커밋은 `25117a003b785a0358ae77eaf2dd61628edf6d84`이고, 정격 조건표의 물리 재생 원본은 `874f3bee820322502f0025180c4f279308d353c0`이다. 보행 계획 10개 파일과 재생 11개 파일의 SHA-256을 시행 매니페스트와 대조했다. 아래 명령은 각 커밋의 체크아웃에서 실행한다. 먼저 자산을 준비하고 계획 원본에서 참조 경로를 생성한 뒤, 물리 재생 원본에서 같은 경로를 읽는다. 출력 경로는 새 이름을 사용한다. [체크아웃과 조건별 정확한 인자](../evidence/stair-mission-20261121/conditions/physical-b/inputs.json)

```powershell
cd "$HOME/go2-wall-reach-lab"
.venv/Scripts/python tools/fetch_assets.py
.venv/Scripts/python tools/stair_mission_route.py "$env:TEMP/rbq-walk50.npz"
.venv/Scripts/python tools/replay_stair_mission.py "$env:TEMP/rbq-rated-nominal" --walk "$env:TEMP/rbq-walk50.npz" --case nominal --extent through-task --capture-loads
.venv/Scripts/python tools/verify_stair_replay.py "$env:TEMP/rbq-rated-nominal" "$env:TEMP/rbq-rated-check.json"
```

전체 왕복 재생은 별도 체크아웃에 고정한다. `e835c8b`에는 누적 시간 반올림으로 빠지던 마지막 5ms 물리 스텝이 반영돼 있다. 다음 명령은 같은 계획·저부하 원본으로 두 프로세스를 차례로 시작하고 마지막 예정 착지까지 대조한다. 계획 파일을 생성한 커밋은 `25117a0`이다.

```powershell
cd "$HOME/go2-wall-reach-lab"
$repo = (Get-Location).Path
$suite = Join-Path $repo 'evidence/stair-mission-20261121'
$trial = Join-Path $env:TEMP ('rbq-full-' + [guid]::NewGuid())
$source = Join-Path $trial 'source'
$python = Join-Path $repo '.venv/Scripts/python.exe'
New-Item -ItemType Directory -Path $trial | Out-Null
git worktree add --detach $source e835c8b8406ee4e76085d94a98ac620e2c22ac7b
Copy-Item -LiteralPath "$repo/.assets" -Destination "$source/.assets" -Recurse
$env:PYTHONPATH = "$source/src"
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$env:CUDA_VISIBLE_DEVICES = '-1'
foreach ($run in 'first','repeat') {
    & $python "$source/tools/replay_stair_mission.py" "$trial/$run" --walk "$suite/full/walk50.npz" --case nominal --extent full --capture-loads --low-run "$suite/conditions/physical-b/low-control/frozen-grip-loaded.json.gz"
    if ($LASTEXITCODE -ne 0) { throw "재생 실패 $run" }
}
$env:PYTHONPATH = "$repo/src"
foreach ($run in 'first','repeat') {
    & $python tools/verify_stair_replay.py "$trial/$run" "$trial/$run-check.json" --require-full-endpoint
    if ($LASTEXITCODE -ne 0) { throw "검증 실패 $run" }
}
& $python tools/compare_stair_replays.py "$trial/first" "$trial/repeat" "$trial/comparison.json"
```
