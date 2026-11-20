# 50°·19cm 계단의 발 이동과 지지

8판의 목표 계단 재생은 발판에 발을 디딘 뒤 몸통을 올리는 구간에서 끝났다. 이번에는 같은 형상에서 RBQ-10+RB1의 몸통 자세와 발 이동을 각각 계산하고, 연결된 일부 동작을 접촉 물리로 재생했다. [8판과 진입 비교](stair-v8-training.md)

## 자세 계획기 수정

Windows의 `spawn` 작업자에서 RBQ-10 선택이 사라지는 것을 재현했다. 요청한 RBQ-10 대신 기본 Go2+D1이 로드돼 모델 질량은 17.87kg, 다리 관절 한계는 23.7·23.7·45.43N·m로 들어갔다. 작업자 초기화에 기체 선택을 전달하고 그 기체의 토크 한계를 로드한다. 수정 후 같은 확인에서 RBQ-10+RB1의 48.95kg, 다리 관절 한계 100·100·150N·m, RB1 접기 자세가 확인됐다. [작업자 초기화](../src/go2_wall/stairs.py), [Windows 방식 회귀 검사](../tests/test_rbq.py)

## 정적 자세와 발 이동 판정

발판 깊이 127mm, 폭 610mm, 단 높이 190mm, 경사 50°인 열린 계단이다. 발판과 바닥 표면의 마찰은 0.6이며 정적 탐색은 그 70%를 사용했다. 발 이외 부위 30mm 여유와 체중 10% 수평 외란에서의 정적 평형을 확인했다. 발 이동은 가능한 중간 자세를 고른 뒤 몸통 이동과 발을 드는 구간을 20ms 간격으로 대조했다. [정적 탐색 코드](../tools/probe_stair_transfer.py)

| 시작 발 위치 | 정적 자세 수 | 몸통 원점이 첫 계단 경계를 지난 자세 |
|---|---:|---:|
| 네 발 바닥 | 4,171 | 0 |
| 앞발 1단, 뒷발 바닥 | 6,961 | 189 |
| 앞발 3단, 뒷발 1단 | 2,948 | 2,948 |

## 접촉 물리 재생

발 이동을 하나씩 재생할 때 같은 레인보우 모델, 5ms 물리 스텝, 10ms 제어·접촉 기록을 사용한다. 움직이는 발과 지지하는 발의 실제 하중을 발판별로 구한다. 각 시험은 표에 명시한 발 배치에서 시작한다. T1 판정은 출발면부터 상부 도달, 회전, 하강, 네 발 정지 복귀까지 연속으로 연결해야 성립한다. [접촉 재생 코드](../tools/replay_stair_transfer.py), [T1 기준](../PLAN.md)

| 이동 | 시작 지지 | 목표 지지 확인 | 실제 최대 토크 / 한계 | 포화 |
|---|---|---|---:|---:|
| 앞왼발 바닥에서 1단 | 네 발 바닥, 몸통 수평 | 네 발 하중 확인 | 0.301 | 0 |
| 앞왼발 1단에서 2단 | 앞발 1단, 뒷발 바닥 | 네 발 하중 확인 | 0.238 | 0 |
| 뒷왼발 1단에서 2단 | 앞발 3단, 뒷발 1단 | 네 발 하중 확인 | 0.418 | 0 |

각 재생은 4.5초이며 전복과 몸통·팔의 예상 밖 접촉이 기록되지 않았다. 끝 0.3초 동안 예정한 네 지지면에 각 발이 1N 이상의 수직 하중을 실었다. 바닥에서 첫 단으로 옮긴 앞왼발은 마지막 표본에서 38.5N을 실었고 최대 지지 미끄러짐 추정치는 1.14mm였다. 앞왼발을 1단에서 2단으로 옮긴 시행의 최대 지지 미끄러짐 추정치는 11.0mm로 기존 벽 왕복 검사 한계 10mm를 넘었다. [첫 단 물리 재생](../evidence/t1-stair-posture-20261120/floor-first.json), [앞왼발 1→2단](../evidence/t1-stair-posture-20261120/front-second.json), [뒷왼발 1→2단](../evidence/t1-stair-posture-20261120/rear-next.json)

첫 단의 최초 정적 연결 후보는 제어 목표를 만드는 과정에서 몸통 이동의 16% 지점에 끊겼다. 몸통 수평인 바닥 자세에서 시작하고 자세·하중 인계까지 샘플링할 수 있는 연결을 선택해 재생했다. 나머지 두 발 이동은 각자의 초기 자세에서 시행했다. 재생 결과의 `controller_metrics.passed`는 모든 발에 바닥 복귀를 요구하는 기존 검사값이다. 발판별 시작·종료 하중은 별도로 기록했다. [첫 탐색](../evidence/t1-stair-posture-20261120/poses.json), [연결된 자세 샘플](../evidence/t1-stair-posture-20261120/poses-continuous.json), [뒷왼발 2단 장면](../evidence/t1-stair-posture-20261120/rear-left-tread2-contacts.png)

## 두 앞발을 연속해서 첫 단에 올리기

첫 발판 시작보다 몸통 X가 0.405m 뒤인 수평 자세에서 시작했다. 앞왼발 이동의 끝 몸통 자세와 발 배치에서 앞오른발의 이동을 계획했다. 중간 지지 자세 3,695개 중 몸통 거리 기준으로 고른 36개를 연결해 제어 목표로 만들 수 있는 후보 6개를 찾았다. 첫 후보를 두 발 이동이 이어지는 8.6초의 한 재생으로 검증했다. [연속 재생 코드](../tools/replay_stair_entry.py), [세 시점의 발 하중 결과](../evidence/t1-stair-posture-20261120/front-pair.json)

네 발 바닥에서 시작해 앞왼발만 1단에 지지한 다음 두 앞발 모두 1단을 지지했다. 마지막 하중은 앞왼발 52.0N, 앞오른발 66.9N이었다. 마지막 몸통 원점은 계단 시작보다 0.442m 뒤에 있었다. 최대 토크는 한계의 30.7%, 지지 미끄러짐 추정치는 최대 2.23mm였다. 두 앞발의 순간 최대 마찰 사용률은 1.0이었다. 전복, 토크 포화, 예상 밖 접촉이 기록되지 않았다. [연속 재생 마지막 장면](../evidence/t1-stair-posture-20261120/front-pair-tread1.png)

앞발이 1단에 있을 때 뒷왼발을 바닥에서 1단으로 옮기는 자세는 중간 지지 조건에서 1,369개였고, 이 탐색의 시작 3개·스윙 후보 12개 범위에서는 이어지는 경로를 찾지 못했다. 계단 중간에서 뒷발 2단과 앞발 4단을 기준으로 네 다리를 모두 한 단씩 올리는 시험도 `RL, RR, FL, FR` 순서의 연결을 찾지 못했다. 시작 자세 2,869개와 스윙 자세 614·30·11·891개에서 기존 후보 제한 60개와 분기 3개를 사용했다. T1의 다음 구간은 두 앞발 지지에서 뒷발을 올리고, 계단의 반복 보행으로 연결하는 것이다. [입구 후보](../evidence/t1-stair-posture-20261120/poses-continuous.json), [계단 중간 한 주기](../evidence/t1-stair-posture-20261120/cycle-gap2.json)

## 재현

```powershell
Set-Location "$HOME/go2-wall-reach-lab"
$py = '.venv/Scripts/python.exe'
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$run = 'evidence/t1-stair-posture-repeat'
& $py tools/probe_stair_transfer.py "$run/poses.json" --workers 8
& $py tools/replay_stair_transfer.py "$run/poses.json" "$run/floor-first.json"
& $py tools/replay_stair_transfer.py "$run/poses.json" "$run/front-second.json" --move front_left_1_to_2
& $py tools/replay_stair_transfer.py "$run/poses.json" "$run/rear-next.json" --move rear_left_1_to_2
& $py tools/replay_stair_entry.py "$run/poses.json" "$run/front-pair.json" --workers 8
```

보존된 개별 1→2단 시행을 대조할 때는 `evidence/t1-stair-posture-20261120/poses.json`을 입력으로 사용한다. 보존된 바닥 시작 및 앞발 연속 시행의 입력은 `evidence/t1-stair-posture-20261120/poses-continuous.json`이다.

계단 중간 반복 보행을 재현할 때는 별도 Python 파일의 `if __name__ == '__main__':` 블록에서 `go2_wall.stairs.ARM`을 `rb1`로 지정한 뒤 `plan_cycle(50.0, 0.19, 2)`를 호출한다.
