# RL local-repair short-control evidence

이 폴더는 원래 `walk50.npz`에 물리적인 RL 재디딤과 조작 후 RL 접선 복원을 더한 단기 through-task 검증 근거다. 제품 CLI 재생과 독립 scratch 재생이 같은 원시 SHA를 만들었다.

## 재생 조건

- 원본 보행: `evidence/stair-mission-20261121/full/walk50.npz`
- 원본 보행 SHA-256: `0cc3e6a9e4dd1611dbc95a566e832c367c65d87846c26af80803a9152f7f7dac`
- control profile: `rl-mid-replant-k3075-v1`
- 물리/구동 주기: `1 ms / 5 ms`
- RL 재디딤: 원시각 78.8초 RR 착지 뒤 `unload 0.4 s -> same-tread swing 2.0 s -> load 0.4 s`
- 조작 후 RL 복원: `K=3075 N/m`, `[116.65, 129.4] s`
- 조작 중 네 발 복원: `K=2500 N/m`
- 종단 과행정/턱 편향: `1.3 deg / 0.5 mm`
- corridor feedback: 꺼짐. 아래 CLI에 `--corridor-feedback`을 넣지 않는다.
- 외력, 상태 재설정, 센서/미끄럼 채널 수정: 없음

## 정상 제품 CLI

PowerShell에서 저장소 루트로 이동한 뒤 존재하지 않는 출력 경로를 지정한다.

```powershell
cd $HOME\go2-wall-reach-lab
$env:OMP_NUM_THREADS='1'
$env:OPENBLAS_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
$env:NUMEXPR_NUM_THREADS='1'
.\.venv\Scripts\python.exe tools\replay_stair_mission.py <새-출력-경로> `
  --walk evidence\stair-mission-20261121\full\walk50.npz `
  --extent through-task `
  --control-profile rl-mid-replant-k3075-v1
```

control profile이 `timestep=0.001`, `motion_seconds=9.0`, `jaw_load_bias_m=0.0005`, `stance_spring_gain_n_per_m=2500`, `extra_settle_seconds=0`, `terminal_overtravel_deg=1.3`을 고정한다.

## 이득 비교

모든 행은 같은 1.3도 과행정, 같은 물리 재디딤, 같은 `[116.65,129.4] s` 제어 창을 사용했다.

| RL K (N/m) | valve | walking | FL / FR / RL / RR 최대 누적 미끄럼 (mm) | 최초 위반 | 원시 SHA-256 |
| ---: | --- | --- | --- | --- | --- |
| 600 | true | false | 9.191 / 8.038 / 11.282 / 9.667 | RL, 122.840초 | `03a7f4b8f8307407ca4f705868237f981f4fca18e3aba72d277ddaadb5c6d5d6` |
| 3000 | true | false | 9.186 / 9.176 / 10.001 / 8.970 | RL, 127.765초 | `855284c0c656fa9f4957e090f99492d04d1778761d5173474f20903630a00635` |
| 3075 | true | true | 9.174 / 9.579 / 9.968 / 8.928 | 없음 | `b39bd2e9a55501a3ee225595c89bd6ba4e506443fa04ed8717d687beffb11d73` |
| 3300 | true | false | 9.172 / 10.451 / 9.944 / 8.794 | FR, 130.377초 | `ca7dd8701ee06096be6cf7ee891ee3a9550f24ed086e83d05b0567ce9c6d7059` |

K=3075에서 밸브 최대각은 `90.0680474769 deg`, 5초 유지 시간은 `5.00000000002 s`, 최대 발 이동은 `4.945431 mm`, 패드 이탈은 0이었다. 포화, QP 실패/이완, 낙상, 상태 쓰기, 외력도 0이었다.

## 독립 반복과 제품 CLI 대조

- scratch 1차: `k3075-result.json`
- scratch 새 프로세스 반복: `k3075-repeat-result.json`
- 제품 CLI: `product-cli-result.json`, `product-cli-scene.json`
- 세 실행의 `mission.npz` SHA-256: `b39bd2e9a55501a3ee225595c89bd6ba4e506443fa04ed8717d687beffb11d73`
- scratch 두 결과 JSON은 바이트가 같았다.
- 제품 CLI도 같은 원시를 만들었고 `valve.verified=true`, `walking.verified=true`였다.

제품 profile은 물리 RL 재접촉을 착지 배열에도 넣어 through-task `landings_evaluated=20`을 기록했다. scratch는 물리 트랙만 splice하고 착지 배열에는 넣지 않아 `landings_evaluated=19`였다. 원시 물리는 같고 판정 목록만 다르다. full 경로에서는 보조 RL 착지를 기존 공식 156개와 구분해 집계해야 하며, 157번째 공식 진척으로 오인하면 안 된다.

## 실제 RL 비접촉·재접촉 근거

원시 `foot_normal_force_n[:, RL]`을 1 N 임계로 10개 연속 샘플 확인했다.

- 재디딤 전 78.799초: RL normal `66.741 N`
- 비접촉 시작 79.205초: RL normal `0 N`
- 재접촉 시작 81.221초: RL normal `1.888 N`, 이후 10 ms 이상 1 N 초과
- 81.600초 load 뒤: RL normal `46.600 N`
- 연속 비접촉 구간: `2.016 s`
- 78.799→81.600초 RL 중심 XY 변화: `[-9.491, -1.980] mm`

따라서 이 local repair는 라벨만 추가한 것이 아니라 실제 비접촉과 재접촉을 포함한다.

## 원시 3조각과 복원

`raw-parts/`의 세 파일은 각각 48 MiB보다 작다.

| 파일 | bytes | SHA-256 |
| --- | ---: | --- |
| `mission.npz.part01` | 35,459,433 | `447ba1aa6a8d25bce0a0f9d72256fd56a02a9492a78f3b458ea8f377fca87d1d` |
| `mission.npz.part02` | 35,459,433 | `6168c3ef2915758e9b382a9964706829c4d91ced0ba8fe747a5d6949e154481b` |
| `mission.npz.part03` | 35,459,433 | `84f87a91c2932479829e8beca1ba352042b8304680b1a9e6fe7e98b97ec21134` |

순서대로 이어 붙인 길이는 `106,378,299 bytes`, SHA-256은 `b39bd2e9a55501a3ee225595c89bd6ba4e506443fa04ed8717d687beffb11d73`다.

```powershell
$parts = Get-ChildItem .\raw-parts\mission.npz.part* | Sort-Object Name
$output = [System.IO.File]::Create((Join-Path $PWD 'mission.npz'))
try {
  foreach ($part in $parts) {
    $input = [System.IO.File]::OpenRead($part.FullName)
    try { $input.CopyTo($output) } finally { $input.Dispose() }
  }
} finally {
  $output.Dispose()
}
Get-FileHash -Algorithm SHA256 .\mission.npz
```

복원 명령은 이 README가 있는 폴더에서 실행한다. 기존 `mission.npz`가 있으면 덮어쓰므로 새 빈 폴더에서 실행하거나 출력 파일이 없는지 먼저 확인한다.

## 제품 소스 지문

- `tools/stair_mission_control_profile.py`: `d4a74d5e312b588ad04746e7dc0069be55f3b52630d77f3934c294ee33956fcc`
- `tools/replay_stair_mission.py`: `05692bb03241c9adfcdb0b4ff28401f103837e255951d5fcf51789dc5c1bf248`
- `src/go2_wall/transition.py`: `76dc76ab336f9710543a225b79b3411e5562e91271f5e9c3ad0b730d879a4555`
- `apply_replant` LF 소스: `3edced7a592966b091070e83468cf8308a2caeef9cd2319d31e47b67d817400a`
- `replant_landings` LF 소스: `3babe7ef96e214b4c31c4091c7598d05bdcbe9455845e9d4bfb4607fecbbbdf0`

## 측정 범위와 원복 전제

- 이 근거는 바닥 출발부터 조작과 다음 실제 착지까지의 `through-task` 범위다. 전체 156개 이정표 장기 재생을 대신하지 않는다.
- 원본 `walk50.npz`는 수정하지 않는다. profile을 지정하지 않으면 재디딤과 후속 K3075가 없는 원래 경로다.
- 비교 원복은 같은 원본 walk와 같은 물성에서 `--control-profile`만 제거해 수행한다. 이때 profile이 고정하던 1 ms, 9초, 0.5 mm, K2500, 1.3도 값도 함께 제거되므로 비교 조건을 별도로 기록해야 한다.
- 5 ms 구동 주기는 검증됐지만 5 ms 물리 스텝의 같은 통합 profile은 이 근거 범위에 없다.
