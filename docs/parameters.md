# D1 제원 근거

값의 정본은 `configs/d1_parameters.json`이고, 이 문서는 추정 방법과 판단 이유를 설명한다.

## 등급

| 등급 | 뜻 | 쓰는 방식 |
|---|---|---|
| `official` | 제조사 페이지 값 | 그대로 쓴다 |
| `public_model` | 제3자 공개 모델 값 | 공식값과 대조한 뒤 쓴다 |
| `derived` | 위 값에서 계산한 값 | 계산 코드로 재현한다 |
| `assumption` | 근거 없이 고른 값 | 민감도 비교 후 결과로 쓴다 |

## 공개 자료의 불일치

| 항목 | 공식 | 공개 URDF | OSU 설정 |
|---|---|---|---|
| 총질량 | 2.37kg | 0.881kg | 없음 |
| 어깨 토크 한계 | 없음 | 3.33Nm | 4.9Nm |
| 손목 토크 한계 | 없음 | 1.67Nm | 4.9Nm |
| 도달 거리, 그리퍼 제외 | 550mm | 554mm | 없음 |
| 도달 거리, 그리퍼 포함 | 670mm | 682mm | 없음 |

운동학은 공식 도달 거리와 맞으므로 URDF를 그대로 쓴다. 질량은 공식값에 맞게 보정한다.

## 질량 분포

URDF가 빠뜨린 1.489kg의 위치는 공개 자료로 알 수 없다. 두 경우로 범위를 잡는다.

| 경우 | 방법 | 의미 |
|---|---|---|
| `scaled` | 모든 링크의 질량과 관성을 2.690배 | URDF의 분포가 맞다고 본다 |
| `servo_lumped` | 빠진 질량을 서보 7개에 균등 분배해 관절 위치에 추가 | 빠진 질량이 구동기라고 본다 |

`servo_lumped`의 관성은 평행축 정리로 합성하고, 삼각 부등식을 테스트로 확인한다.

## 관절 토크 하한

공식 자료에 관절 토크가 없다. 대신 제품이 정격 가반 500g을 들 수 있어야 한다는 조건을 쓴다.

1. 팔을 수평으로 곧게 뻗는다(`J2=+90°`, `J3=-90°`).
2. 그리퍼 중간점에 500g을 둔다.
3. 두 질량 분포에서 관절별 중력 토크를 계산해 큰 값을 고른다.
4. URDF의 두 토크 등급(J1~J3, J4~J6)으로 묶어 등급별 최댓값을 하한으로 쓴다.

재현: `python -m go2_wall.d1_estimate`

| 등급 | 하한 | URDF 값 | OSU 값 |
|---|---|---|---|
| J1~J3 | 9.97Nm | 3.33Nm | 4.9Nm |
| J4~J6 | 1.55Nm | 1.67Nm | 4.9Nm |

손목은 URDF 값과 하한이 비슷하다. 어깨는 공개값이 공식 제원의 500g 유지에 필요한 토크보다 작다.

이 하한은 "500g을 완전히 뻗은 자세에서 든다"는 해석에 의존한다. 제조사가 다른 자세를 기준으로 정격을 정했다면 실제 필요 토크는 더 낮을 수 있다. 그래서 결과는 세 한계(`derived`, `urdf`, `osu`)로 모두 판정한다.

## 장착 위치

공식 도면을 찾지 못했다. 공개 결합 모델 `go2d1.urdf`의 몸통 원점 위 55mm를 쓴다.

## 하드웨어 참고

Caltech 보고서는 D1의 제어 주기를 Unitree 답변 기준 10Hz로 적었고, 시험한 장비가 명령을 안정적으로 따르지 못해 결함으로 결론지었다. 시뮬레이션의 팔 응답을 실물 성능으로 해석하지 않는다.

## 출처

- Unitree D1-T: https://unitree.com/D1-T
- 공개 URDF: https://github.com/JeewanthaSadaruwan/unitree-D1-550-Robot-ARM
- OSU 설정: https://github.com/osudrl/Decentralized-Pinch-Lift-Move
- 공개 결합 모델: https://github.com/nayon007/Loco-Manipulation-with-RL-for-Go2-D1-Robot
- Caltech 보고서: https://eloisezeng.people.caltech.edu/documents/32338/2025_SURF_Final_Report.pdf
