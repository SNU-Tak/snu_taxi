# SNU Taxi

서울대학교 상부·하부 공대 캠퍼스를 오가는 자율주행 택시 팀 프로젝트(SNU-TAK)의
메인 저장소입니다. 프로젝트 개요, 문서, 저장소 목록을 여기서 관리합니다.

## 목표

- **환경**: CARLA 맵 `snu_eng_upper`, 차량 `vehicle.snu.zoox`
  (3.63 × 1.90 m, 축거 2.5 m, 앞·뒤 바퀴 각 ±30° 4륜 조향)
- **입력 가정**: 자차 위치는 시뮬레이터 GT, 주변 객체는 구조화된 상태(위치·크기·속도)
- **정책**: PlanT 2.0 형태의 object-centric encoder를 flow-matching 행동복제(BC)로
  초기화한 뒤, 같은 정책을 PolicyFlow PPO로 closed-loop 개선
- **출력**: 종방향 가속도와 곡률 (a, κ), 5 Hz. 저수준 제어기가 페달·조향으로 변환
- **판정 기준**: 무작위 출발–목표 경로의 strict full-route success **≥ 90.6%**
  (경로 길이 L에 대해 제한 시간 T_max = 0.36·L s)

자세한 내용은 [design doc v1](docs/design_doc_v1.pdf)에 있습니다.

## 저장소

| 저장소 | 내용 | 상태 |
|---|---|---|
| `snu_taxi` (이 저장소) | 프로젝트 개요, design doc, 발표 자료 | 사용 중 |
| `SNU_Tak` | 주행 정책 학습 (PlanT 2.0 데이터, GPU 배치 시뮬레이터, BC → RL) | organization으로 이전 예정 |
| [`snu_taxi_rl_planner`](https://github.com/SNU-Tak/snu_taxi_rl_planner) | RL baseline: 학습 정책 체크포인트를 CARLA 스택에서 돌리는 ROS 노드 (`planner:=rl`) | 사용 중 |
| 시뮬레이션 스택 (ROS 2 Humble) | CARLA bringup, 전역 경로(lane graph), baseline planner, 제어 | 정리 후 업로드 예정 |

## 시스템 구성

```
CARLA (snu_eng_upper)
  └─ ROS bridge ─┬─ GT localization  → /localization/<ego>/odometry
                 ├─ 객체 검출·추적    → 구조화된 주변 객체
                 └─ 전역 경로 계획    → lane 중심선 경로
                                         │
                    local planner (launch 인자 planner:=baseline | rl)
                      ├─ baseline: 샘플링 기반 후보 경로 + 추종 제어
                      └─ rl: 학습 정책 (a, κ) @ 5 Hz
                                         │
                    저수준 제어 (a → 페달, κ → 앞·뒤 조향) → CARLA
```

- **baseline planner**: 차선 중심선을 따라 횡방향 후보 경로를 Bezier / B-spline으로
  만들고, Stanley(횡방향) + PID(종방향)로 추종합니다. Python으로 새로 구현합니다.
- **RL planner**: `SNU_Tak`에서 학습한 정책을 ROS 노드로 감싸 같은 입력·출력
  규약으로 연결합니다.

## 일정

1. 일부 구현 후 7분 발표
2. design doc v2 (발표 피드백 반영)
3. final

