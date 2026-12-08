# SNU Taxi

서울대학교 상부·하부 공대 캠퍼스를 오가는 자율주행 택시 팀 프로젝트(SNU-TAK)의
메인 저장소입니다. 프로젝트 개요, 문서, 저장소 목록을 여기서 관리합니다.

## 목표

- **환경**: CARLA 맵 `snu_eng_upper`, 차량 `vehicle.snu.zoox`
  (3.63 × 1.90 m, 축거 2.5 m, 앞·뒤 바퀴 각 ±30° 역위상 4륜 조향)
- **입력 가정**: 자차 위치와 주변 객체 모두 시뮬레이터 GT
  (객체는 위치·크기·속도·클래스, tracker 없이 그대로 전달)
- **정책**: PlanT 2.0 형태의 object-centric encoder를 flow-matching 행동복제(BC)로
  초기화한 뒤, 같은 정책을 PolicyFlow PPO로 closed-loop 개선
- **자체 baseline**: 학습 정책과 비교할 규칙 기반 baseline으로 샘플링 방식의 local planner
  (`snu_taxi_sampling_planner`)를 함께 만들어, 같은 입력·출력·구동 층에서 테스트
- **출력**: 종방향 가속도와 곡률 (a, κ), 5 Hz. 공통 구동 층이 페달·조향으로 변환
- **판정 기준**: 무작위 출발–목표 경로의 strict full-route success **≥ 90.6%**
  (경로 길이 L에 대해 제한 시간 T_max = 0.36·L s)

자세한 내용은 [design doc v1](docs/design_doc_v1.pdf)에 있습니다.

## 저장소

모두 [SNU-Tak](https://github.com/SNU-Tak) organization에 있습니다.

| 저장소 | 내용 |
|---|---|
| `snu_taxi` (이 저장소) | 프로젝트 개요, design doc, 발표 자료 |
| [`SNU_Tak_RL`](https://github.com/SNU-Tak/SNU_Tak_RL) | 주행 정책 학습: PlanT 2.0 데이터, GPU 배치 시뮬레이터(minisim), BC → RL, 체크포인트 |
| [`carla_snu_taxi_project`](https://github.com/SNU-Tak/carla_snu_taxi_project) | CARLA 스택 bringup(launch·설정·RViz), 하위 제어기와 CARLA 어댑터, 워크스페이스 목록(`.repos`) (INRoL 연구실 저장소를 수정해 사용, Apache-2.0) |
| [`snu_taxi_sampling_planner`](https://github.com/SNU-Tak/snu_taxi_sampling_planner) | 규칙 기반 baseline local planner (`planner:=sampling`, 기본) |
| [`snu_taxi_rl_planner`](https://github.com/SNU-Tak/snu_taxi_rl_planner) | 학습 정책 local planner: `SNU_Tak_RL` 체크포인트를 CARLA 스택에서 실행 (`planner:=rl`) |
| [`snu_taxi_actuation`](https://github.com/SNU-Tak/snu_taxi_actuation) | 공통 구동 층: (a, κ) → 앞·뒤 조향각과 속도·가속 명령 |
| [`snu_taxi_perception`](https://github.com/SNU-Tak/snu_taxi_perception) | CARLA GT 중계: 자차 위치, 주변 객체(`/perception/objects`) |
| [`snu_taxi_offline_route`](https://github.com/SNU-Tak/snu_taxi_offline_route) | 오프라인 lane 지도와 전역 경로 계획 (INRoL 연구실 저장소를 수정해 사용, Apache-2.0) |
| [`snu_taxi_interfaces`](https://github.com/SNU-Tak/snu_taxi_interfaces) | 공유 ROS 메시지 (객체, 목표, planner 명령) |
| [`carla-ros-bridge`](https://github.com/SNU-Tak/carla-ros-bridge), [`ros-carla-msgs`](https://github.com/SNU-Tak/ros-carla-msgs) | CARLA ROS bridge와 메시지 (carla-simulator 원본에서 파생, 4륜 조향·바퀴 odometry 추가) |

워크스페이스 구성과 빌드·실행 방법은 `carla_snu_taxi_project`의 README에 있습니다.

## 시스템 구성

```
CARLA (snu_eng_upper)
  └─ ROS bridge ─┬─ GT 자차 위치        → /localization/<ego>/odometry
                 ├─ GT 주변 객체        → /perception/objects   (거리 제한 없음, 범위는 planner가 정함)
                 └─ 전역 경로 계획      → lane 중심선 경로
                                            │
                    local planner (launch 인자 planner:=sampling | rl)
                      ├─ sampling: Frenet lattice 후보 + 시간 정렬 충돌 검사 + pure pursuit
                      └─ rl: 학습 정책
                                            │  (a, κ) @ 5 Hz  — 두 planner 공통 출력
                    공통 구동 층 (actuation, 20 Hz): κ → 앞·뒤 역위상 조향각, a → 목표 속도·가속
                                            │
                    하위 제어기: 측정 페달맵으로 가속 → throttle/brake
                                            │
                    CARLA 어댑터: 조향 정규화, 명령 끊김·과속 시 제동 → CARLA
```

- **sampling planner (baseline)**: 경로 중심선을 B-spline으로 평활한 기준선 위에서
  목표 횡오프셋 17개 × 전이 길이 3개 = 51개 후보를 quintic 다항식으로 만듭니다.
  곡률·주행 가능 영역으로 거른 뒤, 주변 객체를 등속으로 예측해 시간을 맞춘 박스 충돌 검사를 하고,
  비용이 가장 낮은 후보를 고릅니다. 같은 방향 앞차는 따라가고, 오래 멈춘 차량·마주 오는 차는 피합니다.
  선택한 경로는 pure pursuit로 곡률을, 정지·앞차 envelope로 가속도를 정합니다. Python으로 작성했습니다.
- **RL planner**: `SNU_Tak_RL`에서 학습한 정책을 ROS 노드로 감싸, sampling planner와 같은 입력·출력
  규약으로 연결합니다. 앞 객체와의 TTC로 가속도만 제한하는 안전 투영이 있습니다.
- 두 planner는 같은 구동 층·하위 제어기를 거치므로, 차이는 planner에서만 나옵니다.

## 최종 보고서 재현 (2026-12-07)

보고서에 쓴 코드 버전입니다. 각 저장소를 이 커밋으로 checkout하면 같은 결과가 나옵니다.

| 저장소 | 커밋 | 쓰임 |
|---|---|---|
| `SNU_Tak_RL` (`main`) | `858fc7f` | 학습·시뮬레이터 평가, 최종 체크포인트 `checkpoints/sim_v13h/sim_v13h_rl_00300.pt` (git LFS) |
| `snu_taxi_rl_planner` (`main`) | `3914355` | 학습 정책 노드 (go 신호 포함) |
| `snu_taxi_sampling_planner` | `d09c0b4` | baseline A0 |
| `snu_taxi_actuation` | `2c82415` | 공통 구동 층 |
| `snu_taxi_eval` | `df8ff4e` | CARLA 평가 하네스와 eval set v2 (202 configs) |
| `carla_snu_taxi_project` | `5be5967` | CARLA 스택 bringup |

- **학습 정책 환경:** `SNU_Tak_RL`에서 `tools/setup_env.sh` 한 번(conda env, PolicyFlow, git LFS 체크포인트, CPU 점검 1분).
- **시뮬레이터 표와 GIF:** `SNU_Tak_RL`에서 `tools/repro/reproduce.sh` 한 번 (GPU 1장, 약 35–45분).
  자세한 내용은 그 저장소의 [REPRODUCE.md](https://github.com/SNU-Tak/SNU_Tak_RL/blob/main/REPRODUCE.md).
- **CARLA 표:** `snu_taxi_eval`의 `harness/run_all.sh OUT_DIR <arm>`. arm은 `harness/arms.yaml`에 위 체크포인트로 추가합니다
  (REPRODUCE.md 2절). 후방 TTC 필터는 `PLANTSIM_REAR_GUARD=1`을 붙여 실행합니다.

## 일정

1. 일부 구현 후 5분 발표 (완료)
2. final 발표
