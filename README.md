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

자세한 내용은 [design doc v1](docs/design_doc_v1.pdf)에, 최종 결과는 [final 발표 자료](docs/final_presentation.pdf)에 있습니다.

## 저장소

모두 [SNU-Tak](https://github.com/SNU-Tak) organization에 있습니다.

| 저장소 | 내용 |
|---|---|
| `snu_taxi` (이 저장소) | 프로젝트 개요, design doc, final 발표 자료, 재현용 커밋 목록 |
| [`snu_tak_reproduce`](https://github.com/SNU-Tak/snu_tak_reproduce) | 최종 보고서 재현: 아래 저장소들을 보고서 커밋으로 고정한 submodule + `reproduce.sh` 한 명령 |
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
  목표 횡오프셋 21개(−4…+4 m, 0.5 m 간격, 중앙 ±1 m 안은 0.25 m) × 전이 길이 3개 = 63개 후보를 quintic 다항식으로 만듭니다.
  곡률·주행 가능 영역으로 거른 뒤, 주변 객체를 등속으로 예측해 시간을 맞춘 박스 충돌 검사를 하고,
  비용이 가장 낮은 후보를 고릅니다. 같은 방향 앞차는 따라가고, 오래 멈춘 차량·마주 오는 차는 피합니다.
  선택한 경로는 pure pursuit로 곡률을, 정지·앞차 envelope로 가속도를 정합니다. Python으로 작성했습니다.
- **RL planner**: `SNU_Tak_RL`에서 학습한 정책을 ROS 노드로 감싸, sampling planner와 같은 입력·출력
  규약으로 연결합니다. 앞 객체와의 TTC로 가속도만 제한하는 안전 투영이 있습니다.
- 두 planner는 같은 구동 층·하위 제어기를 거치므로, 차이는 planner에서만 나옵니다.

## 최종 결과 (CARLA, 2026-12-07)

[`snu_taxi_eval`](https://github.com/SNU-Tak/snu_taxi_eval) 최종 세트: 5종류(직선·경사, 교차로, 보행자, 교차로 횡단보도, 버스 정류장) 211개,
공식 207개(한 바퀴 LOOP와 EXCLUDED 3개 제외). planner마다 한 번씩 실행했습니다.

| planner | 공식 성공 | 비고 |
|---|---|---|
| sampling (baseline) | **206 / 207 (99.5 %)** | 남은 실패: 교차로 안에서 모든 경로가 막혀 정지한 뒤 측면 차량에 받힘(J74) |
| PlanT RL `sim_v13h` | **192 / 205 (93.7 %)** | SIM_ERROR 2 제외. 실패는 주로 뒤·옆에서 오는 차(정류장 출발, 교차로) |
| PlanT RL + 후방 TTC 필터 | 196 / 205 (95.6 %) | 제출 정책에는 없음. `PLANTSIM_REAR_GUARD=1`로 켬 |

- 둘 다 판정 기준 90.6 %를 넘었습니다. 박스 접촉은 충돌 센서에 잡히지 않은 경우까지 영상으로 검토한 라벨 기준입니다.
- 공식 세트 밖의 challenge loop(CL1, CL2)와 발표 장면(SH1, SH2)은 `snu_taxi_eval`의 `scenarios/challenge`, `scenarios/showcase`에 있습니다.

## CARLA 맵 (snu_eng_upper v3.3)

평가에 쓴 CARLA 0.9.16 Linux 패키지(SNU 공대 맵, `vehicle.snu.zoox`, Python 3.10 wheel 포함)입니다.
용량(4.9 GB)이 커서 Google Drive로 배포합니다. 이번 프로젝트에 쓰지 않는 차량 Blueprint만 뺐고 나머지는 평가 때와 같습니다.

| 파일 | 크기 | sha256 |
|---|---|---|
| [`snu_upper_eng_v3.3.tar.gz`](https://drive.google.com/file/d/1flCF-jET96KujWgg3iU6JAhlvB0eTYQF/view?usp=sharing) | 4,947,268,697 B | `87a9377870c07d796436937cefc79f7db9460b03b907ebd5e8ff5676ce46d7df` |

```bash
pip install gdown
gdown 1flCF-jET96KujWgg3iU6JAhlvB0eTYQF          # 또는 위 링크에서 직접 받기
echo "87a9377870c07d796436937cefc79f7db9460b03b907ebd5e8ff5676ce46d7df  snu_upper_eng_v3.3.tar.gz" | sha256sum -c
mkdir snu_upper_eng_v3.3 && tar -xzf snu_upper_eng_v3.3.tar.gz -C snu_upper_eng_v3.3
cd snu_upper_eng_v3.3 && ./CarlaUE4.sh -RenderOffScreen -quality-level=Low -carla-rpc-port=2000
pip install PythonAPI/carla/dist/carla-0.9.16-cp310-cp310-linux_x86_64.whl
```

- 맵 이름은 `snu_eng_upper`, 서버 기본 상한은 10 FPS입니다. Vulkan을 지원하는 GPU·드라이버가 필요합니다.

## 최종 보고서 재현

보고서의 정량 결과는 [`snu_tak_reproduce`](https://github.com/SNU-Tak/snu_tak_reproduce)에서 명령 하나로 다시 만듭니다.
이 저장소는 아래 팀 저장소들을 보고서 때 커밋으로 고정한 git submodule(`ws/src/`)과 재현 스크립트로 이루어져 있습니다.
sudo, ROS, Docker는 필요 없습니다(ROS 2 Humble은 conda 환경으로 설치). NVIDIA GPU와 드라이버만 있으면 됩니다.

```bash
git clone --recursive https://github.com/SNU-Tak/snu_tak_reproduce.git && cd snu_tak_reproduce
scripts/install_prereqs.sh       # 처음 한 번: Miniconda, git-lfs (sudo 없이)
./reproduce.sh                   # 시뮬레이터 표·GIF (GPU 약 40분) + CARLA 표 (보고서 실행의 에피소드 라벨에서 집계)
./reproduce.sh --carla           # + CARLA 평가 확인: 정류장 출발 1개 장면을 sampling / PlanT / PlanT + 후방 필터로 (영상 포함)
./reproduce.sh --carla-full      # + 최종 세트 211개 전체 (planner당 약 5시간)
```

| 결과 | 만드는 곳 |
|---|---|
| 시뮬레이터 단계별 표 (중간 발표 0.447 → 최종 0.712, sampling planner 0.707), 장면 종류별 표, GIF | `SNU_Tak_RL` `tools/repro/reproduce.sh` (seed 고정) |
| CARLA 최종 세트 표 (sampling 206 / 207, PlanT 192 / 205, PlanT + 후방 필터 196 / 205, 95 % CI, McNemar, 실패 원인, 승차감), 그림 | `snu_taxi_eval` `harness/final_tally.py` ← `reference/final_20261207*.csv` |
| CARLA 평가 재실행 (영상, 판정, 기준 결과와 라벨 대조) | `snu_taxi_eval` `harness/run_eval.sh` |

고정한 커밋 (보고서의 `snu_tak_reproduce` `2f82d3d`의 submodule과 같음):

| 저장소 | 커밋 | 쓰임 |
|---|---|---|
| `SNU_Tak_RL` | `07c5be2` | 학습·시뮬레이터 평가, 최종 체크포인트 `checkpoints/sim_v13h/sim_v13h_rl_00300.pt` (git LFS) |
| `snu_taxi_rl_planner` | `32a4497` | 학습 정책 노드 (go 신호 포함) |
| `snu_taxi_sampling_planner` | `7e0607d` | baseline A0 (결과를 낸 `d09c0b4` 이후 문서와 선택 옵션(결정 시간 기록, 기본 꺼짐)만 바뀜) |
| `snu_taxi_actuation` | `2c82415` | 공통 구동 층 |
| `snu_taxi_eval` | `d4f7ca4` | CARLA 평가 하네스, 최종 세트(211개, 공식 207), 기준 결과(후방 필터 포함), 횡단보도 배치 파일, `run_eval.sh`(이미 활성화된 conda ROS 2 환경 유지). 최종 정책 arm `PF` |
| `carla_snu_taxi_project` | `4eb6369` | CARLA 스택 bringup |
| `snu_taxi_offline_route` | `9342215` | 오프라인 지도(미리 추출)와 전역 경로 계획 |
| `snu_taxi_perception` | `9a7c0e9` | CARLA GT 중계 |
| `snu_taxi_interfaces` | `0f8458c` | 공유 메시지 |
| `carla-ros-bridge` / `ros-carla-msgs` | `f1b60ee` / `9e14e54` | CARLA ROS bridge |

- 후방 TTC 필터(보고서에 덧붙인 결과, 제출 정책에는 없음)는 `snu_taxi_eval` `harness/run_eval.sh --rear-filter`로 켭니다.
- 저장소를 따로 쓸 때: `SNU_Tak_RL`의 [REPRODUCE.md](https://github.com/SNU-Tak/SNU_Tak_RL/blob/main/REPRODUCE.md)(시뮬레이터, 학습),
  `snu_taxi_eval` README "준비"(네이티브 ROS 2 Humble 워크스페이스).

## 일정

1. 일부 구현 후 5분 발표 (완료)
2. final 발표 (완료, 2026-12-08, [발표 자료](docs/final_presentation.pdf))
3. 최종 보고서와 코드 공개
