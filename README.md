# H2 Motion Control

**Unitree H2** 휴머노이드로 박스를 잡아 내려놓거나 건네는 시연 패키지입니다.
외장 Intel mini PC(Ubuntu 24.04) + 가슴의 Intel RealSense D435i(박스 인식) + H2 머리 쌍안 카메라(얼굴·나이성별·행동 보기)로 구성하고,
기능별 작은 HTTP 서버로 나눠 돌립니다.

- H2 전용입니다. 로봇 파일·설정은 `robots/h2/`, 공용 라이브러리는 `pitron/`, 서버는 `services/` · `apps/` (아래 디렉터리).
  `ROBOT` 환경변수는 안 줘도 됩니다 (기본 `h2`, 다른 값은 거부). G1 코드는 git 이력에 있습니다.
- **사용 가이드 (그림 · PDF) — 문서 4 개** : [**docs/guide/**](./docs/guide/README.md)
  ① [설치](./docs/guide/1_install.md) · ② [시작 · 기본 사용](./docs/guide/2_start.md) · ③ [데이터 수집](./docs/guide/3_data_collection.md) · ④ [학습 · 추론](./docs/guide/4_train_infer.md)
- 버전 : [**VERSION**](./VERSION) (MAJOR.MINOR.PATCH — 기능이 바뀌면 올림). 런처 위쪽 막대 · 설정 → 환경 에 보임
- 가상환경 다시 만들기 : [**REBUILD_ENV.md**](./REBUILD_ENV.md) (스냅샷 `tools/env_snapshot.sh`)
- H2 실측·근거·확인 필요 목록 : [**robots/h2/FACTS.md**](./robots/h2/FACTS.md)
- 카메라 거치대·등판 손잡이 (3D 출력) : [`robots/h2/cad/`](./robots/h2/cad/) — `h2_print_all.step` 에 출력 부품 전부

---

## ⚠️ 안전 수칙 (먼저 읽기)

1. **거치대 고정** — 로봇을 거치대(스탠드)에 걸고 시작합니다.
2. **`./start_fsm.sh stand`** 는 즉시 모터에 힘이 들어갑니다 (1 Damp → 5초 → 4 FixStand → 10초 → 703 PhaseWalk). **사람이 로봇을 붙잡고** 실행하세요.
3. 끝낼 때는 **`./start_fsm.sh damp`** (거치대에 건 채로 — sit 은 쓰지 않음).
4. 작업 공간에 사람·장애물이 없게 하세요. **물리 비상정지(E-STOP)가 없습니다** — 멈춤은 소프트웨어뿐 (화면 [■ 정지] · VR 그립 놓기 · Damp). 실기 중에는 정지 버튼을 바로 누를 사람이 화면 앞에 있어야 합니다.
5. 연결된 로봇이 H2 인지 서버가 기동 시 확인합니다 (`robot.yaml identity.mode_machine`, 다르면 팔·FSM 명령 거부).

---

## 구성

자원(하드웨어)마다 소유 프로세스는 하나. 나머지는 HTTP 로 통신합니다. 포트는 `config/ports.env` 한 곳에 있습니다.

```
rs_stream      :50001   RealSense D435i (단독 점유) → MJPEG / depth API
detect_box     :50010   박스 인식(YOLO seg, OpenVINO GPU), 파지점 (rs_stream 사용)
arm_server     :50022   rt/arm_sdk 단독 점유 — 팔, IK, hold/release
head_track     :50013   머리 카메라 인식 — 왼눈 얼굴+나이·성별(NPU), 오른눈 행동 앉음·손 듦·서 있음 OMZ 0006(NPU), 보기 전용
robot_server   :50000   잡기 시퀀스 + 제어 웹 UI (CPU·GPU·NPU 사용률, System 카드 = 로봇 FSM·서버 상태)
dashboard      :50003   3D URDF 뷰어 / 관절 상태 (rt/lowstate 읽기 전용)
simulator      :8000    모션 에디터 (Joint + IK), arm_server 경유
launcher       :80      홈 (모방학습) — 설정 (FSM · VR) · 시뮬레이터 · 수집 · 학습 · 추론 · 데이터 보기 · 종료(정지 → FixStand → Damp)
pick_web       :50030   그리퍼 잡기 · 데이터 수집 · ACT 정책 실행 (start_gripper.sh, apps/gripper_pick/)
trainer        :50100   학습 PC(RTX 5090) — 데이터셋 업로드 → ACT 학습 → OpenVINO model zip (apps/trainer/)
act_viewer     :8800    전시 PC(Windows) — 데이터셋 · 모델 보기 (apps/act_viewer/start_viewer.bat)
```

- **팔**: 모든 프로세스는 `arm_server` 를 거칩니다 (`rt/arm_sdk` 는 publisher 하나만 허용).
- **허리·머리**: 703 에서 `rt/arm_sdk` 로 안 움직입니다 (FACTS.md). 그래서 허리 yaw 정렬·좌우 건네기·머리 추종은 없습니다.
- **보행**: 없음 (이 패키지는 서서 팔만 씁니다).

## 빠른 시작

```bash
cd ~/project/h2-motion-control

# 1. 자세 (로봇을 붙잡고!)
./start_fsm.sh stand        # 끝낼 때: ./start_fsm.sh damp

# 2. 전체 스택
./start_robot.sh
#   → 제어 UI : http://<pc-ip>:50000/     (Grab Mode → Box, Handover → Place / Center, Grab Now)
#   → 3D 뷰어 : http://<pc-ip>:50003/dashboard
#   → 박스 인식 : http://<pc-ip>:50010/   (자동 잡기 ON)
#   → 머리 카메라 : http://<pc-ip>:50013/ (로봇 쪽 서비스는 start_robot.sh 가 자동 준비 — tools/head_cam_on.py)

# 3. 모션 에디터 — 모드 지정 필수 (virtual | real)
./start_editor.sh real     # 실기 (start_robot.sh 와 함께 써도 됨 — arm_server 재사용)

# (선택) 웹 런처 — FSM 버튼 + start_robot.sh 실행 (포트 80, sudo)
./launcher.sh
```

## 홈 (웹 앱, :80)

```bash
./launcher.sh          # 미니 PC (sudo) → 브라우저 http://<미니 PC>/
```

홈은 **모방학습 전용**입니다. 박스 핸드오버는 홈에 없고 기존 방식 (`./start_robot.sh` · `./start_grab_sim.sh`) 으로 실행합니다.

- **위쪽 막대**: 로봇 FSM 상태 · 실행 중인 것 · 데이터셋 · 모델 수 · [정지] · [종료] (실행 중인 것 정지 → FixStand → Damp, 각 단계 카운트다운 · 취소 가능)
- **왼쪽 메뉴** (`apps/launcher/menu.yaml`, 작업 순서)
  1. **설정** — 로봇 자세 (Damp → FixStand(4) → PhaseWalk(703)) · VR 설정 (`data/settings/vr.json`) · 실행 로그 · 환경 (lerobot 가상환경 · 학습 PC)
  2. **시뮬레이터** — URDF 3D 로봇을 관절 · IK 로 움직여 보기 (가짜 로봇)
  3. **데이터 수집** — 데이터셋 이름 고르기 (저장된 것 = 이어서 · 새 이름 = 새로) → VR 수집 (실기) · 가상 연습 · LeRobot v3 zip 받기
  4. **학습** — 데이터셋 고르기 (수집한 것 · 올린 것) · **데이터셋 zip 올리기** → 학습 시작 (이 PC 의 GPU). 자세한 설정은 학습 화면
  5. **추론** — 모델 고르기 · **모델 zip 올리기** · 장치 (CPU · NPU · GPU) → 추론 시작 (실기) · 가상으로 실행
  6. **데이터 보기** — 데이터셋 (영상 · 관절 · 3D) · 모델 정보. 이 PC 의 것 · 올린 것 · zip. 런처가 늘 띄워 둠 (다른 기능과 같이)
- 수집 · 학습 · 추론 · 데이터 보기는 서로 독립 — 데이터셋 · 모델 저장소로만 이어짐. 올린 데이터셋 · 모델은 학습 · 추론 · 데이터 보기에서 바로 보임
- 기능이 떠 있으면 그 화면을 보여 주고 (새 창으로도 열 수 있음), 다른 것이 떠 있으면 확인 후 정상 종료하고 전환. 실기는 FSM 703 에서만
- 5090 학습: 데이터 수집 · 데이터 보기에서 LeRobot v3 zip 받기 → 5090 학습 웹에 올려 학습 → model zip 을 추론에서 올리기 (5090 주소는 `config/local.yaml` `trainer_url`)
- 이름 · 부제목: `config/local.yaml` `brand: {name, sub}`

## 잡기 시퀀스 (robot_server)

Box 버튼 → 대기 자세 → (자동 또는 Grab Now) → 재검출 → 위쪽 접근 → 측면 하강 → 잡기 → 몸쪽·가운데로 당기기 → 들기 →
**Place**: 원래 앞뒤 자리 · 로봇 정면(y 0)에 내려놓기 / **Center**: 몸 정면 가운데로 건네기 (2초 뒤 놓기) /
**Left·Right**: 정면 건네기 자리를 몸통 기준 15° 돌려 건네기 (로봇 앞에 선 사람 기준 왼쪽·오른쪽, 허리 고정이라 팔로만) → 대기 자세 복귀.

값은 전부 `robots/h2/robot.yaml grab` 에 있습니다.

| 키 | 지금 값 | 뜻 |
| --- | --- | --- |
| `ready_xyz` | [0.10, 0.28, 0.30] | 대기·복귀 왼손 위치 (IK pelvis 기준 m, 오른손 y 반대). 대기 자세에도 손목 RPY 적용 |
| `z_offset` | 0.02 | 잡는 높이 = 박스 윗면 − H/2 + z_offset |
| `lift_above` | 0.10 | 들기 높이 = 박스 윗면 + 이 값 (0.15 면 어깨가 거치대 요크에 닿음) |
| `pull_x` | −0.15 | 잡은 뒤 몸쪽으로 당김 |
| `center_after_grab` | true | 당길 때 y 도 가운데(로봇 정면)로 — 옆에서 잡아도 Place·건네기 모두 정면 (앞에 선 사람 앞) |
| `squeeze` | 0.03 | 잡을 때 양손을 박스 안쪽으로 더 미는 거리 (각 손, 쥐는 힘) — 건네기까지 유지 |
| `wrist_rpy_deg` | 왼 [−10, 0, −15] · 오른 [10, 0, 15] (정면 V 자, 손끝 안쪽 15°) | 손목 기본 자세 [roll, pitch, yaw] (웹 Wrist RPY 기본값) |
| `box_yaw_follow` | true | 비스듬한 박스: 박스 회전만큼 손목 yaw 를 더해 잡고(손바닥이 옆면과 평행), 대칭 정렬에서 반듯하게 폄 |
| `box_width_range` | [0.12, 0.50] | 박스 너비(m)가 이 밖이면 잡지 않음 — 너비 오인식 때 두 손이 맞닿는 것 방지. 50 cm 박스는 가깝게(x ≤ 0.32)·가운데에서만 손이 끝까지 내려감 (오프라인) |
| `max_box_yaw_deg` | 25 | 이보다 더 돌아 있으면 잡지 않음 (로그에 ❌). 오프라인: ±24° 까지 박스 중심 x 0.35 는 모두 도달, 0.40 은 일부 2–4 cm 부족 |
| `handover_open` | 0.15 | 건네기(Left·Center·Right) 놓을 때 각 손을 벌리는 거리 |
| `handover_raise` | 0.05 | 건네기 높이 = 들기 높이 + 이 값 (앞으로 내밀면서 같이 올림) |
| `handover_z_max` | 0.35 | 건네기 높이 상한 (pelvis 기준 z) — 올리는 양만 줄임. 오프라인: 팔 ↔ 거치대 요크 Left·Right 최소 약 15 mm (상한 없으면 윗면 +0.25 에서 9 mm) |
| `handover_side_deg` | 15 | 건네기 Left·Right 각 (사람 기준). 오프라인 IK: 손 오차 ≤ 0.8 cm · 팔 ↔ 거치대 요크 최소 9.6 mm (10° 면 15 mm) |
| `place_open` | 0.15 | Place(제자리 내려놓기) 뒤 각 손을 벌리는 거리 — 벌린 채 들어 올림 (이전 0.10) |
| `auto_zone` | x 0.32–0.45 | 자동 잡기 영역 (박스 중심, torso 기준) — 테이블 110 cm · 카메라 46.0° 기준 |
| `default_handover` | place | 기본 = 제자리 내려놓기 |

오프라인 확인 도구: `python tools/grab_reach.py` (박스 위치별로 서버와 같은 IK 로 손이 끝까지 가는지).

## 잡기 시뮬레이터 (`start_grab_sim.sh`, 로봇 없이 시험)

```bash
./start_grab_sim.sh            # 가상 카메라 + 가상 박스  → http://<pc-ip>:50010/
./start_grab_sim.sh real-cam   # 실물 D435i + 실제 박스 인식, 로봇만 가상 → http://<pc-ip>:50012/
```

- `sim/fake_robot.py` 가 로봇 역할 (`rt/arm_sdk` 를 받아 관절을 움직이고 `rt/lowstate` 를 냄, 기구학만).
- `apps/box_handover/sim_server.py` 가 detect_box(50010) 자리를 대신 → **robot_server / arm_server 는 실기와 같은 코드** 로 잡기 시퀀스를 돕니다.
- **안전**: `ROBOT_SIM=1` → DDS 도메인 1. 실기(도메인 0)와 섞이지 않고, 실기 스택이 떠 있으면(포트 사용 중) 시작을 거부합니다.

## 그리퍼 잡기 · ACT (`apps/gripper_pick/`, `apps/trainer/`, `apps/act_viewer/`)

Dex1-1 그리퍼로 한 팔 잡기 (카메라 클릭 → 큐브를 통에 넣기) 를 시연자로 써서 에피소드를 모으고 (미니 PC :50030),
학습 PC (RTX 5090, :50100) 에서 ACT 를 학습해 OpenVINO 로 미니 PC 에서 돌립니다. 박스 양손 잡기와 따로.

```bash
./start_gripper.sh                    # 미니 PC: 그리퍼 서비스 · arm_server · 잡기 웹 → http://<미니 PC>:50030/
./apps/trainer/start_trainer.sh            # 학습 PC → http://<학습 PC>:50100/
```

- 잡기 웹: 잡기 · 데이터 수집 (저장 / 버리기) · 데이터셋 zip · 모델 zip 올리기 · 정책 실행. 자세한 것: `apps/gripper_pick/README.md`
- 박스용 ACT (`physical_ai/`) 는 2026-11-06 지움 (사용자 — 박스 잡기는 ACT 로 안 함). git 이력에 남아 있음

## 모션 에디터 (`start_editor.sh`)

| 명령 | 모드 | 띄우는 것 |
| --- | --- | --- |
| `./start_editor.sh virtual` | **가상** — URDF/메시 3D + fake_robot (DDS 도메인 1) | fake_robot, arm_server, dashboard, simulator |
| `./start_editor.sh real` | **실기** — 실제 로봇이 움직임 | arm_server·dashboard(떠 있으면 재사용), simulator |
| `ROBOT_CHECK=1 ./start_editor.sh real` | **실기 · 모터 번호 확인 전용** | 위와 같음. 잡기 서버는 실행 거부, 시작 시 `yes` 확인 |

모터 번호 확인 화면: `http://<pc-ip>:8000/check` — 절차는 `robots/h2/FACTS.md` 와 `apps/motion_editor/joint_check.py` 머리말.

## 카메라

- **D435i (가슴, 박스 인식)**: 등판 거치대 `robots/h2/cad/camera_bracket/` (지금 v3 요크 + v1 가로대: 숙임 실측 46.0°, z 0.365). 장착값은 `robot.yaml camera`
  (x, y, z [m, torso_link 기준], pitch_deg, resolution, intrinsics). 해상도 848×480 (2026-10-12, 640×480 보다 가로 화각 56° → 70° —
  박스 좌우 여유 x 0.38 에서 1.3 → 10.8 cm, 숙임 50° 거치대보다 효과 큼). rs_stream · detect_box · 시뮬 · 수집 웹이 모두 `camera.resolution` 을 씀.
  **RealSense 는 한 프로그램만 열 수 있음** — 다른 프로젝트(예: pibog-v1)가 먼저 열면 rs_stream 이 `errno=16 busy` / `errno=5` 로 못 뜸
  (`fuser /dev/video*` 로 확인). 숙임각 실측·저장: `sudo ROBOT=h2 python tools/check_rsimu.py --save` (start_robot.sh 끈 상태, 703 서기)
  → `robots/h2/calib_local.yaml` (이 PC 전용, git 에 안 올라감) 이 robot.yaml 값을 덮어씀. 거치대를 다시 조일 때마다 다시 잴 것.
  지금 쓰는 값은 제어 화면 위 막대 System 칩 → Camera 줄. 위치 확인: `tools/cam_marker_check.py`.
  깊이 확인: `python tools/check_depth.py` (가운데 거리·유효율, `--web` → :50015, `--save`) — rs_stream 끈 상태에서.
- **머리 쌍안 카메라**: `tools/check_head_cam.py` (수신 확인·깊이 클릭), 인식은 `services/head_vision/head_track.py` (`robot.yaml head_track`).
  로봇을 다시 켜면 앱 설정이 기본(video_hub 켜짐 · Stereo patch 꺼짐)으로 돌아감 → `start_robot.sh` 가 `tools/head_cam_on.py` 로 매번 자동 준비
  (video_hub 끔 · stereo_patch_pc1 켬 · 수신 IP = 이 PC · 재시작, `robot.yaml head_track.robot_setup`). 서비스 목록: `tools/robot_services.py`.
  다른 경로 확인용 (삭제한 h2-motion-control.red 에서 옮김): `tools/probe_h2_camera.py` (USB 로 직접 보이는 보드에서 장치·포맷 식별),
  `tools/check_depth_teleimager.py` (teleimager ZMQ 영상으로 깊이를 PC 에서 직접 계산 — 비교용, `--web` → :50016).

## 디렉터리

라이브러리 (`pitron/`, import 만) · 서비스 (`services/`, 장치를 소유하는 서버) · 앱 (`apps/`, 솔루션별 서버와 화면) 으로 나눕니다.
앱은 라이브러리와 서비스만 쓰고, 앱끼리는 서로 import 하지 않습니다. 각 서버 파일은 시작할 때 저장소 루트를 `sys.path` 에 넣어 `from pitron… import` 를 씁니다.

```
h2-motion-control/
├── start_robot.sh · start_gripper.sh · start_collect.sh · start_grab_sim.sh · start_editor.sh · start_fsm.sh · launcher.sh
├── robot_env.sh · activate_tv.sh     # conda tv 환경 · H2 SDK(third_party/) 준비 (스크립트 공용)
├── robots/h2/              # 로봇 정의 — robot.yaml (관절·게인·IK·카메라·FSM), H2.urdf, meshes/, motions/, FACTS.md, cad/
│   └── hands/dex1/         #   Dex1-1 그리퍼 — URDF·메시·어댑터 STL, dex1.yaml (토픽·q 범위·TCP·게인)
├── pitron/                 # 라이브러리 (프로세스 · 포트 없음)
│   ├── paths.py · ports.py #   폴더 위치 · 포트 (config/ports.env)
│   ├── core/               #   robot_env (설정 · SDK 경로 · DDS), arm_http, hw_usage, sys_watch, text_to_speech
│   ├── drivers/            #   arm/ (robot_arm · arm_controller_wrapper), hand/ (dex1_gripper · gripper_config), camera/ (head_cam)
│   ├── motion/             #   robot_arm_ik (양팔 IK), weighted_moving_filter
│   ├── perception/         #   ov_detect (OMZ 얼굴 · 사람 · 나이성별 · 행동), box_estimator
│   └── learning/           #   recorder (녹화) · lerobot_sync (→ LeRobot v3) · lerobot_infer (추론 프로세스) · camfit · formats
├── services/               # 장치 소유 서버 — 앱과 상관없이 같음
│   ├── arm/arm_server.py           # :50022 팔 (rt/arm_sdk 단독)
│   ├── camera/rs_stream.py         # :50001 D435i
│   ├── head_vision/head_track.py   # :50013 머리 카메라 사람 인식
│   └── dashboard/dashboard.py      # :50003 3D 로봇 뷰
├── apps/                   # 솔루션
│   ├── box_handover/       #   박스 핸드오버 — robot_server (:50000) · robot_web.html · detect_box (:50010) · sim_server
│   ├── gripper_pick/       #   그리퍼 잡기 · VR 수집 · 정책 실행 — pick_web (:50030) · collect.html · xr_* · gripper.yaml (잡기 · VR 값)
│   ├── trainer/            #   LeRobot 학습 웹 (:50100, 미니 PC · 학습 PC) — lerobot-train · 설치 · 실행 스크립트
│   ├── act_viewer/         #   ACT 데이터셋 · 모델 보기 (:8800, Windows 전시 PC)
│   ├── motion_editor/      #   모션 에디터 (:8000) — simulator · joint_check
│   └── launcher/           #   홈 (:80) — run_launcher. 각 앱의 app.yaml 을 읽어 기능 카드로 그림
├── config/                 # ports.env (포트 한 곳), local.example.yaml → local.yaml (PC별: DDS 네트워크 카드, git 제외)
├── models/                 # AI 모델 — 박스 seg, OMZ 얼굴·사람·나이성별·행동(0006), polar11s · yolo11s
├── web/                    # 공용 웹 — robot3d.js (URDF · STL 읽기), i18n.js, vendor/three.min.js
├── sim/fake_robot.py       # 가짜 로봇 (DDS 도메인 1)
├── tools/                  # 점검 · 보정 — init_fsm, check_rsimu, check_depth, check_head_cam, check_dex1, arm_sdk_test, env_snapshot …
├── data/                   # (git 제외) datasets/ 수집 · policies/ 받은 모델 · trainer/ 학습 작업 · viewer/ 보기용 zip
├── logs/                   # (git 제외) 실행 기록
└── third_party/            # unitree_sdk2_python-814556d (activate_tv.sh 가 받음)
```

예전 위치 (`gripper/data` · `gripper/models` · `trainer/data` · `viewer/data`) 에 데이터가 있으면 옮기기 전까지 그대로 읽습니다 (시작할 때 안내가 나옴).
옮기기: `mkdir -p data && mv gripper/data data/datasets && mv gripper/models data/policies && mv trainer/data data/trainer && mv viewer/data data/viewer` (있는 것만)

## 설정 — `robots/h2/robot.yaml`

| 항목 | 키 |
| --- | --- |
| 관절 맵(URDF 이름→슬롯), 팔/허리/머리 슬롯, weight 슬롯, 이득 | `joints`, `gains` |
| FSM ID / 전이 규칙 / launcher 문구 | `fsm` |
| SDK (H2 전용 unitree_sdk2py 커밋) | `sdk` |
| IK 잠금 관절, 손끝(L_ee/R_ee), 모델 캐시 | `ik`, `ik_cache` |
| 기본 팔 자세 | `default_arm_deg` |
| pelvis→torso, 잡기 값 | `frames`, `grab` |
| D435i 장착 위치 | `camera` |
| 인식 장치 (박스 = GPU) | `vision` |
| 머리 카메라 인식 | `head_track` |
| 연결 로봇 확인 | `identity.mode_machine` (`tools/check_robot_id.py` 로 측정) |

로그는 `logs/<name>_<date>.log` 에 타임스탬프와 함께 기록됩니다. 종료는 `Ctrl+C`.
