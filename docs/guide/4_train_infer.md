# H2 학습 · 추론 가이드

모은 데이터셋으로 모델을 학습하고 (학습 PC · 클라우드 GPU), 모델을 로봇에 올려 점검한 뒤 실행하는 방법입니다.
데이터셋은 [③ 데이터 수집](./3_data_collection.md) 으로 모읍니다.
PDF 로 보기: [h2_4_train_infer.pdf](./h2_4_train_infer.pdf)

| 문서 | 내용 |
| --- | --- |
| [① 설치](./1_install.md) | 새 미니 PC 에 환경 설치 (한 번) |
| [② 시작 · 기본 사용](./2_start.md) | 런처 켜기 · 로봇 일으키기 · 설정 · 정지 / 종료 · 업데이트 · 시뮬레이터 |
| [③ 데이터 수집](./3_data_collection.md) | Quest VR 로 시연 → 에피소드 저장 → 다시 보기 |
| [④ 학습 · 추론](./4_train_infer.md) | 데이터셋으로 학습 (학습 PC · 클라우드) → 모델 올리기 · 점검 → 로봇 실행 |

> 그림은 로봇 없이 가상으로 띄운 화면입니다. 그래서 카메라 화면이 회색 격자로 보입니다. 실제 로봇에서는 카메라 영상이 나옵니다.
> 화면 그림의 빨간 번호 ① ② ③ … 은 본문 단계 번호와 같습니다.

---

## ⚠️ 먼저 읽기 — 안전

1. 로봇은 **거치대에 건 상태**에서만 씁니다.
2. 로봇을 일으킬 때 (FixStand · PhaseWalk) 모터에 바로 힘이 들어갑니다. **한 사람이 로봇을 붙잡고** 다른 사람이 버튼을 누릅니다.
3. **이 로봇에는 물리 비상정지(E-STOP) 스위치가 없습니다.** 멈추는 방법은 모두 화면 · 컨트롤러 (소프트웨어) 입니다.
   실기 동작 중에는 **정지 버튼을 바로 누를 사람이 화면 앞에** 있어야 합니다.

4. 팔이 닿는 범위에 사람 · 물건이 없게 합니다.
5. 처음 하는 동작은 **가상으로 먼저** 해 봅니다 (시뮬레이터 · 가상 연습 · 가상으로 실행).

**멈추는 방법** (위에서부터 먼저 씀)

| 상황 | 멈추는 방법 | 팔은 |
| --- | --- | --- |
| VR 조작 중 | 컨트롤러 **그립 버튼을 놓기** | 그 손이 그 자리에 멈춤 |
| 정책 (추론) 실행 중 | 추론 화면 **[■ 정지]** | 그 자리에 멈춤 |
| 시뮬레이터 실기 | 시뮬레이터 **[비상 정지]** | 그 자리에 멈춤 |
| 무엇이든 | 런처 실행 막대 **[정지]** | 기본 자세 (팔 내림) 로 **움직인 뒤** 제어권 반납 |
| 위로 안 될 때 | 설정 → **1 Damp** | 모터 힘이 빠져 팔 · 몸이 처짐 — **거치대에 걸려 있을 때만**. 실행 중인 실기 기능도 같이 정지 (팔 서버 제어권 반납) |

---

## 1. 학습

```
로봇 PC (미니 PC)                 학습 PC · 클라우드                        로봇 PC
데이터 수집 → [⬇ LeRobot v3 zip] ──▶ 학습 (lerobot 0.4.4) → model zip ──▶ 홈 → 추론 → [⬆ 모델 zip 올리기]
```

### 1-1. 어디서 학습할지 고르기

| 학습할 곳 | 방법 | 확인 상태 |
| --- | --- | --- |
| 로봇 PC 자체 (미니 PC · Intel GPU) | 홈 → **04 학습** 메뉴 (화면은 1-3 (A) 의 '학습 웹에서' 와 같음) | 미니 PC 실기 확인 (20000 step) |
| **Linux + NVIDIA GPU** (RTX 5090 등) | **A. 학습 웹** — 화면에서 올리기 · 학습 · model zip 받기 | 설치 확인 (5090), 긴 학습은 확인 필요 |
| 그 밖 — 클라우드 GPU · 다른 Linux · Windows (WSL2) · Mac | **B. lerobot 공식 명령** + `package_model.py` 로 model zip | 컨테이너 CPU 로 처음부터 끝까지 확인, GPU · OS 별은 확인 필요 |

어느 방법이든 순서는 같습니다: **1-2 데이터셋 zip 받기 → 1-3 · 1-4 학습 → 1-5 model zip 을 로봇에 올리기.**

> 예시의 데이터셋 이름은 `pick_cube` 입니다. 자기 데이터셋 이름으로 바꿔서 씁니다 (명령마다 `DS=pick_cube` 한 곳만 바꾸면 됨).

### 1-2. 데이터셋 zip 받기 (로봇 PC)

1. 홈 → **03 데이터 수집** → 데이터셋을 고르고 **[⬇ LeRobot v3 zip]**.
   - 수집 화면의 데이터셋 칸 **[⬇ LeRobot v3 zip]** 도 같은 파일입니다.
2. 파일 이름: `pick_cube_lerobot.zip` · 안: `pick_cube/meta · data · videos` (LeRobot v3.0 형식, **저장한 성공 에피소드만**).
3. USB 메모리나 네트워크 공유로 학습 PC 에 복사합니다.

### 1-3. (A) Linux + NVIDIA GPU — 학습 웹 (권장)

로봇 PC 의 학습 메뉴와 같은 화면을 학습 PC 에 띄웁니다.

#### 준비 (처음 한 번)

- Ubuntu · NVIDIA 드라이버 — `nvidia-smi` 의 **CUDA Version 이 12.8 이상** 이어야 합니다 (torch 2.10.0 + cu128).
- conda (Miniforge) — 없을 때만:

```bash
cd ~ && U=https://github.com/conda-forge/miniforge/releases/latest/download \
  && curl -L -O $U/Miniforge3-Linux-x86_64.sh && bash Miniforge3-Linux-x86_64.sh -b
```

- 코드 받기 · 학습 환경 설치 (`lerobot_train` — python 3.10 · torch 2.10.0+cu128 · lerobot 0.4.4):

```bash
mkdir -p ~/project && cd ~/project && git clone -b claude/friendly-pasteur-ehfpqq \
  https://github.com/leeyunjai82/h2-motion-control.git
```

```bash
cd ~/project/h2-motion-control && ./apps/trainer/install_lerobot.sh train-cuda
```

- 설치 마지막에 GPU 이름 · 행렬곱 시간이 나오면 정상입니다.

#### 학습 웹 켜기

긴 학습은 터미널이 끊겨도 계속 돌도록 **tmux 안에서** 켭니다 (SSH 가 끊기면 같이 꺼짐 — 82 % 에서 꺼진 적 있음).

```bash
tmux new -s train "cd ~/project/h2-motion-control && ./apps/trainer/start_trainer.sh"
```

- 브라우저: 학습 PC 에서 `http://localhost:50100/` · 다른 PC 에서 `http://<학습 PC IP>:50100/` (IP 는 학습 PC 에서 `hostname -I`)
- tmux 에서 빠져나오기 (학습은 계속): `Ctrl+B` 다음 `D` · 다시 보기: `tmux attach -t train`

#### 학습 웹에서

1. **데이터셋** → **[올리기]** → `pick_cube_lerobot.zip`.
2. **새 학습** — 처음엔 기본값 그대로:

   | 항목 | 기본 | 설명 |
   | --- | --- | --- |
   | 정책 | `act` | 로봇 추론에서 OpenVINO (CPU · NPU · GPU) 로 도는 것은 ACT 뿐. 다른 정책은 로봇에서 CPU 로만 (느림) |
   | step | 40000 | 미니 PC 에서는 20000 step 으로 loss 0.105 |
   | batch | 8 | GPU 메모리가 남으면 늘림 |
   | 장치 | auto | NVIDIA 면 cuda 로 잡힘 |
   | 저장 주기 | 5000 | 이 간격으로 체크포인트 — 끊겨도 여기서 이어 감 |

3. **[학습 시작]** → 진행 칸에 step · loss 곡선 · 남은 시간.
4. 끝나면 **[⬇ model zip]** → 로봇 PC 로 복사 → 1-5.

- 학습이 끊기면 (PC 꺼짐 · 터미널 끊김) 작업이 **중단됨** 으로 남습니다 → **[이어서 학습]** (마지막 체크포인트부터) 또는 **[지금 마치기]** (그때까지로 model zip).
- 로봇 PC 의 홈 → **04 학습** 에서 학습 화면을 벗어났거나 런처를 다시 켰으면: 학습 서버가 떠 있는 동안 **학습 작업 줄을 누르거나 [학습 화면 열기 ▸]** → 그 작업의 학습 화면으로 돌아갑니다 (**[◂ 학습 목록]** 으로 나옴).

### 1-4. (B) lerobot 공식 명령 — 클라우드 GPU · 그 밖의 PC

학습 웹 없이 lerobot 의 `lerobot-train` 을 직접 돌립니다. 학습 웹이 안에서 돌리는 명령과 같습니다.

#### 준비 (처음 한 번)

**버전을 꼭 맞춥니다: lerobot 0.4.4 · torch 2.10 (2.11 은 lerobot 0.4.4 가 거부).** 로봇의 추론 환경이 lerobot 0.4.4 라서, 다른 버전으로 학습한 모델은 로봇이 못 읽을 수 있습니다 (확인 필요).

Linux + NVIDIA (클라우드 GPU 포함) — conda 가 있을 때:

```bash
conda create -y -n lerobot_train -c conda-forge python=3.10 pip "ffmpeg<8"
```

```bash
conda activate lerobot_train \
  && pip install torch==2.10.0 torchvision==0.25.0 \
     --index-url https://download.pytorch.org/whl/cu128 \
  && pip install lerobot==0.4.4
```

| 학습 PC | torch 설치 (`--index-url`) | `--policy.device` | 확인 |
| --- | --- | --- | --- |
| NVIDIA (CUDA 12.8 이상 드라이버) | `https://download.pytorch.org/whl/cu128` | `cuda` | 5090 설치 확인 |
| Intel GPU (Arc) | `https://download.pytorch.org/whl/xpu` | `xpu` | 미니 PC 확인 (⚠ 미니 PC 는 홈 → 학습 으로만 — GPU 클럭 제한) |
| Apple Silicon Mac | (`--index-url` 없이) | `mps` | 확인 필요 |
| CPU 만 | `https://download.pytorch.org/whl/cpu` | `cpu` | 컨테이너 확인 — 매우 느림, 시험용 |
| Windows | WSL2 (Ubuntu) 안에서 위 Linux 방법 | `cuda` | 확인 필요 |

#### 데이터셋 풀기

`pick_cube_lerobot.zip` 을 `~/h2_train` 에 복사했다고 할 때:

```bash
mkdir -p ~/h2_train && cd ~/h2_train && unzip pick_cube_lerobot.zip
```

→ `~/h2_train/pick_cube/meta · data · videos`

#### 학습

```bash
cd ~/h2_train && DS=pick_cube && HF_HUB_OFFLINE=1 lerobot-train \
  --dataset.repo_id=local/$DS --dataset.root=$PWD/$DS \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --batch_size=8 --steps=40000 --save_freq=5000 --num_workers=4 \
  --output_dir=$PWD/out_$DS --job_name=act_$DS --wandb.enable=false
```

- `--policy.device` 는 위 표대로 (`cuda` · `xpu` · `mps` · `cpu`).
- `--output_dir` 폴더 (`out_pick_cube`) 가 **이미 있으면 lerobot 이 시작을 거부**합니다. 새로 할 때는 지우거나 다른 이름으로.
- 긴 학습은 tmux 안에서 (1-3 (A) 참고). 결과: `out_pick_cube/checkpoints/<step>/pretrained_model/`.
- 끊겼을 때 이어서 (마지막 체크포인트부터, 학습 웹의 [이어서 학습] 과 같은 방식):

```bash
cd ~/h2_train && DS=pick_cube && HF_HUB_OFFLINE=1 lerobot-train \
  --config_path=$PWD/out_$DS/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

- ACT 외 정책: `--policy.type=diffusion` 등. smolvla · pi0 · pi05 처럼 사전학습 모델을 받는 정책은 인터넷이 필요하므로 `HF_HUB_OFFLINE=1` 을 빼고 `--policy.path=<Hub 모델 id>` 를 씁니다. 로봇에서는 ACT 외 정책은 CPU 로만 돌아 느립니다.

#### model zip 만들기

학습 웹이 하는 포장 (`h2_model.json` — 작업 · 카메라 맞춤 방식 · 관절 순서 · fps) 을 `package_model.py` 로 합니다. 표준 파이썬만 있으면 됩니다 (lerobot 필요 없음).

```bash
cd ~/h2_train && B=https://raw.githubusercontent.com/leeyunjai82/h2-motion-control \
  && curl -L -O $B/claude/friendly-pasteur-ehfpqq/tools/package_model.py
```

```bash
cd ~/h2_train && DS=pick_cube && python3 package_model.py out_$DS $DS --name act_$DS
```

- 마지막으로 끝까지 저장된 체크포인트를 골라 `act_pick_cube.zip` (ACT 약 200 MB) 을 만듭니다.
- 특정 step 을 쓰려면 첫 인자에 `out_pick_cube/checkpoints/020000/pretrained_model` 처럼 그 폴더를 줍니다.
- 데이터셋 폴더를 같이 주는 이유: `meta/h2.json` 의 관절 순서 · 카메라 맞춤 방식을 모델에 넣어, 로봇이 다른 로봇 · 다른 순서로 학습한 모델을 거르게 합니다.

### 1-5. 로봇에 올리기 · 점검 (로봇 PC)

1. model zip 을 로봇 PC (또는 로봇 PC 홈 화면을 연 브라우저 PC) 로 복사합니다.
2. 홈 → **05 추론** → **[⬆ 모델 zip 올리기]** → 모델 칸에 이름이 나타납니다.
3. 아래 **2. 추론** 순서대로: **② 실기 전 점검 — [안전 점검] 전부 PASS** → [오프라인 평가] → [가상으로 실행] → 실기.

### 1-6. 맞춰야 하는 것

| 항목 | 내용 |
| --- | --- |
| lerobot | **0.4.4** (학습 PC = 로봇 PC) |
| 데이터셋 | LeRobot **v3.0** — 로봇 PC 의 [⬇ LeRobot v3 zip] 그대로 (안의 파일을 고치지 않음) |
| 관절 · 카메라 | state 16 · action 16 (관절 순서) · 카메라 이름 · 크기 · 30 fps 는 데이터셋에 고정 → 모델도 그대로. 로봇이 다르면 추론 시작 조건에서 거부 |
| h2_model.json | 학습 웹 · `package_model.py` 가 넣음. 없으면 추론 화면에 "관절 이름 정보 없음" 경고 · 영상 맞춤을 직접 골라야 함 |

### 1-7. 확인한 것

- 2026-12-03 (컨테이너, CPU): **1-4 (B) 그대로** — zip 풀기 → `lerobot-train` (ACT, 20 step) → `package_model.py` → 런처 [모델 zip 올리기] → 안전 점검 **전부 PASS** · 오프라인 평가 끝까지.
- 미니 PC Intel GPU (학습 웹): 20000 step · loss 0.105 · 추론 · NPU 까지 (2026-11).
- RTX 5090: `train-cuda` 설치 · GPU 잡힘 확인. **5090 에서 긴 학습은 확인 필요.**
- Mac · Windows (WSL2) · 클라우드는 **확인 필요**.

---

## 2. 추론

학습한 모델로 로봇을 움직입니다. **순서: 안전 점검 → 오프라인 평가 → 가상으로 실행 → 실기.** 한 단계라도 이상하면 다음으로 가지 않습니다.

### 2-1. 모델 고르기 · 점검 (런처 추론 메뉴)

왼쪽 메뉴 **05 추론**.

![추론 메뉴](img/40_infer_panel.png)

| 번호 | 이름 | 설명 |
| --- | --- | --- |
| ① | 모델 | 이 PC 에서 학습한 모델 · 올린 모델. 다른 PC 모델은 [⬆ 모델 zip 올리기] |
| ② | 추론 장치 | CPU · NPU · GPU 는 ACT 모델용 (ACT 외 정책은 CPU 로만 돎). ACT 는 **NPU 권장** (아래 "부드럽게 이어 붙이기"). 실기에 쓸 장치로 점검 |
| ③ | **안전 점검** | 로봇 없이, 가짜 팔로 멈춤 장치 13 항목 시험 (그리퍼 상태 끊김 · 카메라 멈춤 포함) |
| ④ | **오프라인 평가** | 데이터셋 5 에피소드의 영상 · 관절을 넣어 모델 출력과 녹화 동작 비교 |
| ⑤ | **가상으로 실행** | 로봇 없이 추론 화면 |
| ⑥ | **추론 시작** | 실제 로봇 (FSM 703 필요) |

### 2-2. 안전 점검 (③)

![안전 점검 결과](img/41_safety_done.png)

- 끝나면 결과 줄에 **`✓ 전부 PASS`** 가 나와야 합니다.
- **FAIL 이 하나라도 있으면 실기 금지** — 아래 로그를 담당자에게 보냅니다.
- 기록 파일: `data/logs/policy_safety_*.json`

### 2-3. 오프라인 평가 (④)

![오프라인 평가 결과](img/42_eval_done.png)

- "팔 오차 평균" 이 작을수록 녹화한 시연과 비슷하게 움직입니다.
- **"실기라면 멈췄을 에피소드"** 가 0 이 아니면 결과 줄이 빨간색 ⚠ 로 나옵니다. 그 모델은 실기에서도 안전 장치에 걸려 멈출 가능성이 큽니다 (학습을 더 하거나 데이터를 더 모음).
- 그래프: 결과 줄의 폴더 (`data/logs/policy_eval_*/ep_*.png`).
- 이 평가는 녹화 영상을 넣어 보는 것이라, 통과해도 실기 성공을 보장하지는 않습니다.

### 2-4. 추론 화면

⑤ **가상으로 실행** (또는 실기면 ⑥ **추론 시작**) → 고른 모델이 들어간 추론 화면이 뜹니다.

![추론 화면](img/43_infer_screen.png)

| 번호 | 이름 | 설명 |
| --- | --- | --- |
| ① | 준비 자세로 | 양팔을 준비 자세로 (수집 시작 자세와 같음, **팔이 움직임**) |
| ② | 모델 | 고른 모델 |
| ③ | 장치 | CPU · NPU · GPU — ACT 는 **NPU 권장**. 그 아래 **부드럽게 (temporal ensemble)** 는 켠 채로 둠 (기본 켬) |
| ④ | **불러오기** | 모델을 읽어 추론 준비 |
| ⑤ | 반복 | 정상으로 끝나면 2 초 뒤 다음 회. **처음엔 끔 (기본 끔)** |
| ⑥ | **▶ 정책 시작** | 실행 |
| ⑦ | **■ 정지** | 그 자리에서 멈춤 |

> **부드럽게 이어 붙이기 (ACT)** — ACT 는 한 번에 3.3 초 (100 개) 동작을 계산합니다. 그대로 쓰면 다음 계산으로 넘어갈 때 팔 목표가 튀어 **점프 검사로 멈출 수 있습니다**.
> 부드럽게를 켜면 매 틱 다시 계산해 겹치는 동작을 평균내므로 튀지 않습니다. 한 번 계산이 33 ms 안이어야 제 속도라서 **NPU** 로 불러옵니다 (미니 PC CPU 는 약 70 ms → 팔이 느리게 · 멈칫하며 움직이고 경고가 나옴).
> 오프라인 평가 · 안전 점검도 같은 설정 (기본 켬) 으로 돕니다.
>
> **chunk 실행 개수** — 부드럽게를 끈 때만 고를 수 있습니다. 100 개 중 앞의 몇 개만 쓰고 다시 계산할지 (모델 그대로 · 50 · 30 · 15 · 10). 모델의 chunk 보다 크면 불러오기가 거부됩니다.
>
> **관절 속도** (② 칸, 반복 위) — 팔 관절 속도 상한 [rad/s]. **수집할 때 VR 관절 속도와 같게** 고릅니다 (모델의 데이터셋이 이 PC 에 있으면 불러올 때 수집 속도로 자동으로 맞추고 옆에 `수집 때와 같음` 이 나옴). 낮게 두면 팔이 학습 때보다 느리게 잘려 동작이 달라집니다. 0.5 이상이면 시작할 때 확인 창이 뜹니다 — 처음엔 로봇을 매단 상태에서.
>
> **그리퍼 버튼** (② 칸 아래 `왼 벌림` · `왼 닫힘` · `오른 벌림` · `오른 닫힘`) — 정책이 그리퍼를 닫은 채로 멈췄을 때 손으로 열고 닫습니다. 정책 · VR · 자세 이동 중에는 꺼져 있습니다. 닫힘은 VR 트리거 끝까지와 같은 간격 (물건 크기 근처, 끝까지 조이지 않음), 누르기 전에 확인 창이 뜹니다.

#### 순서

1. ① **[준비 자세로]** → "시작 자세" `✓ 양팔 준비 자세`.
2. ② 모델 · ③ 장치 확인 → ④ **[불러오기]**.

   ![불러옴](img/44_infer_ready.png)

   - ① 칸 제목이 `준비됨`, ② 모델 정보와 **`시작 조건 OK`** 가 나와야 합니다.
   - 시작 조건이 안 맞으면 이유가 나옵니다 (예: 준비 자세가 아님 → [준비 자세로]).

3. ⑤ 반복이 **꺼져 있는지** 확인 → ⑥ **[▶ 정책 시작]**.

   ![실행 · 멈춤 이유](img/45_infer_running.png)

   - 안전 장치에 걸리면 바로 멈추고 ① 에 **멈춘 이유** 가 나옵니다. 그림은 가상 회색 영상이라 정책 출력이 튀어 멈춘 예입니다 ("한 틱에 80° 점프 — 멈춤").
   - 정책이 팔을 준비 자세로 되돌려 잠시 머물면 한 회가 끝납니다 ("한 회 끝").
   - 언제든 ② **[■ 정지]** (그 자리에서 멈춤).

### 2-5. 실기 처음 할 때

1. 가상으로 실행해서 불러오기 · 시작 조건 · 멈춤 이유 표시가 정상인지 먼저 봅니다.
2. 로봇은 거치대에 건 상태, 팔 주변 비움, **[■ 정지] 위에 손** (물리 비상정지 없음).
3. 처음에는 **수집 때와 같은 테이블 · 같은 자리에 잡을 물건 하나만** 두고, 반복 끔으로 한 번 봅니다.
   - 모델은 카메라로 물건을 보고 움직입니다. 물건이 없거나 수집 때와 다른 자리 · 다른 물건이면 엉뚱한 곳으로 갈 수 있습니다.
   - 잡을 물건 말고 다른 물건 · 공구는 치웁니다.
   - 테이블 · 물건에 닿는 것은 검사하지 않습니다. 그리퍼가 테이블을 누르거나 물건을 밀면 바로 [■ 정지].
   - 팔 속도 상한은 0.3 rad/s 입니다. 이상하면 [■ 정지] (그 자리에서 멈춤) → 그래도 이상하면 설정 → 1 Damp (거치대에 걸려 있을 때만).

4. 몇 번 잘 되면 물건 자리를 조금씩 바꿔 봅니다. 반복은 그다음.

### 2-6. 추론 끝내기

1. [■ 정지] (실행 중이면).
2. 실행 막대 **[정지]** → 팔이 기본 자세로 내려간 뒤 꺼집니다 (로봇은 서 있는 그대로).
3. 하루 작업 끝이면 **[종료]** — 로봇 힘까지 뺌 (Damp). [정지] 와 [종료] 의 차이는 [②](./2_start.md) 1-2.

---

## 문제 해결

### 학습

| 증상 | 원인 · 할 일 |
| --- | --- |
| `install_lerobot.sh` — "conda 없음" | 1-3 (A) 준비의 Miniforge 설치 |
| torch 설치 후 GPU 가 안 잡힘 | `nvidia-smi` 의 CUDA Version 이 12.8 이상인지 (드라이버 업데이트) |
| lerobot 설치 — torch 버전 충돌 | torch 2.11 이상이 깔려 있음 → `pip install torch==2.10.0 torchvision==0.25.0` 을 먼저 |
| `lerobot-train` — output_dir 가 이미 있다는 에러 | `out_<이름>` 을 지우거나 다른 이름으로 (이어서 할 때는 `--resume=true` 명령) |
| 영상 디코딩 에러 (torchcodec · ffmpeg) | conda env 를 `ffmpeg<8` 과 같이 만들었는지 (1-4 (B) 준비 첫 명령) |
| 로봇 [모델 zip 올리기] — "lerobot 모델이 아님" | zip 안이 `<이름>/config.json · model.safetensors` 인지 — `package_model.py` 로 다시 |
| 추론 시작 조건 — 관절 순서가 다름 | 다른 로봇 · 다른 데이터셋으로 학습한 모델 — 이 로봇의 데이터셋으로 다시 학습 |
| GPU 메모리 부족 (out of memory) | `--batch_size` 를 줄임 (8 → 4) |

### 추론

| 증상 | 원인 · 할 일 |
| --- | --- |
| 위쪽 FSM 이 `확인 불가` | 로봇과 미니 PC 유선 연결 · 로봇 전원 확인 |
| 실기 버튼이 회색 | FSM 이 703 이 아님 → [②](./2_start.md) 1-3 로봇 일으키기 |
| "다른 것이 떠 있음" 확인 창 | 다른 기능이 실행 중. [확인] 하면 그것을 정상 종료하고 전환 |
| 정책 시작 버튼이 회색 | 모델 불러오기 · 시작 조건 (준비 자세 · 카메라) 확인 |
| 안전 점검 · 평가 버튼이 회색 | 실기 실행 중에는 점검이 안 됨 → [정지] 후 |
| 데이터 보기에 아무것도 안 나옴 | 위 데이터셋 · 모델 칸에서 먼저 고르기 |

더 자세한 학습 웹 설명: [`apps/trainer/README.md`](../../apps/trainer/README.md) · 추론 안전 장치 값: [`apps/gripper_pick/README.md`](../../apps/gripper_pick/README.md)
