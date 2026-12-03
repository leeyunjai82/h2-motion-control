# 다른 PC 에서 학습하기 (학습 가이드)

로봇 PC (미니 PC) 에서 모은 데이터셋을 **다른 PC · 클라우드 GPU** 에서 학습하고, 결과 모델을 로봇에 올려 추론하는 방법입니다.
사용 가이드 ([README.md](./README.md)) 의 3. 데이터 수집 다음, 4. 추론 전에 하는 일입니다.
PDF 로 보기: [h2_training_guide.pdf](./h2_training_guide.pdf)

```
로봇 PC (미니 PC)                 학습 PC · 클라우드                        로봇 PC
데이터 수집 → [⬇ LeRobot v3 zip] ──▶ 학습 (lerobot 0.4.4) → model zip ──▶ 홈 → 추론 → [⬆ 모델 zip 올리기]
```

## 어디서 학습할지 고르기

| 학습할 곳 | 방법 | 확인 상태 |
| --- | --- | --- |
| 로봇 PC 자체 (미니 PC · Intel GPU) | 홈 → **04 학습** 메뉴 (이 문서 필요 없음) | 미니 PC 실기 확인 (20000 step) |
| **Linux + NVIDIA GPU** (RTX 5090 등) | **A. 학습 웹** — 화면에서 올리기 · 학습 · model zip 받기 | 설치 확인 (5090), 긴 학습은 확인 필요 |
| 그 밖 — 클라우드 GPU · 다른 Linux · Windows (WSL2) · Mac | **B. lerobot 공식 명령** + `package_model.py` 로 model zip | 컨테이너 CPU 로 처음부터 끝까지 확인, GPU · OS 별은 확인 필요 |

어느 방법이든 순서는 같습니다: **① 데이터셋 zip 받기 → ② 학습 → ③ model zip 을 로봇에 올리기.**

> 예시의 데이터셋 이름은 `pick_cube` 입니다. 자기 데이터셋 이름으로 바꿔서 씁니다 (명령마다 `DS=pick_cube` 한 곳만 바꾸면 됨).

---

## ① 데이터셋 zip 받기 (로봇 PC)

1. 홈 → **03 데이터 수집** → 데이터셋을 고르고 **[⬇ LeRobot v3 zip]**.
   - 수집 화면의 데이터셋 칸 **[⬇ LeRobot v3 zip]** 도 같은 파일입니다.
2. 파일 이름: `pick_cube_lerobot.zip` · 안: `pick_cube/meta · data · videos` (LeRobot v3.0 형식, **저장한 성공 에피소드만**).
3. USB 메모리나 네트워크 공유로 학습 PC 에 복사합니다.

---

## ② -A. Linux + NVIDIA GPU — 학습 웹 (권장)

로봇 PC 의 학습 메뉴와 같은 화면을 학습 PC 에 띄웁니다.

### 준비 (처음 한 번)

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

### 학습 웹 켜기

긴 학습은 터미널이 끊겨도 계속 돌도록 **tmux 안에서** 켭니다 (SSH 가 끊기면 같이 꺼짐 — 82 % 에서 꺼진 적 있음).

```bash
tmux new -s train "cd ~/project/h2-motion-control && ./apps/trainer/start_trainer.sh"
```

- 브라우저: 학습 PC 에서 `http://localhost:50100/` · 다른 PC 에서 `http://<학습 PC IP>:50100/` (IP 는 학습 PC 에서 `hostname -I`)
- tmux 에서 빠져나오기 (학습은 계속): `Ctrl+B` 다음 `D` · 다시 보기: `tmux attach -t train`

### 학습 웹에서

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
4. 끝나면 **[⬇ model zip]** → 로봇 PC 로 복사 → ③.

- 학습이 끊기면 (PC 꺼짐 · 터미널 끊김) 작업이 **중단됨** 으로 남습니다 → **[이어서 학습]** (마지막 체크포인트부터) 또는 **[지금 마치기]** (그때까지로 model zip).

---

## ② -B. lerobot 공식 명령 — 클라우드 GPU · 그 밖의 PC

학습 웹 없이 lerobot 의 `lerobot-train` 을 직접 돌립니다. 학습 웹이 안에서 돌리는 명령과 같습니다.

### 준비 (처음 한 번)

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

### 데이터셋 풀기

`pick_cube_lerobot.zip` 을 `~/h2_train` 에 복사했다고 할 때:

```bash
mkdir -p ~/h2_train && cd ~/h2_train && unzip pick_cube_lerobot.zip
```

→ `~/h2_train/pick_cube/meta · data · videos`

### 학습

```bash
cd ~/h2_train && DS=pick_cube && HF_HUB_OFFLINE=1 lerobot-train \
  --dataset.repo_id=local/$DS --dataset.root=$PWD/$DS \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --batch_size=8 --steps=40000 --save_freq=5000 --num_workers=4 \
  --output_dir=$PWD/out_$DS --job_name=act_$DS --wandb.enable=false
```

- `--policy.device` 는 위 표대로 (`cuda` · `xpu` · `mps` · `cpu`).
- `--output_dir` 폴더 (`out_pick_cube`) 가 **이미 있으면 lerobot 이 시작을 거부**합니다. 새로 할 때는 지우거나 다른 이름으로.
- 긴 학습은 tmux 안에서 (②-A 참고). 결과: `out_pick_cube/checkpoints/<step>/pretrained_model/`.
- 끊겼을 때 이어서 (마지막 체크포인트부터, 학습 웹의 [이어서 학습] 과 같은 방식):

```bash
cd ~/h2_train && DS=pick_cube && HF_HUB_OFFLINE=1 lerobot-train \
  --config_path=$PWD/out_$DS/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

- ACT 외 정책: `--policy.type=diffusion` 등. smolvla · pi0 · pi05 처럼 사전학습 모델을 받는 정책은 인터넷이 필요하므로 `HF_HUB_OFFLINE=1` 을 빼고 `--policy.path=<Hub 모델 id>` 를 씁니다. 로봇에서는 ACT 외 정책은 CPU 로만 돌아 느립니다.

### model zip 만들기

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

---

## ③ 로봇에 올리기 · 점검 (로봇 PC)

1. model zip 을 로봇 PC (또는 로봇 PC 홈 화면을 연 브라우저 PC) 로 복사합니다.
2. 홈 → **05 추론** → **[⬆ 모델 zip 올리기]** → 모델 칸에 이름이 나타납니다.
3. 사용 가이드 **4. 추론** 순서대로: **② 실기 전 점검 — [안전 점검] 전부 PASS** → [오프라인 평가] → [가상으로 실행] → 실기.

---

## 맞춰야 하는 것

| 항목 | 내용 |
| --- | --- |
| lerobot | **0.4.4** (학습 PC = 로봇 PC) |
| 데이터셋 | LeRobot **v3.0** — 로봇 PC 의 [⬇ LeRobot v3 zip] 그대로 (안의 파일을 고치지 않음) |
| 관절 · 카메라 | state 16 · action 16 (관절 순서) · 카메라 이름 · 크기 · 30 fps 는 데이터셋에 고정 → 모델도 그대로. 로봇이 다르면 추론 시작 조건에서 거부 |
| h2_model.json | 학습 웹 · `package_model.py` 가 넣음. 없으면 추론 화면에 "관절 이름 정보 없음" 경고 · 영상 맞춤을 직접 골라야 함 |

## 확인한 것

- 2026-12-03 (컨테이너, CPU): **②-B 그대로** — zip 풀기 → `lerobot-train` (ACT, 20 step) → `package_model.py` → 런처 [모델 zip 올리기] → 안전 점검 **전부 PASS** · 오프라인 평가 끝까지.
- 미니 PC Intel GPU (학습 웹): 20000 step · loss 0.105 · 추론 · NPU 까지 (2026-11).
- RTX 5090: `train-cuda` 설치 · GPU 잡힘 확인. **5090 에서 긴 학습은 확인 필요.**
- Mac · Windows (WSL2) · 클라우드는 **확인 필요**.

## 문제 해결

| 증상 | 원인 · 할 일 |
| --- | --- |
| `install_lerobot.sh` — "conda 없음" | ②-A 준비의 Miniforge 설치 |
| torch 설치 후 GPU 가 안 잡힘 | `nvidia-smi` 의 CUDA Version 이 12.8 이상인지 (드라이버 업데이트) |
| lerobot 설치 — torch 버전 충돌 | torch 2.11 이상이 깔려 있음 → `pip install torch==2.10.0 torchvision==0.25.0` 을 먼저 |
| `lerobot-train` — output_dir 가 이미 있다는 에러 | `out_<이름>` 을 지우거나 다른 이름으로 (이어서 할 때는 `--resume=true` 명령) |
| 영상 디코딩 에러 (torchcodec · ffmpeg) | conda env 를 `ffmpeg<8` 과 같이 만들었는지 (②-B 준비 첫 명령) |
| 로봇 [모델 zip 올리기] — "lerobot 모델이 아님" | zip 안이 `<이름>/config.json · model.safetensors` 인지 — `package_model.py` 로 다시 |
| 추론 시작 조건 — 관절 순서가 다름 | 다른 로봇 · 다른 데이터셋으로 학습한 모델 — 이 로봇의 데이터셋으로 다시 학습 |
| GPU 메모리 부족 (out of memory) | `--batch_size` 를 줄임 (8 → 4) |

더 자세한 학습 웹 설명: [`apps/trainer/README.md`](../../apps/trainer/README.md)
