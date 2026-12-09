"""
policy.py — lerobot 정책 실행 (잡기 웹 pick_web 이 씀): 모델 폴더 → 추론 프로세스 (lerobot 가상환경) → 30 Hz → 팔 /stream + 그리퍼

  모델 = lerobot pretrained_model 폴더 (config.json · model.safetensors · policy_pre/postprocessor …) + h2_model.json (있으면)
    정책 종류 상관없음 (act · diffusion · smolvla · pi0 …) — 추론은 pitron/learning/lerobot_infer.py 가 lerobot 표준대로
    ACT 는 OpenVINO 로 (CPU · GPU · NPU), 나머지는 torch (CPU · Intel GPU xpu)
  저장: data/policies/<이름>/ (git 제외). 이 PC 에서 학습하면 자동으로 들어옴, 다른 PC 모델은 zip 으로 올림
  데이터셋은 안 씀 — 모델과 이 로봇의 약속은 state 16 (왼팔 7 · 왼 그리퍼 · 오른팔 7 · 오른 그리퍼) · action 16 · 카메라 이름

  한 틱 (30 Hz, 제어 루프)
    추론 요청이 없으면 지금 관측으로 하나 보냄 (영상은 모델 입력 크기로 camfit — 맞춤 방식은 h2_model.json fit, 없으면 화면에서 고름)
    답이 왔으면 그 action 으로 안전 필터 → 팔 14 축 /stream/cmd · 그리퍼 목표
    답이 아직이면 (chunk 를 새로 계산 중) 마지막 목표를 다시 보냄 = 그 자리에 멈춰 기다림 (arm_server 세션 유지)
  멈춤 (팔은 그 자리, 그리퍼는 그 상태 유지)
    · 팔 관절 출력이 모델의 학습 범위 (action min/max) 를 range_tol 넘게 벗어남 — 범위 안은 그대로, 약간 넘는 건 범위로 자름
      (그리퍼는 멈추지 않고 범위로 자르기만 — 그 뒤 Q_LO~Q_HI · 조임 제한 squeeze 가 따로 막음)
    · 한 틱에 지금 목표에서 jump_rad 넘게 바뀌는 관절 명령 · 출력에 NaN · inf
    · 집게 가운데 (지령 관절 FK) 가 작업 범위 밖 — config/local.yaml policy_tcp_box (없으면 이 검사 안 함)
    · 지령 ↔ 실측 관절 차이 > track_abort_deg (arm_server 응답)
    · 추론을 stall_s 넘게 기다림 · 최대 시간 · [정지]
  한 회 끝: min_run_s 지난 뒤 지령이 준비 자세 (양손) 에 hold_end_s 머묾 — 수집도 준비 자세에서 시작해 준비 자세로 끝남
"""
import json
import math
import os
import queue
import subprocess
import threading
import time

import cv2
import numpy as np

import os as _os, sys as _sys  # noqa: E401
_ROOT = _os.path.abspath(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", ".."))  # 저장소 루트 (pitron)
if _ROOT not in _sys.path:
    _sys.path.append(_ROOT)
from pitron.learning import camfit, lerobot_env  # noqa: E402
from pitron.learning.model_store import MODEL_DIR, NAME_RE, FILE_RE, install_zip  # noqa: E402,F401 — 모델 저장소 (런처와 공용)
import vr_settings  # noqa: E402 — 양팔 사이 · 뒤 한계는 VR 조작과 같은 기준 (웹 VR 설정)

HERE = os.path.dirname(os.path.abspath(__file__))
FPS = 30.0
STATE_DIM = 16
# 모델 state · action 16 → 팔 14 (제어 순서) · 그리퍼: (손, 팔 14 자리, action 팔 7 자리, action 그리퍼 자리)
PARTS = (("left", slice(0, 7), slice(0, 7), 7), ("right", slice(7, 14), slice(8, 15), 15))
ARM_IDX = list(range(0, 7)) + list(range(8, 15))   # action 16 중 팔 14 (범위 밖이면 멈춤)
GRIP_IDX = [7, 15]                                 # action 16 중 그리퍼 (범위로 자르기만)

TE_COEF = 0.01       # ACT temporal ensemble 계수 (ACT 논문 값) — 매 틱 다시 계산해 겹치는 chunk 를 평균 → chunk 이음매 점프 없앰
TE_SLOW_MS = 25.0    # 이보다 느리면 30 Hz (33 ms) 에 못 맞춤 — 팔이 녹화보다 느리게 · 멈칫하며 움직임 (경고)
CAM_STALE_S = 0.3    # 카메라 프레임이 이보다 오래되면 (카메라 멈춤) 추론하지 않고 멈춤
PATH_STEP = 0.05     # 지금 목표 → 새 목표 직선 중간을 이 간격 [rad] 마다 검사 (한 틱 점프 상한 jump_rad 0.15 → 중간 최대 2 곳)

DEFAULTS = {
    "max_s": 120.0,          # 최대 실행 시간 [s] — 수집 에피소드가 길면 (1 분 넘음) 그보다 여유 있게
    "stall_s": 15.0,         # 추론 답을 이만큼 못 받으면 멈춤 [s] (그동안 팔은 제자리)
    "range_tol": 0.15,       # 학습 범위 밖 허용 [rad] — 넘으면 멈춤 (안쪽은 범위로 자름)
    "jump_rad": 0.15,        # 한 틱에 지금 목표에서 이보다 크게 바뀌는 관절 명령 → 멈춤 (학습 범위 안이어도 튀는 출력)
                             #   VR 수집 0.3 rad/s = 한 틱 0.01 rad — 15 배 여유. 작아서 중간 경로도 끝 목표 검사로 덮임
    "track_abort_deg": 15.0,
    "server_max_vel": 0.3,   # arm_server /stream 관절 속도 상한 [rad/s] — 기본 (추론 화면에서 고름: 수집 때 VR 관절 속도와 같게)
    "hold_end_s": 1.0,       # 준비 자세에 이만큼 머물면 한 회 끝
    "min_run_s": 8.0,        # 시작 직후는 끝 판정 안 함 (시작도 준비 자세라서)
    "repeat_gap_s": 2.0,     # 반복 실행: 한 회가 정상으로 끝난 뒤 다음 회까지 쉬는 시간 [s]
    "repeat_max": 20,        # 반복 실행: 최대 회수 (안전)
}
LOAD_TIMEOUT_S = 600.0     # 모델 불러오기 (OpenVINO 변환 · GPU 컴파일 포함) 최대 [s]
END_OK = "준비 자세 도착"   # 이 이유로 끝난 회만 다음 회로 이어감 (안전 필터 · 정지 · 오류 · 최대 시간은 멈춤)


# ---------------- 모델 파일 ----------------
def _read(p):
    try:
        with open(p, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def model_info(name):
    d = os.path.join(MODEL_DIR, name)
    cfg = _read(os.path.join(d, "config.json"))
    if not cfg or not os.path.isfile(os.path.join(d, "model.safetensors")):
        return None
    h2 = _read(os.path.join(d, "h2_model.json")) or {}
    feats = cfg.get("input_features") or {}
    cams = {k.split(".", 2)[-1]: f"{v['shape'][2]}×{v['shape'][1]}" for k, v in feats.items()
            if k.startswith("observation.images.") and len(v.get("shape", [])) == 3}
    return {"name": name, "policy": cfg.get("type"), "cameras": cams,
            "state_dim": ((feats.get("observation.state") or {}).get("shape") or [None])[0],
            "action_dim": (((cfg.get("output_features") or {}).get("action") or {}).get("shape") or [None])[0],
            "dataset": h2.get("dataset"), "episodes": h2.get("dataset_episodes"), "step": h2.get("step"), "task": h2.get("task"),
            "fit": h2.get("fit"), "trained": h2.get("trained"), "has_h2": bool(h2)}


VEL_MIN, VEL_MAX = 0.05, 1.5    # 추론 관절 속도 상한 고를 수 있는 범위 [rad/s] (VR 조작 상한과 같음 — xr_real MAX_VEL_CAP)


def collect_vel(dataset):
    """그 데이터셋을 수집할 때 쓴 VR 관절 속도 (에피소드 meta max_vel 중 가장 많은 값) 또는 None (이 PC 에 없음).
    2026-12-09: 1.0 rad/s 로 수집한 모델을 0.3 으로 추론 → 팔이 학습 때보다 3 배 넘게 느리게 잘림."""
    if not dataset:
        return None
    try:
        from pitron import paths
        import collections
        import glob
        root = os.path.join(paths.data_dir("datasets", legacy="gripper/data"), str(dataset), "episodes")
        c = collections.Counter()
        for m in glob.glob(os.path.join(root, "*", "meta.json")):
            v = (_read(m) or {}).get("max_vel")
            if isinstance(v, (int, float)):
                c[round(float(v), 2)] += 1
        return c.most_common(1)[0][0] if c else None
    except Exception:  # noqa: BLE001
        return None


def models():
    if not os.path.isdir(MODEL_DIR):
        return []
    return [m for m in (model_info(n) for n in sorted(os.listdir(MODEL_DIR)) if NAME_RE.match(n)) if m]


# ---------------- 추론 프로세스 ----------------
class Infer:
    """pitron/learning/lerobot_infer.py 를 lerobot 가상환경에서 띄우고 stdin/stdout 으로 주고받음."""

    def __init__(self, name, device, task="", fit=None, smooth=None, n_steps=0):
        d = os.path.join(MODEL_DIR, name)
        cfg = _read(os.path.join(d, "config.json")) or {}
        self.h2 = _read(os.path.join(d, "h2_model.json")) or {}
        py = lerobot_env.python()
        if not os.path.isfile(py):
            raise RuntimeError(lerobot_env.missing_msg(py))
        ptype = cfg.get("type")
        if ptype == "act":
            args = ["--backend", "openvino", "--ov-device", device]
        elif device != "CPU":
            # ACT 외 정책은 torch 로 — Intel GPU torch 추론은 확인 전 (학습 때 GPU 최대 클럭에서 PC 멈춤 기록 2026-11-10, 로봇이 움직이는 중이면 위험)
            raise RuntimeError(f"ACT 외 정책 ({ptype}) 은 CPU 로만 — Intel GPU (torch) 추론은 확인 전. 장치를 CPU 로")
        else:
            args = ["--backend", "torch", "--device", "cpu"]
        self.smooth = (ptype == "act") if smooth is None else bool(smooth)    # 기본: ACT 는 켬
        if self.smooth:
            if ptype != "act":
                raise RuntimeError(f"부드럽게 이어 붙이기 (temporal ensemble) 는 ACT 만 — 이 모델은 {ptype}")
            args += ["--temporal-ensemble", str(TE_COEF)]
        n_steps = int(n_steps or 0)
        if n_steps > 0:                               # chunk 에서 앞의 n 개만 쓰고 다시 계산 (부드럽게를 끈 때만 — 켜면 1 고정)
            if self.smooth:
                raise RuntimeError("부드럽게 이어 붙이기를 켜면 chunk 실행 개수는 1 고정 — 개수를 고르려면 부드럽게를 끄세요")
            args += ["--n-action-steps", str(n_steps)]
        self.task = task or self.h2.get("task") or ""
        self.fit = fit or self.h2.get("fit") or "stretch"
        self.name, self.device, self.ptype = name, device, ptype
        self.lk = threading.Lock()
        self.dead = None                              # 응답 시간을 넘겨 끈 이유 (그 뒤로는 다시 불러와야 함)
        self.proc = subprocess.Popen([py, "-u", "-m", "pitron.learning.lerobot_infer", "--model", d, "--task", self.task] + args,
                                     cwd=_ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     env={**os.environ, "HF_HUB_OFFLINE": "1"})
        self.err_tail = []
        self.q = queue.Queue()
        threading.Thread(target=self._stderr, daemon=True).start()
        threading.Thread(target=self._stdout, daemon=True).start()
        info = self._read(LOAD_TIMEOUT_S)
        if not info.get("ok"):
            self.close()
            raise RuntimeError(info.get("err") or "추론 프로세스 시작 실패")
        self.info = info
        if info["state_dim"] != STATE_DIM or info["action_dim"] != STATE_DIM:
            self.close()
            raise RuntimeError(f"이 로봇은 state · action 16 — 모델은 state {info['state_dim']} · action {info['action_dim']}")
        self.cams = info["cams"]
        self.a_min = np.asarray(info["a_min"]) if info.get("a_min") else None
        self.a_max = np.asarray(info["a_max"]) if info.get("a_max") else None

    def _stderr(self):
        for ln in self.proc.stderr:
            ln = ln.decode(errors="replace").rstrip()
            if ln:
                self.err_tail = (self.err_tail + [ln])[-20:]

    def _stdout(self):
        """응답 줄 (@@json) 을 큐로 — 기다리는 쪽이 시간 제한을 둘 수 있게."""
        for ln in self.proc.stdout:
            ln = ln.decode(errors="replace")
            if ln.startswith("@@"):
                try:
                    self.q.put(json.loads(ln[2:]))
                except ValueError:
                    pass
        tail = next((t for t in reversed(self.err_tail) if "Error" in t), self.err_tail[-1] if self.err_tail else "")
        self.q.put({"ok": False, "err": f"추론 프로세스 끝남 {tail}"[-400:], "_eof": True})

    def _read(self, timeout):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            self.kill(f"추론 프로세스가 {timeout:.0f} 초 안에 답하지 않음 — 모델을 다시 불러오세요")
            return {"ok": False, "err": self.dead}

    def kill(self, why):
        """응답이 엇갈리지 않게 프로세스를 끔 (늦게 온 답이 다음 요청의 답으로 읽히지 않게)."""
        if self.dead is None:
            self.dead = why
        try:
            self.proc.kill()
        except Exception:  # noqa: BLE001
            pass

    def alive(self):
        return self.dead is None and self.proc.poll() is None

    def _call(self, head, payload=b"", timeout=10.0):
        if not self.lk.acquire(timeout=timeout):
            raise RuntimeError("추론 프로세스가 다른 요청을 처리 중 (응답 없음)")
        try:
            if not self.alive():
                raise RuntimeError(self.dead or "추론 프로세스가 끝남 — 모델을 다시 불러오세요")
            self.proc.stdin.write((json.dumps(head) + "\n").encode() + payload)
            self.proc.stdin.flush()
            r = self._read(timeout)
        finally:
            self.lk.release()
        if not r.get("ok"):
            raise RuntimeError(r.get("err") or "추론 실패")
        return r

    def reset(self):
        self._call({"op": "reset"})

    def act(self, state, rgb_list, timeout=60.0):
        """state (16,) · 모델 카메라 순서의 RGB uint8 → (action (16,), ms)"""
        payload = b"".join(np.ascontiguousarray(im, np.uint8).tobytes() for im in rgb_list)
        r = self._call({"op": "act", "state": [float(x) for x in state]}, payload, timeout)
        return np.asarray(r["action"], dtype=float), r.get("ms")

    def prep(self, name, bgr):
        """수집과 같게: camfit (모델 입력 크기 · 맞춤 방식) → JPEG q90 한 번 → RGB."""
        c = next(c for c in self.cams if c["name"] == name)
        bgr = camfit.fit(bgr, c["w"], c["h"], self.fit)
        ok, b = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if ok:
            bgr = cv2.imdecode(b, cv2.IMREAD_COLOR)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        try:
            if self.alive() and self.lk.acquire(timeout=1.0):
                try:
                    self.proc.stdin.write(b'{"op":"quit"}\n')
                    self.proc.stdin.flush()
                finally:
                    self.lk.release()
            self.proc.wait(3)
        except Exception:  # noqa: BLE001
            self.proc.kill()


class PolicyStop(Exception):
    """정책 실행을 멈추는 이유 (안전 필터 · 정지 · 끝)."""


class PolicyRunner:
    """pick_web Runner 와 붙어 동작: r.cam · r.wrist · r.grip · r.mdl · r.cam_pitch(실측) · r.say."""

    def __init__(self, r, pc):
        self.r, self.pc = r, pc
        self.squeeze_q = float(pc.P["squeeze_mm"]) / pc.MM_PER_RAD     # 그리퍼를 지금 손가락보다 이만큼만 더 조임 (≈ 8 mm, VR 조작과 같음)
        self.mdl = pc.Model()            # 안전 검사 전용 모델 — 화면 · 상태 스레드와 pinocchio Data 를 같이 쓰지 않음 (검사 값이 섞이지 않게)
        self.policy = None
        self.cfg = dict(DEFAULTS)
        self.th = None
        self.stop_evt = threading.Event()
        self.run_lk = threading.Lock()                # start · stop 을 한 번에 하나씩 (반복 대기 중 [시작] 과 겹치지 않게)
        self.gen = 0                                  # 반복 세대 — [시작] · [정지] · 불러오기 때 바뀜. 대기 중인 다음 회는 세대가 같을 때만 시작
        self.user_stop = False
        self.state = {"running": False, "step": 0, "infer_ms": None, "why_end": "", "phase": ""}
        box = lerobot_env.local_cfg().get("policy_tcp_box") or {}
        self.tcp_box = {s: (np.asarray(box[s]["min"], float), np.asarray(box[s]["max"], float))
                        for s in ("left", "right") if isinstance(box.get(s), dict)}

    def load(self, name, device, task="", fit=None, smooth=None, n_steps=0):
        if self.running():
            raise RuntimeError("정책 실행 중")
        self.gen += 1                                 # 반복 대기 중이던 다음 회 (옛 모델) 를 무효로
        if self.state.get("waiting_next"):
            self.state.update(waiting_next=False, phase="", why_end=f"{self.state.get('why_end', '')} · 반복 멈춤 (모델 바꿈)")
        if fit and fit not in camfit.MODES:
            raise ValueError(f"맞춤 방식 {fit}")
        if self.policy is not None:
            self.policy.close()
        self.policy = None
        self.policy = Infer(name, device, task, fit, smooth, n_steps)
        self.policy.collect_vel = collect_vel(self.policy.h2.get("dataset"))
        return self.info()

    def info(self):
        p = self.policy
        if p is None:
            return None
        i = p.info
        return {"name": p.name, "device": p.device, "policy": p.ptype, "backend": i.get("backend"),
                "cameras": [c["name"] for c in p.cams], "sizes": {c["name"]: f"{c['w']}×{c['h']}" for c in p.cams},
                "fit": p.fit, "task": p.task, "chunk": i.get("n_action_steps"), "chunk_size": i.get("chunk_size"), "smooth": p.smooth, "load_s": i.get("load_s"),
                "infer_ms": i.get("infer_ms"), "ov_diff": i.get("ov_diff"), "episodes": p.h2.get("dataset_episodes"),
                "steps": p.h2.get("step"), "dataset": p.h2.get("dataset"), "has_h2": bool(p.h2),
                "collect_vel": getattr(p, "collect_vel", None), "max_vel": self.cfg["server_max_vel"],
                "tcp_box": bool(self.tcp_box)}

    def running(self):
        return self.th is not None and self.th.is_alive()

    # ----- 시작 조건 -----
    def check(self):
        """→ 문제 목록 (빈 목록이면 시작 가능)."""
        r, p, bad = self.r, self.policy, []
        if p is None:
            return ["모델을 불러오지 않음"]
        if not p.alive():
            return [p.dead or "추론 프로세스가 끝남 — 모델을 다시 불러오세요"]
        if r.busy() or self.running():
            bad.append("다른 동작 중")
        if r.rec.active or r.rec.pending is not None:
            bad.append("녹화 중 · 저장 결정 대기")
        names = r.wrist.names() if r.wrist else []
        miss = [c["name"] for c in p.cams if c["name"] != "body" and c["name"] not in names]
        if miss:
            bad.append(f"카메라 없음: {miss}")
        sn = p.h2.get("state_names")
        if sn and list(sn) != list(r.rec_state_names()):
            bad.append("모델 관절 순서가 이 로봇과 다름 (h2_model.json state_names)")
        q = self.meas_arm()
        if q is None:
            bad.append("팔 실측 없음 (rt/lowstate · arm_server)")
        if self.grip_q() is None:
            bad.append("그리퍼 상태 없음")
        if q is not None:
            qm = self.mdl.to_model(q)
            off = [("왼팔" if s == "left" else "오른팔") for s in self.pc.SIDES if not self.pc.at_ready(self.mdl, qm, s)]
            if off:
                bad.append(f"{' · '.join(off)} 이 준비 자세가 아님 — 먼저 [준비 자세로] (수집과 같은 시작)")
        return bad

    def warnings(self):
        """시작은 되지만 알아 둘 것."""
        p, w = self.policy, []
        if p is None:
            return w
        if not p.h2.get("state_names"):
            w.append("관절 이름 정보 없음 (h2_model.json) — 이 로봇 데이터셋으로 학습한 모델인지 확인")
        if not self.tcp_box:
            w.append("작업 범위 (policy_tcp_box) 설정 없음 — 집게 위치 범위 검사 안 함")
        ms = p.info.get("infer_ms")
        if p.smooth and ms is not None and ms > TE_SLOW_MS:
            w.append(f"부드럽게 이어 붙이기 켬 — 추론 {ms:.0f} ms 라 30 Hz 에 못 맞춤 → 팔이 녹화보다 느리게 · 멈칫하며 움직임 (장치 NPU 권장)")
        if p.ptype == "act" and not p.smooth:
            w.append("부드럽게 이어 붙이기 끔 — chunk 가 바뀔 때 팔 목표가 튀어 점프 검사로 멈출 수 있음")
        cp = self.r.cam_pitch.read() if self.r.cam_pitch else None      # 경고만 (시작은 막지 않음, 2026-12-02)
        if cp is not None and abs(cp["diff"]) > 1.0:
            w.append(f"카메라 숙임 기준과 {cp['diff']:+.2f}° — 모델 입력 영상이 수집 때와 다를 수 있음 (거치대를 맞추는 것을 권장)")
        if p.a_min is None:
            w.append("모델에 action 범위 통계 없음 — 범위 검사 안 함")
        return w

    def meas_arm(self):
        q = self.r.cam_pitch.arm_now() if self.r.cam_pitch else None
        return q if q is not None else self.r.arm_q

    def grip_q(self):
        out = {}
        for side, *_ in PARTS:
            g = self.r.grip.state(side)
            if g is None or g.get("q") is None:
                return None
            out[side] = g["q"]
        return out

    def body_check(self, qm, cfg):
        """지령 자세 → 문제 (몸통 · 다른 팔 · 뒤 한계) 또는 "". 값은 VR 조작과 같음 (VR 설정 body_clear_m · arm_clear_m · back_limit_m)."""
        mdl = self.mdl
        for side in self.pc.SIDES:
            g = mdl.body_clear(qm, side)                          # 팔 겉면 ↔ 몸 겉면 실제 거리 (아래 값)
            if g < float(cfg["body_clear_m"]):
                _, part, pt = mdl.body_clear(qm, side, detail=True)
                return f"{side} 몸통 {g * 100:.1f} cm ({part} ↔ {mdl.body_region(pt)})"
            back = mdl.arm_back(qm, side)                         # 팔 겉면 가장 뒤
            if back < float(cfg["back_limit_m"]):
                return f"{side} 뒤로 {back * 100:.1f} cm"
        ag = mdl.arm_clear(qm)                                    # 양팔 겉면 사이 (구 묶음)
        if ag < float(cfg["arm_clear_m"]):
            return f"양팔 사이 {max(ag, 0.0) * 100:.1f} cm"
        return ""

    @staticmethod
    def state16(q14, gq):
        """팔 14 (제어 순서) + {손: 그리퍼 q} → state 16 (녹화 순서와 같음)"""
        return np.r_[q14[0:7], gq["left"], q14[7:14], gq["right"]]

    # ----- 실행 -----
    def start(self, repeat=False, run_no=1, gen=None, max_vel=None):
        """repeat: 한 회가 '준비 자세 도착' 으로 끝나면 repeat_gap_s 쉬고 다음 회를 자동으로 (시작 조건을 매번 다시 검사).
        안전 필터 · [정지] · 오류 · 최대 시간으로 끝나면 반복도 멈춤. 최대 repeat_max 회."""
        with self.run_lk:
            if self.running():
                raise RuntimeError("정책 실행 중")
            if run_no > 1 and (self.user_stop or gen != self.gen):   # 반복 대기 중 [정지] · 새 [시작] · 불러오기 — 옛 다음 회는 안 함
                return False
            bad = self.check()
            if bad:
                raise RuntimeError("; ".join(bad))
            if run_no == 1:
                if max_vel is not None:               # 관절 속도 상한 (반복의 다음 회도 같은 값)
                    v = float(max_vel)
                    if not (VEL_MIN <= v <= VEL_MAX):
                        raise RuntimeError(f"관절 속도 {VEL_MIN} ~ {VEL_MAX} rad/s")
                    self.cfg["server_max_vel"] = v
                self.user_stop = False
                self.gen += 1                         # 사람이 누른 [시작] — 대기 중이던 옛 다음 회를 무효로
            self.repeat = bool(repeat)
            vr = vr_settings.get()
            self.cfg.update(arm_clear_m=vr["arm_clear_m"], back_limit_m=vr["back_limit_m"], body_clear_m=vr["body_clear_m"])
            self.stop_evt.clear()
            self.state = {"running": True, "step": 0, "infer_ms": None, "why_end": "", "phase": "정책", "wait_s": 0.0,
                          "run_no": run_no, "repeat": self.repeat, "max_vel": self.cfg["server_max_vel"]}
            self.th = threading.Thread(target=self._run, daemon=True)
            self.th.start()
            return True

    def stop(self):
        with self.run_lk:
            self.user_stop = True            # 반복 중이면 다음 회도 안 함
            self.gen += 1
            self.repeat = False
            self.stop_evt.set()
            if self.state.get("waiting_next"):
                self.state.update(waiting_next=False, phase="", why_end=f"{self.state.get('why_end', '')} · 반복 멈춤 (정지)")

    def _next_run(self, run_no, gen):
        r = self.r
        t_end = time.time() + float(self.cfg["repeat_gap_s"])
        while time.time() < t_end:
            if self.user_stop or gen != self.gen:
                return
            time.sleep(0.1)
        try:
            if not self.start(repeat=True, run_no=run_no, gen=gen):
                return
            r.say(f"정책 반복 — {run_no} 회째 시작")
        except Exception as e:  # noqa: BLE001 — 시작 조건 · 그 밖의 오류 모두: 대기 표시를 풂 (안 풀면 [시작] 이 계속 꺼져 있음)
            self.state.update(waiting_next=False, phase="", why_end=f"{self.state.get('why_end', '')} · 반복 멈춤: {e}")
            r.say(f"정책 반복 멈춤 — 시작 조건: {e}")

    def _observe(self):
        """→ (state 16, 모델 카메라 순서 RGB 목록) 또는 None"""
        r, p = self.r, self.policy
        q, gq = self.meas_arm(), self.grip_q()
        if q is None or gq is None:
            return None
        imgs = []
        now = time.time()
        for c in p.cams:
            img, t = r.cam.frame() if c["name"] == "body" else r.wrist.frame(c["name"])
            if img is None or (t and now - t > CAM_STALE_S):   # 멈춘 카메라 (마지막 프레임이 남아 있음) 로는 추론하지 않음
                return None
            imgs.append(p.prep(c["name"], img))
        return self.state16(np.asarray(q, float), gq), imgs

    def _ask(self, box):
        """추론 한 번 (스레드) → box['a'] 또는 box['err']"""
        try:
            obs = self._observe()
            if obs is None:
                box["err"] = "팔 · 그리퍼 실측 또는 카메라 영상 끊김"
                return
            box["a"], ms = self.policy.act(*obs)
            self.state["infer_ms"] = ms
        except Exception as e:  # noqa: BLE001
            box["err"] = f"추론 오류 {type(e).__name__}: {e}"

    def _run(self):
        r, pc, p, cfg = self.r, self.pc, self.policy, self.cfg
        why = "끝"
        tok = None
        th = None
        try:
            p.reset()
            b = pc.call("/stream/begin", {"max_vel": float(cfg["server_max_vel"])})
            tok = b["token"]
            target = np.radians(np.asarray(b["target_deg"], dtype=float))      # 팔 14 축
            pc.LAST_CMD.update(q=target.copy(), t=time.time())
            r.say(f"정책 시작 {p.name} ({p.ptype}, {p.info.get('backend')} {p.device}, 첫 추론 {p.info.get('infer_ms')} ms, "
                  f"관절 {float(cfg['server_max_vel']):.2f} rad/s)")
            t_start = time.time()
            t_near = None
            nxt = time.time()
            box, th, t_wait = None, None, None
            while True:
                nxt += 1 / FPS
                if self.stop_evt.is_set():
                    raise PolicyStop("정지")
                if time.time() - t_start > cfg["max_s"]:
                    raise PolicyStop(f"최대 시간 {cfg['max_s']:.0f} 초")
                if th is None:                                  # 요청 하나 보냄 (한 틱에 최대 하나)
                    box = {}
                    th = threading.Thread(target=self._ask, args=(box,), daemon=True)
                    th.start()
                    t_wait = time.time()
                    th.join(max(0.0, nxt - time.time() - 0.003))
                a = None
                if not th.is_alive():
                    if box.get("err"):
                        raise PolicyStop(box["err"])
                    a, th = box["a"], None
                    self.state["wait_s"] = 0.0
                    if a.shape != (STATE_DIM,) or not np.all(np.isfinite(a)):
                        raise PolicyStop("정책 출력에 NaN · inf (또는 크기 이상) — 멈춤")
                else:
                    w = time.time() - t_wait
                    self.state["wait_s"] = round(w, 1)
                    if w > cfg["stall_s"]:
                        raise PolicyStop(f"추론 답을 {w:.0f} 초 못 받음")
                if a is None:                                   # 계산 중 — 마지막 목표 그대로 다시 보냄 (제자리)
                    rr = pc.call("/stream/cmd", {"token": tok, "deg": np.degrees(target).tolist()}, timeout=1.0)
                    lag = float(np.max(np.abs(np.asarray(rr["target_deg"]) - np.asarray(rr["meas_deg"]))))
                    if lag > cfg["track_abort_deg"]:            # 기다리는 동안에도 걸림 · 부딪힘 검사
                        raise PolicyStop(f"지령 ↔ 실측 {lag:.0f}° — 걸렸거나 부딪힘 (추론 기다리는 중)")
                    time.sleep(max(0.0, nxt - time.time()))
                    continue
                # 안전 필터
                if p.a_min is not None:
                    over = np.maximum(p.a_min - a, a - p.a_max)[ARM_IDX]          # 팔만 — 그리퍼는 아래에서 자르기만
                    if np.max(over) > cfg["range_tol"]:
                        k = ARM_IDX[int(np.argmax(over))]
                        raise PolicyStop(f"정책 출력이 학습 범위 밖 ({r.rec_state_names()[k]} {math.degrees(float(np.max(over))):.0f}° 넘음)")
                    a = np.clip(a, p.a_min, p.a_max)
                cmd = target.copy()
                for _, csl, asl, _ in PARTS:
                    cmd[csl] = a[asl]
                jmp = np.abs(cmd - target)
                if float(np.max(jmp)) > cfg["jump_rad"]:      # 30 Hz 한 틱에 크게 튀는 명령 (arm_server 속도 제한만 믿지 않음)
                    k = int(np.argmax(jmp))
                    raise PolicyStop(f"정책 출력이 한 틱에 {math.degrees(jmp[k]):.0f}° 점프 (관절 {k}) — 멈춤")
                mdl = self.mdl
                qm = mdl.to_model(cmd)
                why_body = self.body_check(qm, cfg)            # 몸통 · 양팔 사이 · 뒤 한계 (VR 조작과 같은 기준)
                if not why_body:                                # 가는 길 (지금 목표 → 새 목표 직선, arm_server 가 그 위로만 감) 중간도
                    q0 = mdl.to_model(target)
                    n = int(math.ceil(float(np.max(np.abs(qm - q0))) / PATH_STEP))
                    for k in range(1, n):
                        w = self.body_check(q0 + (qm - q0) * (k / n), cfg)
                        if w:
                            why_body = "가는 길: " + w
                            break
                if why_body:
                    raise PolicyStop(f"{why_body} — 멈춤")
                for side, *_ in PARTS:                          # 손마다: 작업 범위
                    T = mdl.tcp(qm, side)
                    if side in self.tcp_box:
                        lo, hi = self.tcp_box[side]
                        if np.any(T.translation < lo) or np.any(T.translation > hi):
                            raise PolicyStop(f"{side} 집게 가운데 {np.round(T.translation, 3).tolist()} 가 작업 범위 밖")
                if self.stop_evt.is_set():                     # 검사하는 사이에 [정지] — 이 틱 팔 명령도 안 보냄
                    raise PolicyStop("정지")
                rr = pc.call("/stream/cmd", {"token": tok, "deg": np.degrees(cmd).tolist()}, timeout=1.0)
                target = np.radians(np.asarray(rr["target_deg"], dtype=float))
                pc.LAST_CMD.update(q=target.copy(), t=time.time())
                lag = float(np.max(np.abs(np.asarray(rr["target_deg"]) - np.asarray(rr["meas_deg"]))))
                if lag > cfg["track_abort_deg"]:
                    raise PolicyStop(f"지령 ↔ 실측 {lag:.0f}° — 걸렸거나 부딪힘")
                grip_cmd = {}
                for side, _, _, gi in PARTS:                   # 그리퍼: 지금 손가락보다 squeeze 만큼만 더 조임 (물건에 막혀 계속 힘이 걸리지 않게)
                    gs = r.grip.state(side) or {}
                    if gs.get("q") is None:                    # 상태를 모르면 조임 제한을 못 씀 → 그리퍼 명령 없이 멈춤
                        raise PolicyStop(f"{side} 그리퍼 상태 끊김 — 조임 제한을 못 써서 멈춤")
                    grip_cmd[side] = float(np.clip(max(float(a[gi]), float(gs["q"]) - self.squeeze_q), pc.Q_LO, pc.Q_HI))
                if self.stop_evt.is_set():                     # 검사 사이에 [정지] — 그리퍼 명령도 안 보냄
                    raise PolicyStop("정지")
                for side, gq in grip_cmd.items():
                    r.grip.set(side, gq)
                self.state["step"] += 1
                if time.time() - t_start > cfg["min_run_s"]:  # 끝 판정: 지령이 양손 준비 자세에 머묾
                    near = all(pc.at_ready(mdl, qm, s) for s in pc.SIDES)
                    t_near = (t_near or time.time()) if near else None
                    if t_near and time.time() - t_near > cfg["hold_end_s"]:
                        raise PolicyStop(f"{END_OK} — 한 회 끝")
                time.sleep(max(0.0, nxt - time.time()))
                if time.time() - nxt > 0.3:
                    nxt = time.time()
        except PolicyStop as e:
            why = str(e)
        except Exception as e:  # noqa: BLE001
            why = f"오류 {type(e).__name__}: {e}"
        finally:
            if tok:
                try:
                    pc.call("/stream/end", {"token": tok}, timeout=2.0)
                except Exception:  # noqa: BLE001
                    pass
            self.stop_evt.set()
            if th is not None and th.is_alive() and why.startswith("추론 답을"):
                # 추론 무응답 (멈춘 프로세스) — 끔. [정지] · 다른 이유면 그 답은 기다리던 스레드가 받고 버림 (팔 명령 안 됨)
                p.kill("추론 답이 없어 추론 프로세스를 끔 — 모델을 다시 불러오세요")
                why += " · 추론 프로세스를 끔 (다시 불러오기 필요)"
            run_no = int(self.state.get("run_no", 1))
            self.state.update(running=False, why_end=why, phase="", wait_s=0.0)
            r.say(f"정책 끝 — {why} (팔은 그 자리, 그리퍼는 그 상태)")
            if getattr(self, "repeat", False) and not getattr(self, "user_stop", False):
                if why.startswith(END_OK) and run_no < int(self.cfg["repeat_max"]):
                    self.state.update(phase=f"다음 회 대기 ({self.cfg['repeat_gap_s']:.0f} 초)", waiting_next=True)
                    threading.Thread(target=self._next_run, args=(run_no + 1, self.gen), daemon=True).start()
                else:
                    self.state.update(why_end=why + (" · 반복 멈춤" if not why.startswith(END_OK) else f" · 반복 {run_no} 회 끝 (최대)"))
