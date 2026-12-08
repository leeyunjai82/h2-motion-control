"""
recorder.py — 그리퍼 잡기 웹(pick_web)의 잡기 1 회 = ACT 에피소드 1 개 녹화 (30 Hz)

  <data>/<dataset>/info.json                        format, cameras{이름: {w,h}}, fit, task, state_names, fps, 만든 때
  <data>/<dataset>/episodes/ep_000001/episode.npz   t(N,) · state(N,16) · action(N,16) · tcp(N,6) · stage(N,) ·
                                                    jpeg_<카메라>(M,) uint8 (JPEG 이어 붙임) · jpeg_off_<카메라>(N+1,)
  <data>/<dataset>/episodes/ep_000001/meta.json     format, ok, result, side, fps, n, cameras, state_names, stages, plan, close

  state  = [왼팔 7 실측 rad, 왼 그리퍼 q 실측, 오른팔 7 실측, 오른 그리퍼 q 실측]   (한 손 학습은 학습기에서 골라 씀)
  action = [왼팔 7 지령,      왼 그리퍼 목표,   오른팔 7 지령,  오른 그리퍼 목표]   (지령 = arm_server /stream 으로 보낸 값)
  tcp    = 왼 · 오른 집게 가운데 (실측 관절 FK, pelvis) — 학습 안 씀, 안전 필터 · 분석용
  카메라 = body (D435i 컬러, 반 해상도) + 손목 카메라 (gripper.yaml wrist_cams, 있는 것만). 데이터셋 안에서는 같은 구성만 허용
  npz 는 pickle 없이 (allow_pickle=False 로 엶)
  카메라 크기 · 맞춤 방식 (camfit: crop · pad · stretch) · 작업 설명은 데이터셋을 처음 만들 때 정하고 그 뒤로 고정 (작업 설명만 바꿀 수 있음)
  <data>/<dataset>/lerobot/                         LeRobot v3.0 (성공 에피소드만, lerobot_sync 가 맞춤) — 다운로드 · 학습은 이것
"""
import datetime
import json
import os
import re
import threading
import time
import zipfile

import cv2
import numpy as np

from pitron import paths
from pitron.learning import camfit, formats

EP_FORMAT = formats.DATASET_FORMAT
FPS = formats.FPS
JPEG_Q = 90
STALE_IMG_S = 0.25     # 카메라 프레임이 이보다 오래되면 '멈춘 프레임' 으로 셈 (녹화 품질)
MAX_GAP_WARN_S = 0.25  # 기록한 프레임 사이 간격이 이보다 크면 저장 화면에 경고 (30 Hz = 0.033 초)
SKIP_WARN = 10         # 빠진 틱이 이보다 많으면 경고
STALE_WARN = 10        # 멈춘 카메라 프레임이 이보다 많으면 경고
DATA_DIR = paths.data_dir("datasets", legacy="gripper/data")   # data/datasets (git 제외)
NAME_RE = formats.DATASET_NAME_RE
EP_RE = formats.EPISODE_RE


# ---------------- 손목 카메라 (USB UVC, OpenCV) ----------------
SIZES = ((320, 240), (640, 480), (800, 600), (640, 360))   # 손목 카메라 시도 순서 (size 를 주면 그 크기 먼저) — 그 크기 · 25 fps 이상으로 연 첫 값
WRONG_CAM = ("RealSense",)   # 손목 카메라 자리에 이 이름의 장치가 잡히면 열지 않음 — 2026-12-08 실기: by-path 'usb-0:2' 가
                             #   머리 카메라 (RealSense, USB3 쪽 같은 포트 번호) 를 가리켜 3 초마다 크기를 바꿔 보다가 RealSense 가 USB 에서 끊김
RETRY_BAD_S = 30.0           # 장치는 있는데 못 열었거나 맞는 크기가 없을 때 다시 시도 간격 [s] (다른 장치를 3 초마다 두드리지 않게)
SYS_V4L = "/sys/class/video4linux"


def resolve_cam(dev):
    """설정 값 (번호 또는 /dev/v4l/by-path/… 경로) → (열 경로, 장치 이름 또는 None).
    'pci-…-usb-0:N:…' 경로는 같은 포트 번호의 USB2 · USB3 장치가 같은 이름을 나눠 씀 (udev) — USB2 전용 'usbv2' 경로가 있으면 그쪽을 씀
    (손목 카메라는 USB2). 장치 이름 = /sys/class/video4linux/videoN/name."""
    d = str(dev)
    if d.isdigit():
        node = f"video{int(d)}"
    else:
        if "-usb-" in d:
            alt = d.replace("-usb-", "-usbv2-", 1)
            if os.path.exists(alt):
                d = alt
        node = os.path.basename(os.path.realpath(d))
    try:
        with open(os.path.join(SYS_V4L, node, "name"), encoding="utf-8", errors="replace") as f:
            name = f.read().strip() or None
    except OSError:
        name = None
    return d, name


class FpsMeter:
    """카메라 실제 fps (최근 1 초에 들어온 프레임 수). 1 초 넘게 안 들어오면 0."""
    def __init__(self):
        import collections
        self.ts = collections.deque(maxlen=120)

    def tick(self, t=None):
        self.ts.append(time.time() if t is None else t)

    def fps(self):
        now = time.time()
        n = sum(1 for t in self.ts if now - t <= 1.0)
        return float(n) if self.ts and now - self.ts[-1] <= 1.0 else 0.0


def fixed_framerate(dev):
    """UVC 카메라 '동적 프레임레이트' 끔 (exposure_dynamic_framerate=0) — 켜져 있으면 어두울 때 카메라가 스스로 fps 를 낮춤
    (2026-12-02 실측: 손목 카메라 둘 다 1 로 켜져 있었고 왼손 실제 25.2 fps). 자동 노출은 그대로 (프레임 간격 안에서만 노출).
    → 결과 문구 (v4l2-ctl 이 없거나 그 설정이 없는 카메라면 그 이유)."""
    import shutil
    import subprocess
    path = f"/dev/video{int(dev)}" if str(dev).isdigit() else str(dev)
    if not shutil.which("v4l2-ctl"):
        return "v4l2-ctl 없음 (sudo apt install v4l-utils) — 동적 프레임레이트 못 끔"
    try:
        r = subprocess.run(["v4l2-ctl", "-d", path, "-c", "exposure_dynamic_framerate=0"], capture_output=True, text=True, timeout=5)
        if r.returncode != 0:
            return f"동적 프레임레이트 못 끔: {(r.stderr or r.stdout).strip()[:120]}"
        g = subprocess.run(["v4l2-ctl", "-d", path, "-C", "exposure_dynamic_framerate"], capture_output=True, text=True, timeout=5)
        return f"동적 프레임레이트 끔 ({g.stdout.strip() or 'ok'})"
    except (OSError, subprocess.SubprocessError) as e:
        return f"동적 프레임레이트 못 끔: {e}"


class WristCams:
    """gripper.yaml wrist_cams {이름: 장치 경로 또는 번호} — 각 카메라를 스레드로 계속 읽어 최신 프레임만 둠.
    못 연 카메라는 빠짐 (err 에 이유). MJPEG 로 SIZES 를 차례로 시도 — 장치가 지원 안 하는 크기를 받으면 가장 가까운
    크기(이 PC 의 USB_Camera 는 3264×2448 15 fps 일 수 있음)로 열려서, 실제로 열린 크기 · fps 를 보고 고름.
    다시 연결: 못 연 카메라 · 영상이 RETRY_S 넘게 끊긴 카메라는 RETRY_S 마다 다시 엶 (watch) · reopen() = 화면의 [카메라 다시 연결]."""
    RETRY_S = 3.0

    def __init__(self, cfg, fps=30, size=None, watch=True):
        self.lk = threading.Lock()
        self.cfg = {k: v for k, v in (cfg or {}).items() if v not in (None, "")}
        self.fps_want, self.size_want = fps, (tuple(size) if size else None)
        self.frames, self.caps, self.err, self.size, self.meter = {}, {}, {}, {}, {}
        self.gen, self.done, self.tried = {}, {}, {}
        for name in self.cfg:
            self._open(name)
        if watch:
            threading.Thread(target=self._watch, daemon=True).start()

    def _open(self, name):
        """→ 열었으면 True. 크기는 처음 열린 크기를 먼저 (다시 열어도 녹화 크기가 바뀌지 않게)."""
        dev = self.cfg[name]
        self.tried[name] = time.time()
        if not str(dev).isdigit() and not os.path.exists(str(dev)):    # 장치 파일이 없음 (USB 빠짐 · 안 잡힘) — 열어 보지 않음 (로그에 경고가 쌓이지 않게)
            self.err[name] = f"장치 없음: {dev} (USB 연결 · 케이블 확인)"
            return False
        later = time.time() + RETRY_BAD_S - self.RETRY_S                 # 다음 시도를 RETRY_BAD_S 뒤로 (watch 는 tried 로 셈)
        path, cam_name = resolve_cam(dev)
        if cam_name and any(w in cam_name for w in WRONG_CAM):           # 다른 카메라 (머리 카메라) — 열거나 크기를 바꾸지 않음
            self.err[name] = (f"{dev} 가 '{cam_name}' (머리 카메라) 를 가리킴 — USB 포트 번호가 겹침. "
                              f"머리 카메라 또는 손목 카메라를 다른 USB 포트로 옮기세요")
            self.tried[name] = later
            return False
        cap = cv2.VideoCapture(int(path) if str(path).isdigit() else str(path), cv2.CAP_V4L2)
        if not cap.isOpened():
            self.err[name] = f"못 엶: {dev} (USB 연결 · 케이블 확인)"
            self.tried[name] = later
            return False
        first = self.size.get(name) or self.size_want
        chosen, gw, gh, gf = None, 0, 0, 0.0
        for w, h in ([first] if first else []) + [sz for sz in SIZES if sz != first]:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cap.set(cv2.CAP_PROP_FPS, self.fps_want)
            gw, gh, gf = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)), cap.get(cv2.CAP_PROP_FPS)
            if (gw, gh) == (w, h) and gf >= 25:
                chosen = (gw, gh, gf)
                break
        if chosen is None:
            self.err[name] = f"{dev}: {SIZES} 중 25 fps 로 열리는 크기 없음 (지금 {gw}×{gh} {gf:.0f} fps, 장치 '{cam_name or '?'}')"
            cap.release()
            self.tried[name] = later
            return False
        print(f"[wrist] {name}: {chosen[0]}×{chosen[1]} {chosen[2]:.0f} fps MJPG ({path}, '{cam_name or '?'}') — {fixed_framerate(path)}", flush=True)
        done = threading.Event()
        with self.lk:
            g = self.gen.get(name, 0) + 1
            self.gen[name], self.done[name] = g, done
            self.caps[name] = cap
            self.size[name] = (chosen[0], chosen[1])
            self.meter.setdefault(name, FpsMeter())
            self.frames.pop(name, None)
            self.err.pop(name, None)
        threading.Thread(target=self._loop, args=(name, cap, g, done), daemon=True).start()
        return True

    def _close(self, name):
        with self.lk:
            self.gen[name] = self.gen.get(name, 0) + 1          # 읽기 스레드가 보고 빠져나가며 장치를 놓음
            self.caps.pop(name, None)
            self.frames.pop(name, None)
            done = self.done.get(name)
        if done is not None and not done.wait(2.0):
            print(f"[wrist] {name}: 읽기 스레드가 2 초 안에 안 끝남 (장치가 응답 없음) — 그래도 다시 엶", flush=True)

    def reopen(self, names=None):
        """카메라 다시 연결 (화면 버튼). → {이름: 됐는지}"""
        out = {}
        for name in (names or list(self.cfg)):
            if name in self.cfg:
                self._close(name)
                out[name] = self._open(name)
                if not out[name]:
                    print(f"[wrist] {name}: 다시 연결 실패 — {self.err.get(name)}", flush=True)
        return out

    def _watch(self):
        while True:
            time.sleep(self.RETRY_S)
            now = time.time()
            for name in list(self.cfg):
                with self.lk:
                    is_open = name in self.caps
                    f = self.frames.get(name)
                if not is_open:
                    if now - self.tried.get(name, 0.0) >= self.RETRY_S:
                        before = self.err.get(name)
                        if self._open(name):
                            print(f"[wrist] {name}: 다시 연결됨", flush=True)
                        elif self.err.get(name) != before:
                            print(f"[wrist] {name}: {self.err.get(name)}", flush=True)
                elif (f is None and now - self.tried.get(name, now) > self.RETRY_S) or (f is not None and now - f[1] > self.RETRY_S):
                    print(f"[wrist] {name}: 영상이 {self.RETRY_S:.0f} 초 넘게 안 들어옴 — 다시 엶", flush=True)
                    self.reopen([name])

    def _loop(self, name, cap, g, done):
        try:
            while self.gen.get(name) == g:
                ok, img = cap.read()
                if self.gen.get(name) != g:
                    break
                if ok:
                    now = time.time()
                    with self.lk:
                        self.frames[name] = (img, now)
                    self.meter[name].tick(now)
                else:
                    self.err[name] = "읽기 실패"
                    time.sleep(0.2)
        finally:
            cap.release()
            done.set()

    def names(self):
        with self.lk:
            return sorted(self.caps)

    def problems(self):
        """설정에는 있는데 안 들어오는 카메라 → {이름: 이유} (화면 표시용)."""
        with self.lk:
            return {n: self.err.get(n) or "연결 중" for n in self.cfg if n not in self.caps}

    def frame(self, name):
        with self.lk:
            f = self.frames.get(name)
        return (None, 0.0) if f is None else (f[0].copy(), f[1])

    def fps(self, name):
        m = self.meter.get(name)
        return m.fps() if m else None


class FakeWristCams:
    """--sim: 가짜 손목 카메라 (번호가 바뀌는 회색 화면)."""
    def __init__(self, names=("wrist_left", "wrist_right")):
        self._names = list(names)
        self.err, self.size, self.n = {}, {n: (640, 480) for n in names}, 0

    def names(self):
        return list(self._names)

    def problems(self):
        return {}

    def reopen(self, names=None):
        return {n: True for n in (names or self._names)}

    def frame(self, name):
        self.n += 1
        img = np.full((480, 640, 3), 70, np.uint8)
        cv2.putText(img, f"SIM {name} {self.n}", (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (230, 230, 230), 2)
        return img, time.time()


# ---------------- 녹화 ----------------
class Recorder:
    """start(...) → 30 Hz 로 sample() 을 불러 쌓음 → stop(ok, ...) 에서 저장 (ok 아니어도 저장, meta.ok 로 구분).
    sample() 이 돌려줄 것: dict(state(16), action(16), tcp(6), stage int, images{카메라: BGR})."""
    def __init__(self, data_dir=DATA_DIR):
        self.data_dir = data_dir
        self.lk = threading.Lock()
        self.active = False
        self.th = None
        self.n = 0
        self.last = None          # 마지막 저장 결과 (표시용)
        self.pending = None       # 녹화가 끝나고 저장/버리기 결정을 기다리는 에피소드 (요약 dict) — 결정 전에는 다음 녹화 안 함
        self.saving = False       # 저장 중 (그동안 다음 녹화 · 두 번째 저장 안 됨)
        self.q_stat = {"skipped": 0, "stale": 0, "max_gap_s": 0.0}

    # ----- 데이터셋 -----
    def ds_dir(self, name):
        if not NAME_RE.match(name or ""):
            raise ValueError("데이터셋 이름은 영문 · 숫자 · _ - 만 (1–40 자)")
        return os.path.join(self.data_dir, name)

    def info(self, name):
        p = os.path.join(self.ds_dir(name), "info.json")
        if not os.path.isfile(p):
            return None
        with open(p, encoding="utf-8") as f:
            return json.load(f)

    def summary(self, name):
        d = os.path.join(self.ds_dir(name), "episodes")
        n_ok = n_all = 0
        sides, last_side = {}, None          # 손별 성공 수 · 마지막 성공 에피소드의 손 (수집 화면 '다음 할 일')
        if os.path.isdir(d):
            for e in sorted(os.listdir(d)):
                mp = os.path.join(d, e, "meta.json")
                if os.path.isfile(mp):
                    n_all += 1
                    try:
                        with open(mp, encoding="utf-8") as f:
                            m = json.load(f)
                        if m.get("ok"):
                            n_ok += 1
                            sd = str(m.get("side") or "?")
                            sides[sd] = sides.get(sd, 0) + 1
                            last_side = sd
                    except (OSError, json.JSONDecodeError):
                        pass
        inf = self.info(name)
        return {"name": name, "episodes": n_all, "ok": n_ok, "sides": sides, "last_side": last_side, "cameras": (inf or {}).get("cameras"),
                "fit": (inf or {}).get("fit", "stretch") if inf else None, "task": (inf or {}).get("task"), "v3": self.v3_count(name),
                "size_mb": round(sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(self.ds_dir(name)) for f in fs) / 1e6, 1)
                if os.path.isdir(self.ds_dir(name)) else 0.0}

    def datasets(self):
        if not os.path.isdir(self.data_dir):
            return []
        return [self.summary(n) for n in sorted(os.listdir(self.data_dir)) if NAME_RE.match(n) and os.path.isdir(os.path.join(self.data_dir, n))]

    def v3_count(self, name):
        """lerobot/ 에 들어간 에피소드 수 (없으면 None)."""
        p = os.path.join(self.ds_dir(name), "lerobot", "meta", "h2.json")
        try:
            with open(p, encoding="utf-8") as f:
                return len(json.load(f).get("episodes", []))
        except (OSError, json.JSONDecodeError):
            return None

    def set_task(self, name, task):
        """작업 설명 바꾸기 (lerobot/ 을 다시 만들게 됨)."""
        with self.lk:                                    # 저장 (last_ep) 과 겹쳐 한쪽 변경이 사라지지 않게
            inf = self.info(name)
            if inf is None:
                raise FileNotFoundError(name)
            inf["task"] = str(task).strip()
            self._write_json(os.path.join(self.ds_dir(name), "info.json"), inf)

    def check_cameras(self, name, cameras):
        """데이터셋 카메라 구성과 같은지. 새 데이터셋이면 None (처음 에피소드가 정함)."""
        inf = self.info(name)
        if inf is None:
            return None
        want = inf.get("cameras") or {}
        if sorted(want) != sorted(cameras):
            return f"데이터셋 '{name}' 카메라 {sorted(want)} ≠ 지금 {sorted(cameras)} — 다른 데이터셋 이름을 쓰거나 카메라를 맞추세요"
        for k, v in cameras.items():
            if [want[k]["w"], want[k]["h"]] != [v["w"], v["h"]]:
                return f"카메라 {k} 크기 {want[k]['w']}×{want[k]['h']} ≠ 지금 {v['w']}×{v['h']}"
        return None

    # ----- 녹화 -----
    def start(self, name, cameras, state_names, sample_fn, meta, fit="stretch", task=""):
        """cameras {이름: {w, h}} = 저장 크기 · fit = 맞춤 방식 · task = 작업 설명 (새 데이터셋일 때만 씀, 있으면 info.json 값).
        sample_fn() → dict 또는 None (그 틱 건너뜀)."""
        with self.lk:
            if self.active:
                raise RuntimeError("이미 녹화 중")
            if self.pending is not None:
                raise RuntimeError("앞 에피소드 저장 / 버리기를 먼저 고르세요")
            if self.saving:
                raise RuntimeError("앞 에피소드 저장 중 — 잠시 뒤")
            err = self.check_cameras(name, cameras)
            if err:
                raise ValueError(err)
            self.active = True
            self.n = 0
        self.buf = {"t": [], "state": [], "action": [], "tcp": [], "stage": [], "jpg": {k: [] for k in cameras}}
        self.q_stat = {"skipped": 0, "stale": 0, "max_gap_s": 0.0}
        inf = self.info(name)
        self.fit = (inf.get("fit", "stretch") if inf else fit) or "stretch"
        self.task = (inf.get("task") if inf else task) or ""
        if self.fit not in camfit.MODES:
            self.active = False
            raise ValueError(f"맞춤 방식 {self.fit}")
        self.name, self.cameras, self.state_names, self.meta0 = name, cameras, list(state_names), dict(meta)
        self.t0 = time.time()
        self.stop_evt = threading.Event()
        self.th = threading.Thread(target=self._loop, args=(sample_fn,), daemon=True)
        self.th.start()

    def _loop(self, sample_fn):
        dt = 1.0 / FPS
        nxt = time.time()
        enc = [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q]
        while not self.stop_evt.is_set():
            nxt += dt
            try:
                s = sample_fn()
            except Exception as e:  # noqa: BLE001
                print(f"[rec] 샘플 오류: {type(e).__name__}: {e}")
                s = None
            if s is None or not all(s["images"].get(k) is not None for k in self.cameras):
                if self.n:                                     # 시작 뒤 빠진 틱 (값 · 영상 없음)
                    self.q_stat["skipped"] += 1
            if s is not None and all(s["images"].get(k) is not None for k in self.cameras):
                jp = {}
                for k, c in self.cameras.items():
                    img = s["images"][k]
                    img = camfit.fit(img, c["w"], c["h"], self.fit)
                    ok, b = cv2.imencode(".jpg", img, enc)
                    jp[k] = b.tobytes() if ok else None
                if all(v is not None for v in jp.values()):
                    tnow = time.time() - self.t0
                    if self.buf["t"]:
                        self.q_stat["max_gap_s"] = max(self.q_stat["max_gap_s"], tnow - self.buf["t"][-1])
                    ages = s.get("ages") or {}
                    if any(float(ages.get(k, 0.0)) > STALE_IMG_S for k in self.cameras):
                        self.q_stat["stale"] += 1                # 카메라 프레임이 오래됨 (멈춘 영상을 기록)
                    self.buf["t"].append(tnow)
                    self.buf["state"].append(np.asarray(s["state"], np.float32))
                    self.buf["action"].append(np.asarray(s["action"], np.float32))
                    self.buf["tcp"].append(np.asarray(s["tcp"], np.float32))
                    self.buf["stage"].append(int(s["stage"]))
                    for k in self.cameras:
                        self.buf["jpg"][k].append(jp[k])
                    self.n += 1
            time.sleep(max(0.0, nxt - time.time()))
            if time.time() - nxt > 0.5:       # 많이 밀리면 다시 맞춤 (프레임을 몰아 찍지 않음)
                nxt = time.time()

    def finish(self, ok, result, extra=None):
        """녹화 끝 → 메모리에 둔 채 결정 기다림 (pending). 저장은 decide(True), 버리기는 decide(False). → 요약 dict"""
        with self.lk:
            if not self.active:
                return None
            self.active = False
        self.stop_evt.set()
        self.th.join(timeout=3.0)
        n = len(self.buf["t"])
        self._fin = (bool(ok), result, dict(extra or {}))
        self.pending = {"n": n, "auto_ok": bool(ok), "result": result, "extra": dict(extra or {}),
                        "duration_s": round(self.buf["t"][-1], 1) if n else 0.0, "dataset": self.name,
                        "quality": self.quality()}
        return self.pending

    def quality(self):
        """녹화 품질 — 빠진 틱 · 가장 큰 프레임 간격 · 오래된 카메라 프레임 수, 기준 넘으면 warn (저장 화면 경고)."""
        q = dict(self.q_stat, max_gap_s=round(self.q_stat["max_gap_s"], 3))
        w = []
        if q["max_gap_s"] > MAX_GAP_WARN_S:
            w.append(f"프레임 간격 최대 {q['max_gap_s']:.2f} 초")
        if q["skipped"] > SKIP_WARN:
            w.append(f"빠진 틱 {q['skipped']}")
        if q["stale"] > STALE_WARN:
            w.append(f"멈춘 카메라 프레임 {q['stale']}")
        q["warn"] = " · ".join(w)
        return q

    def decide(self, keep):
        """pending 에피소드 → keep True 면 저장 (ok = True, 사람이 확인), False 면 버림. → 결과 dict
        저장이 끝날 때까지 pending 을 그대로 둠 (그동안 다음 녹화가 안 됨). 저장이 실패하면 pending 이 남아 다시 저장 · 버리기 가능."""
        with self.lk:
            if self.pending is None:
                raise RuntimeError("결정할 에피소드 없음")
            if self.saving:
                raise RuntimeError("저장 중")
            self.saving = True
        try:
            auto_ok, result, extra = self._fin
            p = self.pending
            if not keep:
                self.buf = None
                self.last = {"saved": False, "n": p["n"], "why": "버림 (사람이 결정)", "dataset": p["dataset"]}
            else:
                extra = dict(extra, auto_ok=auto_ok, reviewed=True)
                self._save(self._snapshot(), True, result, extra)
            with self.lk:
                self.pending = None
            return self.last
        finally:
            with self.lk:
                self.saving = False

    def _snapshot(self):
        """저장에 쓸 값을 한 번에 떼어 냄 (저장 중 self.* 이 바뀌어도 섞이지 않게)."""
        return {"buf": self.buf, "name": self.name, "cameras": dict(self.cameras), "state_names": list(self.state_names),
                "meta0": dict(self.meta0), "fit": self.fit, "task": self.task, "quality": self.quality()}

    def stop(self, ok, result, extra=None, keep=True):
        """녹화 끝 → 바로 저장 (keep False 면 버림). → 저장 정보 dict 또는 None. 웹 수집은 finish → decide 를 씀."""
        with self.lk:
            if not self.active:
                return None
            self.active = False
        self.stop_evt.set()
        self.th.join(timeout=3.0)
        snap = self._snapshot()
        if not keep:
            self.last = {"saved": False, "n": len(snap["buf"]["t"]), "why": "버림"}
            return self.last
        return self._save(snap, ok, result, extra)

    def _save(self, snap, ok, result, extra):
        """임시 폴더 (ep_XXXXXX.tmp — 목록 · 동기화에서 안 보임) 에 다 쓴 뒤 이름을 바꿈 → 반쯤 쓴 에피소드가 남지 않음."""
        import shutil
        buf, name = snap["buf"], snap["name"]
        n = min(len(buf["t"]), len(buf["state"]), len(buf["action"]), len(buf["tcp"]), len(buf["stage"]),
                *(len(buf["jpg"][k]) for k in snap["cameras"]))        # 녹화 스레드가 늦게 멈췄어도 길이를 맞춤
        if n < 2:
            self.last = {"saved": False, "n": n, "why": "프레임 부족", "dataset": name}
            return self.last
        root = self.ds_dir(name)
        ep_root = os.path.join(root, "episodes")
        os.makedirs(ep_root, exist_ok=True)
        with self.lk:                                                  # info.json 읽기 · 고치기 · 쓰기는 한 번에 하나
            if self.info(name) is None:
                self._write_json(os.path.join(root, "info.json"),
                                 {"format": EP_FORMAT, "fps": FPS, "cameras": snap["cameras"], "fit": snap["fit"], "task": snap["task"],
                                  "state_names": snap["state_names"], "created": datetime.datetime.now().isoformat(timespec="seconds")})
            # 번호는 다시 쓰지 않음: 지운 에피소드 번호를 다음 녹화가 받으면 지운 것이 되살아난 것처럼 보이고 (화면 · 브라우저 캐시),
            #   LeRobot v3 동기화도 같은 이름을 비교함 (2026-12-04 사용자 보고). info.json last_ep = 지금까지 쓴 가장 큰 번호
            info = self.info(name) or {}
            ids = [int(m.group(1)) for m in (re.match(r"ep_(\d+)(\.tmp)?$", e) for e in os.listdir(ep_root)) if m]
            last = max(ids + [int(info.get("last_ep") or 0)])
            ep = f"ep_{last + 1:06d}"
            info["last_ep"] = last + 1
            self._write_json(os.path.join(root, "info.json"), info)
        d = os.path.join(ep_root, ep)
        tmp = d + ".tmp"
        try:
            os.makedirs(tmp)
            arrs = {"t": np.asarray(buf["t"][:n], np.float64), "state": np.stack(buf["state"][:n]),
                    "action": np.stack(buf["action"][:n]), "tcp": np.stack(buf["tcp"][:n]),
                    "stage": np.asarray(buf["stage"][:n], np.int16)}
            for k in snap["cameras"]:
                bl = buf["jpg"][k][:n]
                off = np.zeros(len(bl) + 1, np.int64)
                off[1:] = np.cumsum([len(b) for b in bl])
                arrs[f"jpeg_{k}"] = np.frombuffer(b"".join(bl), np.uint8)
                arrs[f"jpeg_off_{k}"] = off
            np.savez(os.path.join(tmp, "episode.npz"), **arrs)
            meta = {"format": EP_FORMAT, "ok": bool(ok), "result": result, "fps": FPS, "n": n,
                    "duration_s": round(float(arrs["t"][-1]), 2), "cameras": snap["cameras"], "state_names": snap["state_names"],
                    "created": datetime.datetime.now().isoformat(timespec="seconds"), "quality": snap["quality"],
                    **snap["meta0"], **(extra or {})}
            with open(os.path.join(tmp, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(meta, f, ensure_ascii=False, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
            os.replace(tmp, d)
        except BaseException:
            shutil.rmtree(tmp, ignore_errors=True)
            raise
        self.last = {"saved": True, "episode": ep, "n": n, "ok": bool(ok), "dataset": name,
                     "mb": round(sum(a.nbytes for a in arrs.values()) / 1e6, 1)}
        return self.last

    @staticmethod
    def _write_json(p, obj):
        with open(p + ".tmp", "w", encoding="utf-8") as f:
            json.dump(obj, f, ensure_ascii=False, indent=1)
        os.replace(p + ".tmp", p)

    # ----- 에피소드 보기 (수집 화면) -----
    def episodes(self, name):
        """데이터셋 에피소드 목록 (새 것 먼저) → [{ep, ok, side, n, duration_s, created, result}]"""
        d = os.path.join(self.ds_dir(name), "episodes")
        out = []
        if os.path.isdir(d):
            for e in sorted(os.listdir(d), reverse=True):
                mp = os.path.join(d, e, "meta.json")
                if not (EP_RE.match(e) and os.path.isfile(mp)):
                    continue
                try:
                    with open(mp, encoding="utf-8") as f:
                        m = json.load(f)
                except (OSError, json.JSONDecodeError):
                    continue
                out.append({"ep": e, "ok": bool(m.get("ok")), "side": m.get("side"), "n": m.get("n"),
                            "duration_s": m.get("duration_s"), "created": m.get("created"), "result": m.get("result"),
                            "why": m.get("why")})
        return out

    def ep_dir(self, name, ep):
        if not EP_RE.match(ep or ""):
            raise ValueError("에피소드 이름 이상")
        d = os.path.join(self.ds_dir(name), "episodes", ep)
        if not os.path.isfile(os.path.join(d, "meta.json")):
            raise FileNotFoundError(ep)
        return d

    def load_ep(self, name, ep):
        """episode.npz 를 메모리에 (마지막 1 개만 캐시 — 프레임 넘겨 볼 때 매번 다시 안 읽게)"""
        key = (name, ep)
        with self.lk:
            c = getattr(self, "_ep_cache", None)
            if c and c[0] == key:
                return c[1]
        d = self.ep_dir(name, ep)
        with np.load(os.path.join(d, "episode.npz"), allow_pickle=False) as z:
            arrs = {k: z[k] for k in z.files}
        with open(os.path.join(d, "meta.json"), encoding="utf-8") as f:
            arrs["_meta"] = json.load(f)
        with self.lk:
            self._ep_cache = (key, arrs)
        return arrs

    def ep_detail(self, name, ep):
        a = self.load_ep(name, ep)
        m = a["_meta"]
        cams = [k[len("jpeg_off_"):] for k in a if k.startswith("jpeg_off_")]
        st = a["state"]
        # 실제 fps: 녹화 틱 (t) · 카메라마다 새 프레임 수 (같은 카메라 프레임을 다시 쓰면 JPEG 바이트가 같음 → 안 바뀐 틱)
        t = a["t"]
        dur = float(t[-1] - t[0]) if len(t) > 1 else 0.0
        fps_real = {"sample": round((len(t) - 1) / dur, 1) if dur > 0 else None}
        for k in cams:
            off, jb = a[f"jpeg_off_{k}"], a[f"jpeg_{k}"]
            new, prev = 0, None
            for i in range(len(off) - 1):
                b = jb[off[i]:off[i + 1]].tobytes()
                new += b != prev
                prev = b
            fps_real[k] = round(max(0, new - 1) / dur, 1) if dur > 0 else None      # 0 = 계속 같은 프레임 (카메라 멈춤)
        return {"ep": ep, "meta": {k: m.get(k) for k in ("ok", "side", "n", "duration_s", "created", "result", "why", "auto_ok")},
                "fps_real": fps_real,
                "cameras": sorted(cams), "n": int(len(a["t"])), "t": [round(float(x), 3) for x in a["t"]],
                "grip_q": {"left": [round(float(x), 3) for x in st[:, 7]], "right": [round(float(x), 3) for x in st[:, 15]]}}

    def ep_frame(self, name, ep, cam, i):
        a = self.load_ep(name, ep)
        off = a.get(f"jpeg_off_{cam}")
        if off is None:
            raise KeyError(cam)
        i = max(0, min(int(i), len(off) - 2))
        return a[f"jpeg_{cam}"][off[i]:off[i + 1]].tobytes()

    def delete_ep(self, name, ep):
        import shutil
        if self.active:
            raise RuntimeError("녹화 중")
        d = self.ep_dir(name, ep)
        with self.lk:
            self._ep_cache = None
        shutil.rmtree(d)

    # ----- 내보내기 -----
    def make_zip(self, name):
        """lerobot/ (LeRobot v3) → zip (data/datasets/<이름>_lerobot.zip, 압축 안 함 — mp4 · parquet 는 이미 압축됨).
        zip 안: <이름>/meta · data · videos. 부르기 전에 lerobot_sync 로 맞춰 둘 것. → 경로"""
        src = os.path.join(self.ds_dir(name), "lerobot")
        if not os.path.isfile(os.path.join(src, "meta", "info.json")):
            raise FileNotFoundError(f"{name}: LeRobot v3 없음 (성공 에피소드 0 또는 변환 전)")
        import fcntl
        import tempfile
        path = os.path.join(self.data_dir, f"{name}_lerobot.zip")
        fd, tmp = tempfile.mkstemp(prefix=f".{name}_lerobot.", suffix=".zip.tmp", dir=self.data_dir)   # 요청마다 다른 임시 파일
        os.close(fd)
        lock = open(os.path.join(self.ds_dir(name), ".lerobot.lock"), "a")
        try:
            fcntl.flock(lock, fcntl.LOCK_SH)             # 묶는 동안 v3 변환 (LOCK_EX) 이 lerobot/ 을 바꾸지 못하게
            if not os.path.isfile(os.path.join(src, "meta", "info.json")):
                raise FileNotFoundError(f"{name}: LeRobot v3 없음 (변환 중 지워짐)")
            with zipfile.ZipFile(tmp, "w", zipfile.ZIP_STORED) as z:
                for r, _, fs in os.walk(src):
                    for fn in sorted(fs):
                        full = os.path.join(r, fn)
                        z.write(full, os.path.join(name, os.path.relpath(full, src)))
            os.replace(tmp, path)
        except BaseException:
            try:
                os.remove(tmp)
            except OSError:
                pass
            raise
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)
            lock.close()
        return path
