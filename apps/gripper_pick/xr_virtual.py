"""
xr_virtual.py — Unitree xr_teleoperate (Quest 입력 + H2 IK) → 가상 뷰어, 또는 (--real) 잡기 웹 → 실제 팔

  xr_teleoperate 의 Quest 입력 처리 (televuer · TeleVuerWrapper) 와 H2 팔 IK (H2_ArmIK) 를 그대로 쓰고,
  로봇 제어부 (H2_ArmController — 속도 제한 30 rad/s · 끌 때 0 자세로 감) 는 쓰지 않음.
   - 기본 (가상): IK 결과를 3D 뷰어 (apps/gripper_pick/xr_viewer.py, :50040) 로만 보냄. 로봇 명령 없음.
   - --real: 잡기 웹 (pick_web.py, :50030) 에서 [VR 시작] 을 누른 동안만 /api/xr/cmd 로 보냄 →
             잡기 웹이 안전 검사 후 arm_server · 그리퍼로 (apps/gripper_pick/xr_real.py). [VR 시작] 전 · [VR 끝] 뒤에는 아무것도 안 보냄.

  준비 (mini PC, 한 번):
    git clone --recurse-submodules https://github.com/unitreerobotics/xr_teleoperate ~/xr_teleoperate
    cd ~/xr_teleoperate/teleop/televuer && pip install -e .
    pip install 'vuer[all]==0.0.60' "params-proto>=2.13,<3"
    mkdir -p ~/.config/xr_teleoperate && cd ~/.config/xr_teleoperate && \\
      openssl req -x509 -nodes -days 3650 -newkey rsa:2048 -keyout key.pem -out cert.pem -subj "/CN=localhost"

  Quest (USB): adb reverse tcp:8012 tcp:8012 → https://localhost:8012/?ws=wss://localhost:8012 → 'Virtual Reality' (immersive)
  조작: xr_teleoperate 그대로 — 컨트롤러 위치 · 방향 = 로봇 손 (머리 기준) + 위치 오프셋 gripper.yaml xr_view.hand_offset_m.
        그립(중지)을 누른 손만 팔이 따라감 · 트리거 = 그리퍼 (당기면 닫힘 · 놓으면 벌림). Quest 화면 = 머리 카메라 + 손목 카메라 두 개 (잡기 웹 영상)
"""
import argparse
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request

import cv2
import numpy as np

import os as _os, sys as _sys  # noqa: E401
_ROOT = _os.path.abspath(_os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", ".."))  # 저장소 루트 (pitron)
if _ROOT not in _sys.path:
    _sys.path.append(_ROOT)
from pitron import ports  # noqa: E402
import pinocchio as pin
import yaml

_XRV = (yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gripper.yaml"), encoding="utf-8")) or {}).get("xr_view") or {}
if "hand_offset_m" not in _XRV:
    sys.exit("[xr] gripper.yaml xr_view.hand_offset_m (사람 손 → 로봇 손 위치 오프셋) 없음")
_ho = [float(v) for v in _XRV["hand_offset_m"]]     # [앞, 바깥, 위] — 바깥 = 왼손 +y · 오른손 −y (좌우 대칭)
HAND_OFF = {"left": np.array([_ho[0], _ho[1], _ho[2]]), "right": np.array([_ho[0], -_ho[1], _ho[2]])}


# ---------------- 영상 (잡기 웹 MJPEG → Quest) ----------------
class Mjpeg:
    """MJPEG 주소 하나를 계속 읽어 가장 최신 프레임만 둠."""

    def __init__(self, url):
        self.url, self.img, self.t, self.err = url, None, 0.0, "아직"
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            try:
                with urllib.request.urlopen(self.url, timeout=3) as r:
                    buf = b""
                    while True:
                        chunk = r.read(16384)
                        if not chunk:
                            break
                        buf += chunk
                        last = None
                        while True:
                            a = buf.find(b"\xff\xd8")
                            b = buf.find(b"\xff\xd9", a + 2) if a != -1 else -1
                            if a == -1 or b == -1:
                                break
                            last, buf = buf[a:b + 2], buf[b + 2:]
                        if last is not None:
                            img = cv2.imdecode(np.frombuffer(last, np.uint8), cv2.IMREAD_COLOR)
                            if img is not None:
                                self.img, self.t, self.err = img, time.time(), ""
                        if len(buf) > 4_000_000:
                            buf = b""
            except Exception as e:  # noqa: BLE001
                self.err = type(e).__name__
                time.sleep(1.0)

    def fresh(self, age=1.0):
        return self.img if self.img is not None and time.time() - self.t < age else None


STALE_S = 0.5      # 손 값이 이 시간 동안 한 비트도 안 바뀌면 그 손 입력 끊김 → 그 손은 그 자리 (연결 끊김 · 컨트롤러 꺼짐)
HEAD_STALE_S = 3.0  # 머리는 이만큼까지 봐 줌 — 손 목표는 '머리 기준' 이라 머리 값이 그대로면 마지막 머리 자리를 그대로 씀 (위험 없음).
                    #   위험한 것은 손 값만 멈추고 머리는 움직일 때 (2026-12-03 사고) — 그건 손 STALE_S 가 잡음.
                    #   2026-12-07 실기: 연결은 그대로인데 '머리 값 멈춤 0.5s' 로 양손이 41 번 멈춤 (고개를 멈추고 물건을 볼 때)
REARM_AUTO_S = 3.0  # 값 멈춤 · 추적 잃음이 이 시간 안에 풀리고 위치가 튀지 않았으면 그립을 다시 안 잡아도 이어서 따라감
REARM_AUTO_M = 0.05 # 그때 손 · 머리가 멈춘 자리에서 이 거리 안일 때만 (멀리 옮겨졌으면 그립을 다시 잡아야 함)
                    #   (튐 · 오래 끊김 · 새 세션은 지금처럼 그립을 놓았다 다시 눌러야 함)
JUMP_M = {"head": 0.15, "left": 0.30, "right": 0.30}   # 루프 한 번 사이 위치 변화 상한 [m] (30 Hz 에서 머리 4.5 m/s · 손 9 m/s) — 넘으면 끊김과 같이 다시 잡기
LAT_EVERY_S = 10.0    # 지연 통계 로그 간격 [s] (VR 조작 중)
JUMP_LATE_MAX = 1.5   # 루프가 늦으면 늦은 만큼 JUMP_M 을 늘림 — 최대 1.5 배 (손 0.45 m · 머리 0.225 m). 더 늘리면 순간 튐을 놓침

def compose(head, wl, wr, banner):
    """머리 카메라 640×480 + 아래 왼쪽 · 오른쪽에 손목 카메라 (220×165). 없으면 안내 글자."""
    if head is None:
        img = np.full((480, 640, 3), 40, np.uint8)
        cv2.putText(img, "no head camera (pick_web :50030)", (20, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (230, 230, 230), 2)
    else:
        img = cv2.resize(head, (640, 480))
    for w, x in ((wl, 0), (wr, 640 - 220)):
        if w is not None:
            img[480 - 165:480, x:x + 220] = cv2.resize(w, (220, 165))
            cv2.rectangle(img, (x, 480 - 165), (x + 219, 479), (255, 255, 255), 1)
    cv2.putText(img, banner, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    return img


def feed_video(tv, base, status):
    head, wl, wr = Mjpeg(base + "/video"), Mjpeg(base + "/video_wrist/wrist_left"), Mjpeg(base + "/video_wrist/wrist_right")
    while True:
        tv.render_to_xr(compose(head.fresh(), wl.fresh(), wr.fresh(), status()))
        time.sleep(1.0 / 20)


def en(reason):
    """Quest 화면 글자 (OpenCV 글꼴은 한글 안 됨) — 멈춤 이유를 영어로."""
    keys = (("몸통", "BODY"), ("테이블", "TABLE"), ("다른 팔", "ARMS"), ("뒤로", "BACK"), ("한 번에", "IK JUMP"))
    return ",".join(e for k, e in keys if k in reason) or "LIMIT"


# ---------------- HTTP ----------------
def post(url, data, timeout=0.5):
    req = urllib.request.Request(url, data=json.dumps(data).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.load(r)


def get(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.load(r)


# 머리 (CAMERA_MOVE) 이벤트 받은 횟수 — 값이 같아도 받았으면 '연결 살아 있음'. televuer 는 별도 프로세스 (fork) 라
#   그 프로세스가 만들어지기 전에 핸들러를 감쌈 (실패하면 값 변화만 봄)
HEAD_EVT = None


def count_head_events():
    global HEAD_EVT
    try:
        from multiprocessing import Value
        import televuer.televuer as tvm
        cnt = Value("L", 0)
        orig = tvm.TeleVuer.on_cam_move

        async def on_cam_move(self, event, session, fps=60):
            with cnt.get_lock():
                cnt.value += 1
            return await orig(self, event, session, fps)
        tvm.TeleVuer.on_cam_move = on_cam_move
        HEAD_EVT = cnt
    except Exception as e:  # noqa: BLE001
        print(f"[xr] 머리 이벤트 수를 못 셈 ({type(e).__name__}: {e}) — 값 변화로만 봄", flush=True)


def main():
    ap = argparse.ArgumentParser(description="xr_teleoperate (televuer + H2_ArmIK) → 가상 뷰어 / --real 잡기 웹 (실제 팔)")
    ap.add_argument("--xr", default=os.path.expanduser("~/xr_teleoperate"), help="xr_teleoperate 저장소 경로")
    ap.add_argument("--viewer", default=ports.url("xr_viewer"), help="가상 뷰어 (apps/gripper_pick/xr_viewer.py) — --real 에서는 있으면 같이 보냄")
    ap.add_argument("--real", nargs="?", const=ports.url("pick_web"), default=None,
                    help="실제 팔: 잡기 웹 주소 (기본 http://localhost:50030). 잡기 웹 [VR 시작] 동안만 보냄")
    ap.add_argument("--pick", default=ports.url("pick_web"), help="영상 (머리 · 손목 카메라) 을 받을 잡기 웹 주소")
    ap.add_argument("--hand", action="store_true", help="컨트롤러 대신 손 추적 입력")
    ap.add_argument("--hz", type=float, default=30.0, help="IK · 전송 주기 (xr_teleoperate 기본 30)")
    ap.add_argument("--joint-vmax", type=float, default=None, help="관절 속도 상한 [rad/s] (가상 기본 1.0, --real 은 잡기 웹 세션 값)")
    ap.add_argument("--no-deadman", action="store_true", help="(가상만) 그립 안 눌러도 계속 따라감 — xr_teleoperate 원본 동작")
    ap.add_argument("--display", choices=("immersive", "pass-through"), default="immersive",
                    help="immersive = 'Virtual Reality' 버튼, 카메라 영상 · pass-through = 아래 'Pass-through' 버튼, 실제 주변")
    a = ap.parse_args()
    real = a.real
    if real and a.no_deadman:
        sys.exit("[xr] --real 에서는 --no-deadman 을 쓸 수 없음")

    xr = os.path.abspath(os.path.expanduser(a.xr))
    teleop = os.path.join(xr, "teleop")
    if not os.path.isfile(os.path.join(teleop, "robot_control", "robot_arm_ik.py")):
        sys.exit(f"[xr] {xr} 에 xr_teleoperate 가 없음 — git clone --recurse-submodules https://github.com/unitreerobotics/xr_teleoperate")
    sys.path.insert(0, xr)
    sys.path.insert(0, os.path.join(teleop, "televuer", "src"))
    os.chdir(teleop)   # H2_ArmIK 가 ../assets/h2/H2.urdf 를 상대 경로로 읽음
    try:
        from teleop.robot_control.robot_arm_ik import H2_ArmIK
    except ImportError as e:
        sys.exit(f"[xr] H2_ArmIK 를 못 불러옴 ({e}) — xr_teleoperate README 의 tv 환경 (pinocchio 3 + casadi, meshcat, logging-mp) 필요")
    try:
        from televuer import TeleVuerWrapper
    except ImportError as e:
        sys.exit(f"[xr] televuer 를 못 불러옴 ({e}) — cd {teleop}/televuer && pip install -e .")
    count_head_events()

    # 시작 자세: 가상 = 뷰어의 가상 팔 · 실제 = 잡기 웹 세션이 열릴 때 받음
    viewer_ok = True
    q0 = None
    try:
        q0 = get(a.viewer + "/api/ext/q")
    except Exception as e:  # noqa: BLE001
        viewer_ok = False
        if not real:
            sys.exit(f"[xr] 뷰어 {a.viewer} 에 연결 안 됨 ({e}) — 먼저 python apps/gripper_pick/xr_viewer.py 실행")
        print(f"[xr] 가상 뷰어 없음 — 실제 팔로만 보냄", flush=True)
    if real:
        try:
            get(real + "/api/xr/state")
        except Exception as e:  # noqa: BLE001
            sys.exit(f"[xr] 잡기 웹 {real} 에 연결 안 됨 ({e}) — start_gripper.sh 로 잡기 웹을 먼저")

    arm_ik = H2_ArmIK()
    m = arm_ik.reduced_robot.model
    names = [m.names[j] for j in range(1, m.njoints)]
    if q0 is not None:
        miss = [n for n in names if n not in q0]
        if miss:
            sys.exit(f"[xr] xr_teleoperate H2 모델 관절 이름이 다름: {miss}")
    q_last = np.array([q0[n] for n in names]) if q0 is not None else np.zeros(len(names))
    arm_ik.init_data = q_last.copy()
    filt0 = arm_ik.smooth_filter

    def reset_ik(q):
        arm_ik.init_data = q.copy()
        try:
            arm_ik.smooth_filter = type(filt0)(np.array([0.4, 0.3, 0.2, 0.1]), len(names))   # 지난 세션 해가 섞이지 않게
        except Exception:  # noqa: BLE001
            pass

    sess = {"active": False, "epoch": None, "msg": "VIRTUAL (no robot command)" if not real else "ROBOT OFF - press VR START on pick web",
            "vmax": a.joint_vmax or 1.0, "base": ""}
    immersive = a.display == "immersive"
    tv = TeleVuerWrapper(use_hand_tracking=a.hand, binocular=not immersive, img_shape=(480, 640) if immersive else (480, 1280),
                         display_mode=a.display, zmq=immersive, webrtc=False, arm_reference_mode="head_yaw")
    if immersive:
        threading.Thread(target=feed_video, args=(tv, a.pick, lambda: sess["msg"]), daemon=True).start()
    print("[xr] Vuer :8012 — Quest: adb reverse tcp:8012 tcp:8012 → https://localhost:8012/?ws=wss://localhost:8012 → "
          + ("아래 'Virtual Reality'" if immersive else "아래 'Pass-through'"), flush=True)
    print("[xr] " + ("실제 팔: 잡기 웹에서 [VR 시작] 을 누른 동안만 보냄" if real else "가상: 로봇 명령 없음, 뷰어로만"), flush=True)

    dt = 1.0 / a.hz
    n_ok, t_print, t_poll = 0, time.monotonic(), 0.0
    live = {"input": False}
    # Quest 값 (머리 · 왼손 · 오른손) 마다 마지막으로 바뀐 때 — 연결이 끊겨도 televuer 는 마지막 값 (그립 눌림 포함) 을 그대로 둠.
    #   2026-12-03 실기: 페이지가 다시 붙은 뒤 머리 값만 바뀌고 손 · 그립은 끊기기 전 값 → 머리 기준 손 목표가 옮겨져 팔이 올라감
    fresh = {k: {"sig": None, "t": 0.0} for k in ("head", "left", "right")}
    armed = {"left": False, "right": False}    # 다시 잡기: 튐 · 오래 끊김 뒤에는 그립을 한 번 놓았다 다시 눌러야 그 손이 움직임
    lost = {"left": None, "right": None}       # 그 손이 멈춘 때 · 튐이 있었는지 — 짧은 멈춤은 그립을 다시 안 잡아도 이어서 (REARM_AUTO_S)
    prev_p = {"head": None, "left": None, "right": None}   # 지난 루프의 위치 — 한 번에 튀면 (페이지 다시 붙음 · 추적 튐) 바로 멈춤
    prev_t = {"t": None}                       # 지난 루프 시각 — 루프가 늦으면 (잡기 웹 응답 지연) 그만큼 사람 손이 더 움직임

    def pose_ok(M):
        """televuer 가 추적을 잃으면 행렬이 0 (det 0) → tv_wrapper 가 고정 기본 자세 (CONST_*_POSE) 로 바꿔 내보냄 — 그 손은 안 씀."""
        det = float(np.linalg.det(np.asarray(M, dtype=float)))
        return bool(np.isfinite(det)) and abs(det) > 1e-6

    def hello_loop():                          # 잡기 웹 [VR 연결] 상태 표시용 (1 초마다)
        while real:
            try:
                post(real + "/api/xr/hello", {"input": live["input"], "n": n_ok, "session": sess["active"], "pid": os.getpid()}, timeout=1.0)
            except Exception:  # noqa: BLE001
                pass
            time.sleep(1.0)
    threading.Thread(target=hello_loop, daemon=True).start()

    # 지연 통계 (VR 조작 중 LAT_EVERY_S 마다 로그) — 루프 주기 · IK · 잡기 웹 명령 왕복. 늦으면 '위치 튐' · 따라오기 지연의 원인
    LAT = {"period": [], "ik": [], "post": [], "t0": time.monotonic(), "last": None}

    def lat_report():
        if sess["active"] and LAT["period"]:
            p = np.array(LAT["period"]) * 1000
            f = lambda k: (f"{np.mean(LAT[k]) * 1000:.0f}/{np.max(LAT[k]) * 1000:.0f}" if LAT[k] else "-")
            print(f"[xr] 지연 {LAT_EVERY_S:.0f}s — 루프 평균/최대 {p.mean():.0f}/{p.max():.0f} ms (목표 {dt * 1000:.0f}) · "
                  f"늦은 루프 (2 배 넘게) {int(np.sum(p > 2 * dt * 1000))} · IK {f('ik')} ms · 잡기 웹 왕복 {f('post')} ms", flush=True)
        LAT.update(period=[], ik=[], post=[], t0=time.monotonic())

    def step():
        nonlocal n_ok, t_print, t_poll, q_last
        t0 = time.monotonic()
        # --real: 세션 확인 (꺼져 있으면 0.3 초마다)
        if real and not sess["active"] and t0 - t_poll > 0.3:
            t_poll = t0
            try:
                s = get(real + "/api/xr/state", timeout=1.0)
                if s.get("active") and s.get("q0") and s.get("epoch") != sess["epoch"]:
                    q_last = np.array([s["q0"][n] for n in names])
                    reset_ik(q_last)
                    ho = s.get("hand_offset")              # 웹에서 바꾼 손 오프셋 (세션마다 새로)
                    if isinstance(ho, list) and len(ho) == 3:
                        HAND_OFF.update(left=np.array([ho[0], ho[1], ho[2]], float), right=np.array([ho[0], -ho[1], ho[2]], float))
                    base = f"ROBOT ON {float(s['max_vel']):.2f} rad/s - hold GRIP to move"
                    sess.update(active=True, epoch=s["epoch"], vmax=a.joint_vmax or float(s["max_vel"]), base=base, msg=base)
                    armed.update(left=False, right=False)    # 새 세션: 그립을 놓은 것을 본 뒤부터 (시작 전부터 쥐고 있던 그립으로는 안 움직임)
                    lost.update(left=None, right=None)
                    print(f"[xr] 실제 팔 세션 #{s['epoch']} 시작 — 그립을 누른 손만 움직임", flush=True)
            except Exception:  # noqa: BLE001
                pass
        d = tv.get_tele_data()
        raw = {"head": tv.tvuer.head_pose, "left": tv.tvuer.left_arm_pose, "right": tv.tvuer.right_arm_pose}
        t_now = time.monotonic()
        for k, M in raw.items():                      # 사람 손 · 머리 추적값은 매 프레임 조금씩 바뀜 → 그대로면 그 입력이 끊긴 것
            sig = np.asarray(M, dtype=float).ravel()
            if fresh[k]["sig"] is None or not np.array_equal(sig, fresh[k]["sig"]):
                fresh[k].update(sig=sig, t=t_now)
        if HEAD_EVT is not None and HEAD_EVT.value != fresh["head"].get("evt"):   # 같은 값이라도 받았으면 살아 있음
            fresh["head"].update(evt=HEAD_EVT.value, t=t_now)
        ok = {k: t_now - fresh[k]["t"] <= (HEAD_STALE_S if k == "head" else STALE_S) and pose_ok(raw[k]) for k in raw}
        jump, moved = {}, {}
        # 루프 한 번 (1/hz 초) 에 사람이 낼 수 없는 만큼 옮겨짐 → 그 값은 안 믿음. 루프가 늦었으면 그 시간만큼 허용 (최대 3 루프 —
        #   더 길게 멈췄다면 그 사이 값이 안 바뀌어 '값 멈춤' 이 먼저 걸리거나, 끊김 뒤 다시 붙은 것이라 튐으로 봄)
        late = 1.0 if prev_t["t"] is None else min(max((t_now - prev_t["t"]) / dt, 1.0), JUMP_LATE_MAX)
        prev_t["t"] = t_now
        for k, M in raw.items():
            p_now = np.asarray(M, dtype=float)[:3, 3]
            moved[k] = 0.0 if prev_p[k] is None else float(np.linalg.norm(p_now - prev_p[k]))
            jump[k] = prev_p[k] is not None and moved[k] > JUMP_M[k] * late
            prev_p[k] = p_now
        if jump["head"]:
            jump["left"] = jump["right"] = True       # 머리가 튀면 머리 기준 손 목표가 같이 옮겨짐 (2026-12-03 실기)
        stale = not ok["head"]
        ready = bool(d.motion_data_ready) and ok["head"]

        def lost_why(sd):
            """그 손이 멈춘 까닭 (로그용 — 어느 검사가 자주 걸리는지)."""
            w = []
            if not d.motion_data_ready:
                w.append("Quest 데이터 없음")
            for k, nm in (("head", "머리"), (sd, "손")):
                age = t_now - fresh[k]["t"]
                if age > (HEAD_STALE_S if k == "head" else STALE_S):
                    w.append(f"{nm} 값 멈춤 {age:.1f}s")
                if not pose_ok(raw[k]):
                    w.append(f"{nm} 추적 잃음")
                if jump[k] and (k == sd or k == "head"):
                    w.append(f"{nm} 위치 튐 {moved[k] * 100:.0f}cm/{late * dt * 1000:.0f}ms")
            return " · ".join(w) or "?"

        squeeze = {"left": float(d.left_ctrl_squeezeValue) > 0.5, "right": float(d.right_ctrl_squeezeValue) > 0.5}
        for sd in ("left", "right"):
            nm = "왼" if sd == "left" else "오른"
            if not (ready and ok[sd]) or jump[sd]:
                if armed[sd] and sess["active"]:
                    lost[sd] = {"t": t_now, "jump": bool(jump[sd]), "p": {k: prev_p[k].copy() for k in ("head", sd) if prev_p[k] is not None}}
                    print(f"[xr] {nm}손 멈춤 ({lost_why(sd)}) — " + ("그립을 놓았다 다시 눌러야 움직임" if jump[sd] else
                          f"{REARM_AUTO_S:.0f} 초 안에 값이 다시 들어오면 이어서 따라감"), flush=True)
                if jump[sd] and lost.get(sd):
                    lost[sd]["jump"] = True
                armed[sd] = False
            elif a.no_deadman or not squeeze[sd]:
                armed[sd] = True                      # 놓은 것을 봤음 → 다음 누름부터 따라감
                lost[sd] = None
            elif lost.get(sd) and not lost[sd]["jump"] and t_now - lost[sd]["t"] <= REARM_AUTO_S and sess["active"]:
                far = max([float(np.linalg.norm(prev_p[k] - p0)) for k, p0 in lost[sd]["p"].items() if prev_p[k] is not None] or [0.0])
                if far <= REARM_AUTO_M:
                    armed[sd] = True                  # 짧은 값 멈춤 · 추적 잃음이 튐 없이, 멈춘 자리 근처에서 풀림 → 그립을 쥔 채로 이어서 따라감
                    print(f"[xr] {nm}손 다시 따라감 ({t_now - lost[sd]['t']:.1f}s 뒤 · 멈춘 자리에서 {far * 100:.0f} cm)", flush=True)
                    lost[sd] = None
                else:
                    lost[sd]["jump"] = True           # 멈춘 사이 멀리 옮겨짐 → 그립을 놓았다 다시 눌러야 함
                    print(f"[xr] {nm}손 멈춘 사이 {far * 100:.0f} cm 옮겨짐 — 그립을 놓았다 다시 눌러야 움직임", flush=True)
        live["input"] = ready
        if real and sess["active"] and not ready:
            # Quest 입력이 아직 없음 (VR 안 들어감 · 화면 꺼짐) — 그 자리 유지 명령만 보내 세션을 살려 둠 (팔은 안 움직임)
            try:
                post(real + "/api/xr/cmd", {"names": names, "q": q_last.tolist(), "grip": {}, "press": {}, "no_input": True,
                                            "epoch": sess["epoch"]}, timeout=1.0)
                sess["msg"] = "ROBOT ON - Quest input lost (hold)" if stale else "ROBOT ON - no Quest input (enter VR)"
            except urllib.error.HTTPError as e:
                sess.update(active=False, msg="ROBOT OFF - press VR START on pick web")
                print(f"[xr] 실제 팔 세션 끝 ({e.code})", flush=True)
            except Exception:  # noqa: BLE001
                pass
        sendable = ready and (not real or sess["active"])
        if sendable:
            # 데드맨: 그립(중지) 누른 손만 그 손 자세를 목표로, 뗀 손은 지금 손목 자세 그대로
            pin.framesForwardKinematics(m, arm_ik.reduced_robot.data, q_last)
            now = {"left": arm_ik.reduced_robot.data.oMf[arm_ik.L_hand_id].homogeneous.copy(),
                   "right": arm_ik.reduced_robot.data.oMf[arm_ik.R_hand_id].homogeneous.copy()}
            # 그 손 값이 살아 있고 (안 멈춤 · 추적 중) 끊김 뒤 그립을 다시 누른 손만
            press = {sd: (a.no_deadman or squeeze[sd]) and ok[sd] and armed[sd] for sd in ("left", "right")}
            # xr_teleoperate 그대로 (절대 위치 · 컨트롤러 방향) + 위치 고정 오프셋 (gripper.yaml xr_view.hand_offset_m, 세션 내내 같음)
            #   2026-11-10: 상대 위치 · 방향 고정 등을 시험했으나 처음 방식이 가장 자연스러움 (사용자) — 처음 방식의 문제였던
            #   '로봇 손이 사람 손보다 앞' 만 오프셋으로 당김 (사람이 편한 자리에 손을 들면 로봇은 준비 자세 근처)
            tgt = {}
            for sd in ("left", "right"):
                if not press[sd]:
                    tgt[sd] = now[sd]
                    continue
                t = np.asarray(d.left_wrist_pose if sd == "left" else d.right_wrist_pose, dtype=float).copy()
                t[:3, 3] = t[:3, 3] + HAND_OFF[sd]
                tgt[sd] = t
            q_cmd = q_last
            if press["left"] or press["right"]:
                t_ik = time.monotonic()
                q_sol, _ = arm_ik.solve_ik(tgt["left"], tgt["right"], q_last, None)
                LAT["ik"].append(time.monotonic() - t_ik)
                dq = np.asarray(q_sol, dtype=float) - q_last
                big = float(np.max(np.abs(dq)))
                lim = sess["vmax"] * dt                 # 관절 속도 제한 (방향 유지, 같은 비율로 줄임)
                q_cmd = q_last + (dq * (lim / big) if big > lim else dq)
            if a.hand:
                grip = {"left": 1.0 - min(1.0, d.left_hand_pinchValue / 100.0), "right": 1.0 - min(1.0, d.right_hand_pinchValue / 100.0)}
            else:
                # televuer: ctrl_triggerValue = 10 − 트리거 × 10 (10 = 놓음 · 0 = 끝까지) → 닫힘 비율 0~1
                grip = {"left": 1.0 - d.left_ctrl_triggerValue / 10.0, "right": 1.0 - d.right_ctrl_triggerValue / 10.0}
            if real:
                try:
                    t_post = time.monotonic()
                    res = post(real + "/api/xr/cmd", {"names": names, "q": q_cmd.tolist(), "grip": grip, "press": press,
                                                      "epoch": sess["epoch"]}, timeout=1.0)
                    LAT["post"].append(time.monotonic() - t_post)
                    q_last = np.array([res["q"][n] for n in names])     # 잡기 웹이 받아들인 (안전 검사 · 서버 속도 제한 후) 목표에서 이어감
                    n_ok += 1
                    h = res.get("hands") or {}
                    stops = [f"{k[0].upper()}:{en(v.get('reason', ''))}" for k, v in h.items() if v.get("level") == "stop"]
                    short = lambda sd: bool(lost.get(sd)) and not lost[sd]["jump"] and t_now - lost[sd]["t"] <= REARM_AUTO_S
                    rearm = [sd[0].upper() for sd in ("left", "right") if squeeze[sd] and not armed[sd] and not short(sd)]
                    wait = [sd[0].upper() for sd in ("left", "right") if squeeze[sd] and not armed[sd] and short(sd)]
                    sess["msg"] = (("STOP: " + " / ".join(stops))[:60] if stops else
                                   f"{'/'.join(rearm)}: release GRIP, press again" if rearm else
                                   f"{'/'.join(wait)}: input paused - keep holding" if wait else sess["base"])
                except urllib.error.HTTPError as e:
                    sess.update(active=False, msg="ROBOT OFF - press VR START on pick web")
                    print(f"[xr] 실제 팔 세션 끝 ({e.code}: {e.read().decode(errors='ignore')[:120]})", flush=True)
                except Exception as e:  # noqa: BLE001
                    print(f"[xr] 잡기 웹 전송 실패: {e}", flush=True)
            else:
                q_last = q_cmd
                n_ok += 1
            if viewer_ok:
                try:
                    post(a.viewer + "/api/ext", {"names": names, "q": q_last.tolist(), "grip": grip,
                                                 "src": "실제 팔 목표" if real else "xr_teleoperate (가상)"})
                except Exception:  # noqa: BLE001
                    pass
        if time.monotonic() - t_print > 2.0:
            st = ("Quest 입력 끊김 (값이 안 바뀜 — 팔은 그 자리)" if stale and d.motion_data_ready else "Quest 입력 기다림") if not ready else (
                "입력 받는 중" if not real else ("실제 팔 세션 중" if sess["active"] else "잡기 웹 [VR 시작] 기다림"))
            print(f"[xr] {st} · 보낸 수 {n_ok}", flush=True)
            t_print = time.monotonic()

    last_err = ""
    try:
        while True:
            t_loop = time.monotonic()
            if LAT["last"] is not None:
                LAT["period"].append(t_loop - LAT["last"])
            LAT["last"] = t_loop
            if t_loop - LAT["t0"] > LAT_EVERY_S:
                lat_report()
            try:
                step()
            except KeyboardInterrupt:
                raise
            except Exception as e:  # noqa: BLE001 — 한 번 실패해도 멈추지 않음 (실제 팔은 잡기 웹 1.5 초 · arm_server 0.2 초 뒤 멈춤)
                msg = f"{type(e).__name__}: {e}"
                if msg != last_err:
                    import traceback
                    print(f"[xr] ⚠ 오류 (계속 돎): {msg}\n{traceback.format_exc(limit=4)}", flush=True)
                    last_err = msg
            time.sleep(max(0.0, dt - (time.monotonic() - t_loop)))
    except KeyboardInterrupt:
        pass
    finally:
        if real and sess["active"]:
            try:
                post(real + "/api/xr/stop", {"go_home": False, "epoch": sess["epoch"]}, timeout=2.0)   # 그 자리에 멈춤 (복귀 안 함)
            except Exception:  # noqa: BLE001
                pass
        try:
            tv.close()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
