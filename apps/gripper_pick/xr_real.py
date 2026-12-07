"""
xr_real.py — VR 조작 (xr_teleoperate H2 IK) → 실제 팔 · 그리퍼.  잡기 웹 (pick_web.py) 안에서 돔

  흐름: Quest → apps/gripper_pick/xr_virtual.py --real (televuer + H2_ArmIK, 30 Hz) → 잡기 웹 POST /api/xr/cmd
        → 여기서 안전 검사 → arm_server /stream (팔) · Dex1 (그리퍼). 녹화는 잡기 웹 녹화기 그대로 (state/action 16 + 카메라).

  시작은 사람이 잡기 웹 [VR 시작] 을 눌러야 함 (xr_virtual 은 세션이 열릴 때만 보냄).

  안전 (겹겹이):
   - 시작 조건: 실기 팔 (카메라만 · 다른 동작 중이면 거부) · arm_server hold · 485 보드 · 앞 에피소드 결정 (테이블 · 카메라 숙임은 경고만)
   - 팔 속도: arm_server 스트림 max_vel (기본 gripper.yaml xr_view.real_max_vel 0.3 rad/s, 상한 1.0)
   - 데드맨: 그립(중지)을 누른 손만 팔이 움직임. 그리퍼는 트리거만 따름 — 놓음 75 mm ~ 끝까지 42 mm (물건 50 mm 고정, 그 아래로 안 닫힘)
   - 손별 검사: 몸통 (팔 겉면 ↔ 몸 앞면) · 다른 팔 (겉면 사이) · 테이블 (잰 평면) · 뒤 한계 → 걸리면 그 손은 이번 명령을 버리고 그 자리
   - 한 번에 크게 다른 목표 (관절 0.5 rad 넘게 — IK 가 튐) 는 버림
   - 끝 자세만이 아니라 지난 목표 → 새 목표 직선 중간도 0.05 rad 마다 검사 (arm_server 는 14 축 같은 비율로 그 직선 위로만 감)
   - 명령 · 실측 차이 > pick.track_abort_deg → 세션 끝 (걸리거나 부딪힘)
   - 값이 안 오면: arm_server 가 0.2 초 뒤 그 자리 멈춤, 1.5 초 넘으면 여기서 세션 끝
   - [정지] · 입력 끊김 · 안전 검사 · 오류 → 세션 끝 (팔은 마지막 목표에서 멈춤, 0 자세로 가지 않음)
   - [■ 끝] 버튼 (사람이 누름) 만 → 쓴 손을 준비 자세로 자동 복귀 (pc.plan_ready: 위로 든 뒤 이동), 녹화에 포함
     → 에피소드 = 넣고 · 돌아오기 (연속 동작용). 복귀 중 [정지] 는 그 자리 멈춤, 녹화는 거기서 끝
"""
import math
import re
import threading
import time
import urllib.error

import numpy as np
import pinocchio as pin
from fastapi import HTTPException

import pick_core as pc
import vr_settings
from pick_core import P

X = vr_settings.get()       # 시작 때 값 (기본 gripper.yaml xr_view + 웹에서 바꾼 data/settings/vr.json). 세션마다 다시 읽음
MAX_VEL_CAP = 1.0           # VR 실기 스트림 max_vel 상한 [rad/s]
JUMP_RAD = 0.5              # 한 명령에서 관절 목표가 이보다 크게 바뀌면 버림 (IK 튐)
PATH_STEP = 0.05            # 지난 목표 → 새 목표 직선 중간도 이 간격 [rad, 가장 많이 움직이는 관절] 마다 검사 (보통 한 명령 ≈ 0.01 rad 라 중간 없음)
IDLE_END_S = 1.5            # 이 시간 넘게 명령이 없으면 세션 끝
if "object_mm" not in P:
    raise SystemExit("[xr] gripper.yaml pick.object_mm (잡는 물건 크기) 없음")
OBJ_MM = float(P["object_mm"])

def grip_open_of(cfg):
    """트리거 놓음 = 이만큼 벌림 (xr_view.grip_open_mm — 스크립트 잡기와 따로). 물건보다 4 mm 넘게 커야 함."""
    g = min(float(cfg["grip_open_mm"]), pc.gap_mm(pc.Q_HI))
    if g <= OBJ_MM + 4:
        raise ValueError(f"grip_open_mm {g} — 물건 {OBJ_MM} mm 보다 4 mm 넘게 커야 함")
    return g


def grip_close_of(cfg):
    """트리거 끝까지 = 이만큼 닫음 [mm] (xr_view.grip_close_pct — 웹 VR 설정). 벌림보다 3 mm 넘게 좁아야 함."""
    vr_settings.check_pair(cfg)
    return max(vr_settings.close_mm(cfg["grip_close_pct"]), pc.gap_mm(pc.Q_LO))


GRIP_OPEN_MM = grip_open_of(X)
try:
    GRIP_CLOSE_MM = grip_close_of(X)
except ValueError:                                   # 저장된 값이 어긋나도 잡기 웹은 뜨게 — 세션 시작 때 다시 검사해 거부
    GRIP_CLOSE_MM = max(OBJ_MM - float(P["squeeze_mm"]), pc.gap_mm(pc.Q_LO))
SQUEEZE_Q = float(P["squeeze_mm"]) / pc.MM_PER_RAD   # 그리퍼를 지금 손가락 위치보다 이만큼만 더 조임 (≈ 8 mm) — 물건에 막혀도
                                                      #   완전 닫힘까지 억지로 조이지 않음 (계속 힘이 걸리면 과열). 자동 잡기의 squeeze_mm 와 같음


class XRTeleop:
    def __init__(self, runner):
        self.r = runner
        self.mdl = pc.Model()            # 따로 만든 모델 — 녹화 · 계획 스레드와 pinocchio Data 를 같이 쓰지 않음 (검사 값이 섞이지 않게)
        self.lk = threading.Lock()
        self.active = False
        self.tok = None
        self.epoch = 0
        self.q = None                  # 마지막으로 arm_server 가 받은 목표 (제어 순서, rad)
        self.q0_named = {}
        self.cfg = dict(X)               # 이번 세션 설정 (세션 시작 때 vr_settings 에서 다시 읽음)
        self.grip_open_mm, self.grip_close_mm = GRIP_OPEN_MM, GRIP_CLOSE_MM
        self.max_vel = float(X["real_max_vel"])
        self.t_last = 0.0
        self.n = 0
        self.msg = "꺼짐"
        self.hands = {s: {"state": "대기", "reason": "", "level": "idle"} for s in pc.SIDES}
        self.grip_last = {s: None for s in pc.SIDES}
        self.byname = {n: i for i, n in self.mdl.qname.items()}
        threading.Thread(target=self._watchdog, daemon=True).start()

    # ---------- 안전 검사 ----------
    def _path_why(self, q0, q1, sides):
        """q0 → q1 직선 (관절 공간 — arm_server 가 14 축 같은 비율로 이 직선 위로만 움직임) 중간 자세를 PATH_STEP 마다 검사.
        끝 두 자세는 이미 검사함. → 처음 걸린 이유 목록 (비면 OK)"""
        n = int(math.ceil(float(np.max(np.abs(q1 - q0))) / PATH_STEP))
        for k in range(1, n):
            q = q0 + (q1 - q0) * (k / n)
            for side in sides:
                why = self.check(q, side)
                if why:
                    return why
        return []

    def check(self, qm, side):
        """그 손이 이 자세로 가도 되는지 → 이유 목록 (비면 OK)."""
        mdl, why = self.mdl, []
        g = mdl.body_clear(qm, side)                             # 팔 겉면 ↔ 몸 겉면 실제 거리 (아래 값)
        if g < float(self.cfg["body_clear_m"]):
            _, part, pt = mdl.body_clear(qm, side, detail=True)
            why.append(f"몸통 {g * 100:.1f} cm ({part} ↔ {mdl.body_region(pt)})")
        plane = None if getattr(self, "no_table", False) else self.r.table_plane
        low = None if plane is None else mdl.table_low(qm, side, plane, self.cfg["table_x_min_m"])   # 그리퍼 · 손목 · 팔꿈치 겉면
        if low is not None and low * 1000 < float(P["tip_clear_mm"]):
            why.append(f"테이블 {low * 1000:.0f} mm")
        ag = mdl.arm_clear(qm)                                  # 양팔 겉면 사이 (구 묶음 — 실제보다 작게만 나옴)
        if ag < float(self.cfg["arm_clear_m"]):
            _, pair = mdl.arm_clear(qm, detail=True)
            why.append(f"다른 팔 {max(ag, 0.0) * 100:.1f} cm" + (f" ({pair})" if pair else ""))
        back = mdl.arm_back(qm, side)                          # 팔 겉면 가장 뒤
        if back < float(self.cfg["back_limit_m"]):
            why.append(f"뒤로 {back * 100:.1f} cm")
        return why

    # ---------- 세션 ----------
    def start(self, max_vel, cam_pitch_max, no_table=False):
        r = self.r
        with self.lk:
            if self.active:
                raise HTTPException(409, "이미 VR 조작 중")
            if getattr(r, "cam_only", False):
                raise HTTPException(409, "카메라만 모드 — 팔 없음 (start_gripper.sh 로 실행)")
            if r.busy():
                raise HTTPException(409, "다른 동작 중")
            if r.rec.pending is not None:
                raise HTTPException(409, "앞 에피소드를 [저장] 또는 [버리기] 먼저")
            if r.table_plane is None and not no_table:        # 안 쟀으면 테이블 검사 없이 (경고만, 2026-12-02)
                no_table = True
                r.say("⚠ 테이블 안 잼 — 테이블 검사 없이 VR 조작 (그리퍼가 테이블에 닿아도 멈추지 않음)")
            if not (0.0 < float(max_vel) <= MAX_VEL_CAP):
                raise HTTPException(400, f"속도 0 ~ {MAX_VEL_CAP} rad/s")
            try:                         # 웹에서 바꾼 설정은 이번 세션부터 (조작 중에는 안 바뀜)
                cfg = vr_settings.get()
                self.cfg, self.grip_open_mm, self.grip_close_mm = cfg, grip_open_of(cfg), grip_close_of(cfg)
            except ValueError as e:
                raise HTTPException(409, f"VR 설정 이상: {e}")
            ok, msg, q_now = pc.arm_ready_check()
            if not ok:
                raise HTTPException(409, msg)
            qm0 = self.mdl.to_model(q_now)
            off = [f"{'오른팔' if s == 'right' else '왼팔'} {pc.ready_info(self.mdl, qm0, s)['dist_cm']} cm"
                   for s in pc.SIDES if not pc.at_ready(self.mdl, qm0, s)]
            if off:                      # 에피소드는 항상 같은 시작 자세 (학습 · 정책 시작 검사)
                raise HTTPException(409, f"준비 자세가 아님 ({', '.join(off)}) — 먼저 [준비 자세로]")
            cp = r.cam_pitch.read() if r.cam_pitch else None   # 경고만 (시작은 막지 않음, 2026-12-02)
            if cp is not None and abs(cp["diff"]) > cam_pitch_max:
                r.say(f"⚠ 카메라 숙임 기준과 {cp['diff']:+.2f}° — 카메라로 잰 테이블 높이 · 녹화 영상이 다를 수 있음 (거치대를 맞추는 것을 권장)")
            if not r.sim:
                import glob
                if not glob.glob("/dev/ttyUSB*"):
                    raise HTTPException(409, "485–USB 보드 포트(/dev/ttyUSB*) 없음")
            try:
                b = pc.call("/stream/begin", {"max_vel": float(max_vel)})
            except urllib.error.HTTPError as e:
                raise HTTPException(409, f"arm_server 가 스트림을 안 엶 ({e.code}: {e.read().decode(errors='ignore')[:120]})")
            except Exception as e:  # noqa: BLE001
                raise HTTPException(409, f"arm_server 응답 없음 ({type(e).__name__})")
            self.tok = b["token"]
            self.q = np.radians(np.asarray(b["target_deg"], dtype=float))
            self.max_vel = float(max_vel)
            pc.LAST_CMD.update(q=self.q.copy(), t=time.time())
            qm = self.mdl.to_model(self.q)
            self.q0_named = {self.mdl.qname[i]: float(qm[i]) for s in pc.SIDES for i in self.mdl.idx[s]}
            self.grip_last = {s: None for s in pc.SIDES}
            self.used = set()              # 실제로 움직인 손 — 녹화 meta side (학습 손 고르기에 씀)
            self.stop_cnt, self.stop_last = {}, {"left": "", "right": ""}   # 손이 멈춘 이유별 횟수 (세션 끝에 요약 — 기준 조정용)
            self.hands = {s: {"state": "대기 (그립을 누르면 따라감)", "reason": "", "level": "idle"} for s in pc.SIDES}
            self.n, self.t_last = 0, time.time()
            self.epoch += 1
            r.stop_evt.clear()             # 예전 [정지] 가 남아 이번 세션 [■ 끝] 복귀를 막지 않게 — 이 세션 중 누른 [정지] 만 봄
            self.active = True
            self.no_table = bool(no_table)
            self.msg = f"VR 조작 중 (관절 {self.max_vel:.2f} rad/s" + (", 테이블 검사 끔)" if self.no_table else ")")
        with r.lk:
            r.phase, r.stage, r.waiting = "vr", "VR 조작", False
        r.stage_idx = 1
        if r.rec_on:
            try:
                r.rec.start(r.rec_name, r.rec_cameras(), r.rec_state_names(), r.rec_sample,
                            {"side": "both", "mode": "vr", "stages": ["시작", "VR 조작", "준비 자세 복귀"], "table_plane": r.table_plane,
                             "max_vel": self.max_vel},
                            fit=r.rec_new["fit"], task=r.rec_new["task"])
                r.say(f"녹화 시작 → {r.rec_name} (VR)")
            except (ValueError, RuntimeError) as e:
                self.stop(f"녹화 시작 못 함: {e}")
                raise HTTPException(409, f"녹화 시작 못 함: {e}")
        r.say(f"VR 조작 시작 — 관절 {self.max_vel:.2f} rad/s, 그립을 누른 손만 움직임" + (" · ⚠ 테이블 검사 끔" if self.no_table else ""))
        return {"ok": True, "epoch": self.epoch, "q": self.q0_named}

    def _note_stop(self, side, why, events, text):
        """손이 멈춘 이유 기록 (잠금 안에서 부름) — 같은 이유가 이어지면 한 번만 셈."""
        keys = [re.sub(r"\s*[-+]?\d+(\.\d+)?\s*(cm|mm|°)?", "", w).strip() or w for w in why]
        k = " · ".join(keys)
        if self.stop_last.get(side) != k:
            self.stop_last[side] = k
            for kk in keys:
                self.stop_cnt[kk] = self.stop_cnt.get(kk, 0) + 1
            events.append(f"{'왼' if side == 'left' else '오른'}손 멈춤 — {text}")

    def stop(self, why="VR 끝", go_home=False):
        """세션 끝. go_home = 사람이 [■ 끝] 을 눌렀을 때만 True → 쓴 손을 준비 자세로 (녹화는 복귀 끝까지)."""
        r = self.r
        with self.lk:
            if not self.active:
                return False
            if go_home and r.stop_evt.is_set():
                go_home = False              # [■ 끝] 과 [정지] 가 겹침 — 정지가 이김 (복귀 안 함, 정지 신호도 그대로 둠)
            self.active = False
            tok, self.tok = self.tok, None
            self.msg = f"꺼짐 — {why}"
        try:
            pc.call("/stream/end", {"token": tok}, timeout=2.0)
        except Exception:  # noqa: BLE001 — arm_server 가 2 초 뒤 세션을 닫음, 팔은 마지막 목표에서 멈춤
            pass
        used, n_cmd = set(getattr(self, "used", set())), self.n
        cnt = getattr(self, "stop_cnt", {})
        if cnt:
            r.say("VR 손 멈춤 요약 — " + " · ".join(f"{k} {v} 번" for k, v in sorted(cnt.items(), key=lambda x: -x[1])))
        with r.lk:
            r.phase, r.stage = "idle", f"VR 끝 ({why})"
        if go_home and used and not r.stop_evt.is_set():
            r.th = threading.Thread(target=self._go_home, args=(sorted(used), why, n_cmd), daemon=True)
            r.th.start()                     # r.th 가 도는 동안 busy() — VR 시작 · 다른 동작 안 됨, [정지] 로 멈춤
            return True
        r.say(f"VR 조작 끝 — {why} (팔은 마지막 목표에서 멈춤)")
        self._finish_rec(used, why, n_cmd)
        return True

    def _finish_rec(self, used, why, n_cmd, extra=None):
        r = self.r
        if r.rec.active:
            side = next(iter(used)) if len(used) == 1 else "both"     # 한 손만 썼으면 그 손 (학습 웹 손 고르기)
            pnd = r.rec.finish(True, "vr", {"why": why, "n_cmd": n_cmd, "side": side, "hands_used": sorted(used), **(extra or {})})
            r.say(f"녹화 끝 ({pnd['n']} 프레임) — [저장] 또는 [버리기] 를 고르세요")

    def _go_home(self, sides, why, n_cmd):
        """[■ 끝] 뒤: 쓴 손마다 준비 자세로 (잡기 웹 [준비 자세로] 와 같은 pc.plan_ready). 녹화는 계속 → 끝나면 저장 결정."""
        r = self.r
        with r.lk:
            r.phase, r.stage = "running", "준비 자세로 복귀"
        r.stage_idx = 2                      # 녹화 stage: 0 시작 · 1 VR 조작 · 2 복귀
        res = "준비 자세 복귀 끝"
        try:
            t_end = time.time() + 3.0
            while True:                      # 앞 스트림이 닫힐 때까지
                ok, msg, q_now = pc.arm_ready_check()
                if ok or time.time() > t_end:
                    break
                time.sleep(0.1)
            if not ok:
                raise RuntimeError(msg)
            pc.set_speed(min(float(r.speed), 2.0))
            floor = r.table_z if not getattr(self, "no_table", False) else None
            for side in sides:
                ok, msg, q_now = pc.arm_ready_check()
                if not ok:
                    raise RuntimeError(msg)
                segs, info = pc.plan_ready(self.mdl, q_now, side, floor)     # XR 전용 모델 (녹화 스레드와 Data 안 겹침)
                if segs is None:
                    if "이미" in str(info):
                        continue
                    raise RuntimeError(f"{side} {info}")
                for sg in segs:
                    with r.lk:
                        r.stage = f"{side} {sg.name}"
                    ok2, m2 = pc.run_seg(self.mdl, sg, r.stop_evt)
                    r.say(f"복귀 {side} {sg.name}: {m2}")
                    if not ok2:
                        raise RuntimeError(m2)
        except Exception as e:  # noqa: BLE001
            res = f"복귀 중 멈춤 — {e}"
        with r.lk:
            r.phase, r.stage = ("done" if res.endswith("끝") else "stopped"), res
        r.say(f"VR 조작 끝 — {why} · {res}")
        self._finish_rec(set(sides), why, n_cmd, {"home": res})

    def _watchdog(self):
        while True:
            time.sleep(0.2)
            if self.active and time.time() - self.t_last > IDLE_END_S:
                self.stop(f"VR 입력이 {IDLE_END_S} 초 넘게 없음")

    # ---------- 한 명령 ----------
    def cmd(self, names, q, grip, press, no_input=False, epoch=None):
        r, mdl = self.r, self.mdl
        events = []                                    # 새로 멈춘 손 (이유가 바뀐 때만) — 잠금 밖에서 로그
        with self.lk:
            if not self.active:
                raise HTTPException(409, f"VR 세션 없음 ({self.msg})")
            if epoch is not None and epoch != self.epoch:   # 지난 세션의 명령 (연결 프로그램이 세션 끝을 놓침) — 버림
                raise HTTPException(409, f"VR 세션 번호가 다름 ({epoch} ≠ {self.epoch})")
            if no_input:                       # Quest 입력 없음 — 팔 · 그리퍼는 그대로, 세션만 유지
                for side in pc.SIDES:
                    self.hands[side] = {"state": "Quest 입력 없음", "reason": "Quest 에서 'Virtual Reality' 를 누르세요", "level": "idle"}
                press, grip = {}, {}
            qm_now = mdl.to_model(self.q)
            qm_in = qm_now.copy()
            for n, v in zip(names, q):
                i = self.byname.get(n)
                if i is not None and np.isfinite(v):
                    qm_in[i] = float(v)
            cand = qm_now.copy()
            for side in (() if no_input else pc.SIDES):
                ix = mdl.idx[side]
                if not press.get(side):
                    self.hands[side] = {"state": "대기 (그립 안 누름)", "reason": "", "level": "idle"}
                    continue
                jump = float(np.max(np.abs(qm_in[ix] - qm_now[ix])))
                if jump > JUMP_RAD:
                    self.hands[side] = {"state": "멈춤", "reason": f"목표가 한 번에 {math.degrees(jump):.0f}° 바뀜 (IK 튐)", "level": "stop"}
                    self._note_stop(side, ["IK 튐"], events, self.hands[side]["reason"])
                    continue
                trial = cand.copy()
                trial[ix] = np.clip(qm_in[ix], mdl.lo[ix], mdl.hi[ix])
                why = self.check(trial, side)
                if why:
                    self.hands[side] = {"state": "멈춤", "reason": " · ".join(why), "level": "stop"}
                    self._note_stop(side, why, events, self.hands[side]["reason"])
                    continue
                cand = trial
                self.stop_last[side] = ""
                self.used.add(side)
                self.hands[side] = {"state": "따라감", "reason": "", "level": "ok"}
            moved = [s for s in pc.SIDES if np.any(np.abs(cand[mdl.idx[s]] - qm_now[mdl.idx[s]]) > 1e-9)]
            bad = self._path_why(qm_now, cand, moved) if moved else []
            if bad:                                    # 끝 자세는 괜찮아도 가는 길 (직선) 중간이 걸림 — 움직인 손 모두 이번 명령 버림
                cand = qm_now.copy()
                for side in moved:
                    self.hands[side] = {"state": "멈춤", "reason": "가는 길: " + " · ".join(bad), "level": "stop"}
                    self._note_stop(side, ["가는 길 " + w for w in bad], events, self.hands[side]["reason"])
            tok = self.tok
        for e in events:
            print(f"[pick] VR {e}", flush=True)
        try:
            res = pc.call("/stream/cmd", {"token": tok, "deg": np.degrees(mdl.to_ctrl(cand)).tolist()}, timeout=1.0)
        except urllib.error.HTTPError as e:
            if self.tok == tok:                # 그 사이 새 세션이 열렸으면 그 세션은 건드리지 않음
                self.stop(f"arm_server 가 명령 거부 ({e.code})")
            raise HTTPException(409, "arm_server 세션 끝 — 잡기 웹에서 [VR 시작] 다시")
        except Exception as e:  # noqa: BLE001
            if self.tok == tok:
                self.stop(f"arm_server 응답 없음 ({type(e).__name__})")
            raise HTTPException(409, "arm_server 응답 없음")
        tgt = np.radians(np.asarray(res["target_deg"], dtype=float))
        lag = float(np.max(np.abs(np.asarray(res["target_deg"]) - np.asarray(res["meas_deg"]))))
        with self.lk:
            if not self.active or self.tok != tok:  # 보내는 사이 [정지] · [VR 끝] — 그리퍼 명령도 안 보냄
                raise HTTPException(409, f"VR 세션 없음 ({self.msg})")
            self.q = tgt
            self.n += 1
            self.t_last = time.time()
        pc.LAST_CMD.update(q=tgt.copy(), t=time.time())
        if lag > float(P["track_abort_deg"]):
            self.stop(f"명령과 실측이 {lag:.1f}° 차이 — 걸렸거나 부딪힘")
            raise HTTPException(409, "명령 · 실측 차이 — 세션 끝")
        # 그리퍼: 트리거만 따름 (그립과 상관없이 — 당기면 닫힘, 놓으면 벌림). Quest 입력이 없으면 그대로
        for side in pc.SIDES:
            if grip.get(side) is not None:
                self._grip(side, grip[side])
        qm = mdl.to_model(tgt)
        return {"ok": True, "hands": self.hands, "vel_clip": bool(res.get("vel_clip")), "lag_deg": round(lag, 1),
                "q": {mdl.qname[i]: float(qm[i]) for s in pc.SIDES for i in mdl.idx[s]}}

    def grip_target(self, closing, q_meas):
        """트리거 닫힘 비율 · 지금 손가락 q → 보낼 목표 q. 닫는 쪽은 지금 위치보다 SQUEEZE_Q 까지만 (물건에 막히면 거기서 멈춤)."""
        c = min(max(float(closing), 0.0), 1.0)
        want = pc.q_for_gap(self.grip_open_mm - c * (self.grip_open_mm - self.grip_close_mm))   # 트리거 0 → 벌림 · 1 → 닫힘 (웹 VR 설정)
        if q_meas is None:
            return None                     # 그리퍼 상태를 모르면 안 보냄
        return min(max(max(want, float(q_meas) - SQUEEZE_Q), pc.Q_LO), pc.Q_HI)

    def _grip(self, side, closing):
        st = self.r.grip.state(side)
        gq = self.grip_target(closing, None if st is None else st.get("q"))
        if gq is None:
            return
        if self.grip_last[side] is None or abs(gq - self.grip_last[side]) > 0.03:
            if self.r.grip.set(side, gq):
                self.grip_last[side] = gq

    def state(self):
        with self.lk:
            age = None if not self.active else round(time.time() - self.t_last, 2)
            return {"active": self.active, "epoch": self.epoch, "msg": self.msg, "max_vel": self.max_vel, "n": self.n,
                    "age_s": age, "hands": self.hands, "q0": self.q0_named if self.active else None,
                    "hand_offset": self.cfg["hand_offset_m"]}
