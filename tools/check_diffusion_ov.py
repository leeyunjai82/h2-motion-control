#!/usr/bin/env python3
"""
check_diffusion_ov.py — Diffusion Policy 를 OpenVINO (CPU · NPU · GPU) 로 돌릴 수 있는지 확인만 함 (실행 코드 · 모델은 안 바꿈)

  source activate_tv.sh
  python tools/check_diffusion_ov.py                                   → diffusion 모델 목록
  python tools/check_diffusion_ov.py <모델> --device NPU               → 변환 · 결과 비교 · 추론 시간
  python tools/check_diffusion_ov.py <모델> --device NPU --steps 100,10

  하는 일
    1. 모델의 두 부분을 OpenVINO 로 바꿈: 관측 인코더 (카메라 ResNet + 관절) · 노이즈 제거 UNet (한 번 추론에 steps 번 반복)
       바꾼 파일은 scratch 폴더 (기본: data/cache/diffusion_ov/<모델>) — 모델 폴더는 건드리지 않음
    2. 같은 입력 · 같은 노이즈로 torch 결과와 OpenVINO 결과 차이 (정규화된 동작 값, 최대 절댓값)
    3. 한 번 추론 (동작 chunk 하나) 시간: torch CPU vs OpenVINO <장치>, 반복 횟수별 (--steps)
  입력은 모델 크기에 맞춘 무작위 값 (정확도가 아니라 '돌아가는지 · 같은 값이 나오는지 · 얼마나 빠른지' 만 봄)
  반복 횟수를 줄이면 (예 10) 빨라지지만 정확도 영향은 오프라인 평가로 따로 확인해야 함.
"""
import argparse
import json
import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

try:
    import lerobot  # noqa: F401
    import openvino  # noqa: F401
except ImportError:
    from pitron.learning import lerobot_env
    py = lerobot_env.python()
    if not os.path.isfile(py) or os.environ.get("H2_DIFFOV_REEXEC"):
        sys.exit(f"❌ lerobot · openvino 없음 — {lerobot_env.missing_msg(py)}")
    os.environ["H2_DIFFOV_REEXEC"] = "1"
    os.execv(py, [py, os.path.abspath(__file__)] + sys.argv[1:])

from pitron import paths  # noqa: E402

MODEL_DIR = paths.data_dir("policies", legacy="gripper/models")


def read_json(p):
    try:
        with open(p, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def list_models():
    ms = sorted(n for n in (os.listdir(MODEL_DIR) if os.path.isdir(MODEL_DIR) else [])
                if (read_json(os.path.join(MODEL_DIR, n, "config.json")) or {}).get("type") == "diffusion")
    print(f"diffusion 모델 ({MODEL_DIR}): {len(ms)} 개")
    for n in ms:
        h2 = read_json(os.path.join(MODEL_DIR, n, "h2_model.json")) or {}
        print(f"  {n:40s} 데이터셋 {h2.get('dataset') or '?'}  step {h2.get('step') or '?'}")
    if ms:
        print(f"\n실행 예:  python tools/check_diffusion_ov.py {ms[-1]} --device NPU")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", nargs="?")
    ap.add_argument("--device", default="CPU", help="OpenVINO 장치 CPU · NPU · GPU")
    ap.add_argument("--steps", default="", help="노이즈 제거 반복 횟수 목록 (예 100,10). 기본: 모델 설정값과 10")
    ap.add_argument("--repeat", type=int, default=3, help="시간 잴 때 반복 (평균 · 최대)")
    ap.add_argument("--out", default=None, help="변환 파일 폴더 (기본 data/cache/diffusion_ov/<모델>)")
    a = ap.parse_args()
    if not a.model:
        list_models()
        return 0
    md = os.path.join(MODEL_DIR, a.model)
    cfgj = read_json(os.path.join(md, "config.json")) or {}
    if cfgj.get("type") != "diffusion":
        list_models()
        return f"\n❌ diffusion 모델이 아님: {a.model} ({cfgj.get('type')})"

    import numpy as np
    import torch
    import openvino as ov
    import lerobot.policies  # noqa: F401
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class
    from diffusers import DDIMScheduler

    torch.set_grad_enabled(False)
    cfg = PreTrainedConfig.from_pretrained(md)
    cfg.device = "cpu"
    pol = get_policy_class(cfg.type).from_pretrained(md, config=cfg)
    pol.eval()
    dm = pol.diffusion
    c = pol.config
    n_obs, hor, adim = c.n_obs_steps, c.horizon, c.action_feature.shape[0]
    sdim = c.robot_state_feature.shape[0]
    cams = list(c.image_features)
    ish = tuple(c.image_features[cams[0]].shape) if cams else None
    base_steps = dm.num_inference_steps
    steps = [int(s) for s in a.steps.split(",") if s.strip()] if a.steps else sorted({base_steps, 10}, reverse=True)
    print(f"[확인] {a.model} · 관측 {n_obs} · horizon {hor} · 실행 {c.n_action_steps} 개 · 동작 {adim} · 카메라 {len(cams)} {ish} · "
          f"스케줄러 {c.noise_scheduler_type} {base_steps} 회 · OpenVINO {a.device}", flush=True)

    g = torch.Generator().manual_seed(0)
    batch = {"observation.state": torch.randn(1, n_obs, sdim, generator=g)}
    if cams:
        batch["observation.images"] = torch.rand(1, n_obs, len(cams), *ish, generator=g)
    noise = torch.randn(1, hor, adim, generator=g)

    class Enc(torch.nn.Module):
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, state, images=None):
            b = {"observation.state": state}
            if images is not None:
                b["observation.images"] = images
            return self.m._prepare_global_conditioning(b)

    class Unet(torch.nn.Module):
        def __init__(self, u):
            super().__init__()
            self.u = u

        def forward(self, sample, t, cond):
            return self.u(sample, t, global_cond=cond)

    enc, unet = Enc(dm).eval(), Unet(dm.unet).eval()
    enc_in = (batch["observation.state"],) + ((batch["observation.images"],) if cams else ())
    cond_t = enc(*enc_in)
    t_ex = torch.full((1,), int(dm.noise_scheduler.timesteps[0]) if len(dm.noise_scheduler.timesteps) else 0, dtype=torch.long)

    out = a.out or os.path.join(paths.data_dir("cache"), "diffusion_ov", a.model)
    os.makedirs(out, exist_ok=True)
    core = ov.Core()
    t0 = time.time()
    try:
        m_enc = ov.convert_model(enc, example_input=enc_in)
        m_unet = ov.convert_model(unet, example_input=(noise, t_ex, cond_t))
        ov.save_model(m_enc, os.path.join(out, "encoder.xml"), compress_to_fp16=False)
        ov.save_model(m_unet, os.path.join(out, "unet.xml"), compress_to_fp16=False)
    except Exception as e:  # noqa: BLE001
        return f"❌ OpenVINO 변환 실패: {type(e).__name__}: {str(e)[:300]}"
    print(f"  변환: {time.time() - t0:.1f} s → {out}", flush=True)
    hint = {"INFERENCE_PRECISION_HINT": "f32"} if a.device == "CPU" else {}
    t0 = time.time()
    try:
        c_enc = core.compile_model(core.read_model(os.path.join(out, "encoder.xml")), a.device, hint)
        c_unet = core.compile_model(core.read_model(os.path.join(out, "unet.xml")), a.device, hint)
    except Exception as e:  # noqa: BLE001
        return f"❌ {a.device} 에서 컴파일 실패 (이 장치가 지원 안 하는 연산일 수 있음): {type(e).__name__}: {str(e)[:300]}"
    print(f"  {a.device} 컴파일: {time.time() - t0:.1f} s", flush=True)

    def sched(kind, n):
        s = dm.noise_scheduler if kind == "same" else DDIMScheduler.from_config(dm.noise_scheduler.config)
        s.set_timesteps(n)
        return s

    def run_torch(kind, n):
        s = sched(kind, n)
        cond = enc(*enc_in)
        x, gg = noise.clone(), torch.Generator().manual_seed(1)
        for t in s.timesteps:
            eps = unet(x, torch.full((1,), int(t), dtype=torch.long), cond)
            x = s.step(eps, t, x, generator=gg).prev_sample
        return x

    def run_ov(kind, n):
        s = sched(kind, n)
        cond = torch.from_numpy(np.asarray(c_enc([t.numpy() for t in enc_in])[0]))
        x, gg = noise.clone(), torch.Generator().manual_seed(1)
        for t in s.timesteps:
            eps = torch.from_numpy(np.asarray(c_unet([x.numpy(), np.full((1,), int(t), dtype=np.int64), cond.numpy()])[0]))
            x = s.step(eps, t, x, generator=gg).prev_sample
        return x

    def timed(fn, *args):
        ms, res = [], None
        for _ in range(max(1, a.repeat)):
            t0 = time.perf_counter()
            res = fn(*args)
            ms.append((time.perf_counter() - t0) * 1000)
        return res, ms

    start, end = n_obs - 1, n_obs - 1 + c.n_action_steps
    budget = c.n_action_steps / 30.0 * 1000
    print(f"  실시간 기준: 동작 {c.n_action_steps} 개 = 30 Hz 에서 {budget:.0f} ms 안에 다음 chunk 가 나와야 멈칫하지 않음", flush=True)
    for kind in ("same", "ddim"):
        for n in steps:
            if kind == "ddim" and c.noise_scheduler_type == "DDIM":
                continue
            name = f"{c.noise_scheduler_type if kind == 'same' else 'DDIM'} {n} 회"
            xt, mt = timed(run_torch, kind, n)
            xo, mo = timed(run_ov, kind, n)
            diff = float((xt - xo)[:, start:end].abs().max())
            ok = "✓" if max(mo) <= budget else "✗"
            print(f"  {name:14s} torch CPU 평균 {np.mean(mt):7.0f} ms · OpenVINO {a.device} 평균 {np.mean(mo):7.0f} · 최대 {max(mo):7.0f} ms "
                  f"{ok}  · torch↔OV 차이 {diff:.2e}", flush=True)
    print("  (차이는 정규화된 동작 값 — 1e-3 아래면 같다고 봄, NPU · GPU 는 16 비트라 더 클 수 있음)")
    print("  (DDIM n 회 = 같은 모델을 적은 반복으로 — 빠르지만 정확도는 오프라인 평가로 확인 필요)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
