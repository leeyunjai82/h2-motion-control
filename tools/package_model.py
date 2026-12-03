#!/usr/bin/env python3
"""
package_model.py — lerobot 학습 결과 (pretrained_model 폴더) → 로봇에 올릴 model zip. 표준 라이브러리만 (어느 PC · OS 든).

  학습 웹 없이 다른 PC 에서 lerobot-train 으로 학습했을 때 씀 (학습 웹은 이 일을 스스로 함).
  zip = <이름>/config.json · model.safetensors · policy_*processor*.json/safetensors · train_config.json · h2_model.json
        → 로봇 PC 홈 → 추론 → [⬆ 모델 zip 올리기]

  python package_model.py <out_dir 또는 pretrained_model 폴더> <데이터셋 폴더 (meta/info.json 있는 곳)> --name <모델 이름>

  · out_dir 를 주면 그 안 checkpoints/ 중 끝까지 저장된 마지막 step 을 씀
  · h2_model.json 은 데이터셋 meta/h2.json (작업 · 카메라 맞춤 방식 · 관절 이름 · fps) 으로 만듦 — 로봇이 관절 순서 · 영상 맞춤을 확인하는 데 씀
"""
import argparse
import json
import os
import re
import sys
import time
import zipfile

FILE_RE = re.compile(r"^[A-Za-z0-9_.\-]+\.(json|safetensors)$")      # 로봇 모델 저장소가 받는 파일 (pitron/learning/model_store.py)
NAME_RE = re.compile(r"^(?!\.+$)[A-Za-z0-9_.\-]{1,80}$")


def read_json(p):
    try:
        with open(p, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def safetensors_ok(path):
    """가중치 파일이 끝까지 써졌는지 (헤더의 마지막 offset = 파일 크기)."""
    try:
        size = os.path.getsize(path)
        with open(path, "rb") as f:
            n = int.from_bytes(f.read(8), "little")
            if n <= 0 or n > size:
                return False
            h = json.loads(f.read(n))
        end = max((v["data_offsets"][1] for k, v in h.items() if k != "__metadata__"), default=0)
        return size == 8 + n + end
    except (OSError, ValueError, KeyError, TypeError):
        return False


def model_ok(p):
    return bool(read_json(os.path.join(p, "config.json"))) and safetensors_ok(os.path.join(p, "model.safetensors"))


def find_model(src):
    """→ (pretrained_model 폴더, step 또는 None)."""
    if model_ok(src):
        m = re.search(r"checkpoints[\\/](\d+)[\\/]pretrained_model[\\/]?$", os.path.abspath(src))
        return src, (int(m.group(1)) if m else None)
    ck = os.path.join(src, "checkpoints")
    steps = sorted((int(n), n) for n in os.listdir(ck) if n.isdigit()) if os.path.isdir(ck) else []
    for st, n in reversed(steps):
        p = os.path.join(ck, n, "pretrained_model")
        if model_ok(p):
            return p, st
    return None, None


def main():
    ap = argparse.ArgumentParser(description="lerobot pretrained_model → 로봇용 model zip (h2_model.json 포함)")
    ap.add_argument("model", help="lerobot-train 의 --output_dir 또는 .../checkpoints/<step>/pretrained_model")
    ap.add_argument("dataset", help="학습에 쓴 LeRobot v3 데이터셋 폴더 (meta/info.json · meta/h2.json 있는 곳)")
    ap.add_argument("--name", required=True, help="모델 이름 (영문 · 숫자 · _ . -) — 로봇 data/policies/<이름>")
    ap.add_argument("--out", default=".", help="zip 을 놓을 폴더 (기본: 지금 폴더)")
    a = ap.parse_args()

    if not NAME_RE.match(a.name):
        return f"❌ 모델 이름은 영문 · 숫자 · _ . - 만: {a.name}"
    src, step = find_model(a.model)
    if src is None:
        return f"❌ 끝까지 저장된 모델 없음 (config.json · model.safetensors): {a.model}"
    info = read_json(os.path.join(a.dataset, "meta", "info.json"))
    if not info:
        return f"❌ LeRobot 데이터셋 아님 (meta/info.json 없음): {a.dataset}"
    if info.get("codebase_version") != "v3.0":
        return f"❌ 데이터셋 {info.get('codebase_version')} — v3.0 만 (lerobot 0.4.x)"
    h2 = read_json(os.path.join(a.dataset, "meta", "h2.json")) or {}
    if not h2.get("state_names"):
        print("⚠ meta/h2.json 없음 — 이 로봇에서 수집한 데이터셋이 아니면 로봇이 관절 순서를 확인하지 못함 (추론 화면에 경고)", flush=True)
    cfg = read_json(os.path.join(src, "config.json")) or {}
    if not cfg.get("type"):
        return "❌ config.json 에 정책 type 없음"
    files = sorted(fn for fn in os.listdir(src) if FILE_RE.match(fn) and fn != "h2_model.json")
    ds_name = os.path.basename(os.path.normpath(a.dataset))
    meta = {"format": "h2-lerobot-model-v1", "name": a.name, "policy": cfg.get("type"), "step": step,
            "dataset": ds_name, "dataset_episodes": info.get("total_episodes"),
            "task": h2.get("task"), "fit": h2.get("fit"), "cameras": h2.get("cameras"), "state_names": h2.get("state_names"),
            "fps": h2.get("fps") or info.get("fps"), "trained": time.strftime("%Y-%m-%dT%H:%M:%S"), "packaged_by": "tools/package_model.py"}
    os.makedirs(a.out, exist_ok=True)
    zp = os.path.join(a.out, f"{a.name}.zip")
    with zipfile.ZipFile(zp + ".tmp", "w", zipfile.ZIP_STORED) as z:
        for fn in files:
            z.write(os.path.join(src, fn), f"{a.name}/{fn}")
        z.writestr(f"{a.name}/h2_model.json", json.dumps(meta, ensure_ascii=False, indent=1))
    os.replace(zp + ".tmp", zp)
    mb = os.path.getsize(zp) / 1e6
    print(f"✓ {zp}  ({mb:.0f} MB · {cfg.get('type')} · step {step if step is not None else '?'} · 데이터셋 {ds_name})")
    print("  → 로봇 PC 홈 → 추론 → [⬆ 모델 zip 올리기] → 실기 전 점검 (안전 점검 · 오프라인 평가)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
