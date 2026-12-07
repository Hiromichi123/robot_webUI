#!/usr/bin/env python3
"""把一段文本合成为 48kHz / 单声道 / PCM16 wav，供 rl_briefing 播放节点使用。

两条后端：
  edge  : 微软 edge-tts 云端（音色自然，需要联网）
  local : sherpa-onnx + 本地中文 VITS 模型（离线，断网可用）

默认 --backend auto：先试 edge，失败（无网/被限流）自动回退到 local。
两者都输出统一规格：48kHz 单声道 PCM16，峰值归一化 0.9。

用法：
    voice_gen.py --text-file a.txt --out a.wav                # auto
    voice_gen.py --text-file a.txt --out a.wav --backend local
    voice_gen.py --text-file a.txt --out a.wav --voice zh-CN-YunjianNeural --rate -8%

失败时退出码非 0，原因写 stderr（web_server 会记为“生成失败”并保留日志）。
"""
from __future__ import annotations

import argparse
import asyncio
import os
import sys
import tempfile
import wave
from pathlib import Path

import numpy as np
import soundfile as sf

OUT_RATE = 48000
PEAK = 0.9
DEFAULT_MODEL_DIR = Path.home() / ".local/share/jxg-voice/models/vits-melo-tts-zh_en"


# ── 通用：重采样 / 归一化 / 写 wav ────────────────────────────────
def resample_linear(x: np.ndarray, src_rate: int, dst_rate: int) -> np.ndarray:
    if src_rate == dst_rate or len(x) == 0:
        return x
    n_out = max(1, int(round(len(x) * dst_rate / src_rate)))
    src_idx = np.linspace(0.0, len(x) - 1.0, n_out, dtype=np.float64)
    return np.interp(src_idx, np.arange(len(x), dtype=np.float64), x).astype(np.float32)


def write_wav(path: Path, x: np.ndarray) -> None:
    pcm = np.clip(x, -1.0, 1.0)
    pcm16 = np.round(pcm * 32767.0).astype("<i2")
    tmp = path.with_suffix(".tmp")
    with wave.open(str(tmp), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(OUT_RATE)
        w.writeframes(pcm16.tobytes())
    os.replace(tmp, path)


def normalize(x: np.ndarray) -> np.ndarray:
    peak = float(np.max(np.abs(x))) if len(x) else 0.0
    if peak > 1e-6:
        x = x * min(PEAK / peak, 6.0)
    return x


# ── edge-tts（云） ───────────────────────────────────────────────
# 云端合成偶发卡住不返回：单次最多等 10s，失败立即重试（最多 3 次），
# 全部失败才回退本地 TTS。否则 web_server 会一直等到 48s 后报「语音生成超时」，
# 喇叭全程没声音。
EDGE_TIMEOUT = 10.0
EDGE_RETRY = 3


def synth_edge(text: str, mp3: Path, voice: str, rate: str) -> tuple[np.ndarray, int]:
    import edge_tts

    async def run() -> None:
        await edge_tts.Communicate(text, voice, rate=rate).save(str(mp3))

    last = "未返回音频"
    for _ in range(EDGE_RETRY):
        try:
            mp3.unlink()
        except OSError:
            pass
        try:
            asyncio.run(asyncio.wait_for(run(), timeout=EDGE_TIMEOUT))
        except (asyncio.TimeoutError, TimeoutError):
            last = f"{EDGE_TIMEOUT:.0f}s 超时"
            continue
        except Exception as exc:  # noqa: BLE001 网络/服务端错误都重试
            last = str(exc) or exc.__class__.__name__
            continue
        if mp3.is_file() and mp3.stat().st_size > 0:
            break
        last = "未返回音频"
    else:
        raise RuntimeError(f"edge-tts 失败（{last}）")
    data, sr = sf.read(str(mp3), dtype="float32", always_2d=True)
    return data.mean(axis=1).astype(np.float32), int(sr)


# ── 本地 sherpa-onnx（离线 VITS） ────────────────────────────────
def local_model_dir() -> Path:
    env = os.environ.get("JXG_TTS_MODEL_DIR")
    return Path(env) if env else DEFAULT_MODEL_DIR


def synth_local(text: str, speed: float) -> tuple[np.ndarray, int]:
    import sherpa_onnx

    d = local_model_dir()
    model = d / "model.onnx"
    tokens = d / "tokens.txt"
    lexicon = d / "lexicon.txt"
    if not model.is_file() or not tokens.is_file():
        raise RuntimeError(f"本地 TTS 模型缺失: {d}")

    vits = sherpa_onnx.OfflineTtsVitsModelConfig(
        model=str(model),
        tokens=str(tokens),
        lexicon=str(lexicon) if lexicon.is_file() else "",
        dict_dir=str(d / "dict") if (d / "dict").is_dir() else "",
        data_dir=str(d / "espeak-ng-data") if (d / "espeak-ng-data").is_dir() else "",
    )
    # RK3588 8 核：4 线程时 3 秒语音约 7.6s（2 线程 11.2s）；模型加载约 13s
    model_cfg = sherpa_onnx.OfflineTtsModelConfig(vits=vits, num_threads=4)
    config = sherpa_onnx.OfflineTtsConfig()
    config.model = model_cfg
    if (d / "date.fst").is_file() or (d / "number.fst").is_file():
        config.rule_fsts = ",".join(
            str(d / f) for f in ("date.fst", "number.fst") if (d / f).is_file())
    config.max_num_sentences = 1

    tts = sherpa_onnx.OfflineTts(config)
    audio = tts.generate(text, sid=0, speed=speed)
    samples = np.asarray(audio.samples, dtype=np.float32)
    if samples.size == 0:
        raise RuntimeError("本地 TTS 未产生音频")
    return samples, int(audio.sample_rate)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--text-file", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--backend", choices=["auto", "edge", "local"], default="auto")
    ap.add_argument("--voice", default="zh-CN-YunjianNeural")
    # 交底类口播比日常慢一点更清楚（与 make_wavs.py 的默认一致）
    ap.add_argument("--rate", default="-8%")
    args = ap.parse_args()

    text = Path(args.text_file).read_text(encoding="utf-8").strip()
    if not text:
        print("文本为空", file=sys.stderr)
        return 2

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    samples = None
    sr = OUT_RATE
    errors = []

    if args.backend in ("auto", "edge"):
        try:
            with tempfile.TemporaryDirectory(prefix="voice_gen_") as tmpdir:
                samples, sr = synth_edge(text, Path(tmpdir) / "raw.mp3", args.voice, args.rate)
            print("[tts] edge-tts ok", file=sys.stderr)
        except Exception as exc:
            errors.append(f"edge-tts: {exc}")
            samples = None

    if samples is None and args.backend in ("auto", "local"):
        try:
            # 语速: -8% -> 0.92（sherpa speed 是倍率）
            try:
                pct = int(str(args.rate).replace("%", "").strip())
            except ValueError:
                pct = 0
            speed = max(0.5, min(1.5, 1.0 + pct / 100.0))
            samples, sr = synth_local(text, speed)
            print(f"[tts] local ok ({local_model_dir().name})", file=sys.stderr)
        except Exception as exc:
            errors.append(f"local: {exc}")
            samples = None

    if samples is None or len(samples) == 0:
        print("；".join(errors) or "没有可用的 TTS 后端", file=sys.stderr)
        return 3

    samples = normalize(resample_linear(samples, sr, OUT_RATE))
    write_wav(out, samples)
    print(f"ok {out.name} {len(samples) / OUT_RATE:.1f}s sr={OUT_RATE}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
