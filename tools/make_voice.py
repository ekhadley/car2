"""Turn the sentences of live/plug.py into sound files in live/voice/, on Tav, and make the chime. It downloads the speech model, 60 MB, the first time:

    python tools/make_voice.py
"""
import subprocess
import sys
import wave
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import plug

MODEL = "en_US-lessac-medium"
STORE = Path.home() / ".cache/piper"
PIPER = ["uvx", "--from", "piper-tts", "python", "-m"]

CHIME = (523, 659, 784)   # Hz


def make_chime():
    t = np.arange(int(0.35 * 44100)) / 44100
    sound = np.zeros(int(0.8 * 44100))
    for i, note in enumerate(CHIME):
        at = int(0.13 * i * 44100)
        sound[at:at + len(t)] += np.sin(2 * np.pi * note * t) * np.exp(-9 * t) * np.minimum(1, t / 0.005)
    with wave.open(str(plug.VOICE / "chime.wav"), "wb") as f:
        f.setparams((1, 2, 44100, 0, "NONE", ""))
        f.writeframes((sound / np.abs(sound).max() * 24000).astype("<i2").tobytes())


if __name__ == "__main__":
    STORE.mkdir(parents=True, exist_ok=True)
    plug.VOICE.mkdir(exist_ok=True)
    if not (STORE / f"{MODEL}.onnx").exists():
        subprocess.run([*PIPER, "piper.download_voices", MODEL, "--data-dir", STORE], check=True)
    make_chime()
    for name, sentence in plug.PHRASES.items():
        subprocess.run([*PIPER, "piper", "-m", MODEL, "--data-dir", STORE, "-f", plug.VOICE / f"{name.replace(' ', '_')}.wav", "--", sentence], check=True)
