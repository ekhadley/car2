"""Turn the sentences of live/plug.py into sound files in live/voice/, on Tav. It downloads the speech model, 60 MB, the first time:

    python tools/make_voice.py
"""
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "live"))
import plug

MODEL = "en_US-lessac-medium"
STORE = Path.home() / ".cache/piper"
PIPER = ["uvx", "--from", "piper-tts", "python", "-m"]

if __name__ == "__main__":
    STORE.mkdir(parents=True, exist_ok=True)
    plug.VOICE.mkdir(exist_ok=True)
    if not (STORE / f"{MODEL}.onnx").exists():
        subprocess.run([*PIPER, "piper.download_voices", MODEL, "--data-dir", STORE], check=True)
    for name, sentence in plug.PHRASES.items():
        subprocess.run([*PIPER, "piper", "-m", MODEL, "--data-dir", STORE, "-f", plug.VOICE / f"{name.replace(' ', '_')}.wav", "--", sentence], check=True)
