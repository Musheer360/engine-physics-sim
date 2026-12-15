"""Check the latest *host* recording, including engine switches."""
from pathlib import Path
import sys
import wave
import numpy as np

root = Path(sys.argv[1]) if len(sys.argv)>1 else Path("tests/tmp_live")
path = max(root.glob("engine_sim_capture_*.wav"),key=lambda p:p.stat().st_mtime_ns)
with wave.open(str(path),"rb") as w:
    n, hz = w.getnframes(), w.getframerate()
    if w.getnchannels()!=2 or w.getsampwidth()!=2 or path.stat().st_size!=44+4*n:
        raise ValueError("incorrect stereo PCM header or incomplete data")
    pcm=np.frombuffer(w.readframes(n),dtype="<i2").reshape(n,2)/32768.
peak=np.abs(pcm).max()
step=np.abs(np.diff(pcm,axis=0))
clicks=int((step>0.15).sum())
print(f"device WAV {hz} Hz stereo, {n} frames, peak {peak:.6f}, max step {step.max():.6f}, clicks {clicks}")
if not (3<n/hz<5 and 0.01<peak<0.999 and clicks==0):
    sys.exit("live recording outside limits")
