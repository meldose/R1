#!/usr/bin/env python3
"""Test local audio devices; R1 audio compatibility is unverified."""
import argparse
import math
import sys
import wave
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=('list', 'record', 'play', 'tone'))
    p.add_argument('--device', help='sounddevice device index or name')
    p.add_argument('--file', type=Path, help='WAV path for record or play')
    p.add_argument('--seconds', type=float, default=3)
    p.add_argument('--rate', type=int, default=16000)
    a = p.parse_args()
    if not math.isfinite(a.seconds) or not 0 < a.seconds <= 60 or a.rate <= 0:
        p.error('seconds must be between 0 and 60, and rate must be positive')
    if a.action in ('record', 'play') and not a.file:
        p.error('--file is required for record and play')
    try:
        import sounddevice as sd
        import numpy as np
        device = int(a.device) if a.device and a.device.isdecimal() else a.device
        if a.action == 'list':
            print(sd.query_devices())
        elif a.action == 'record':
            with a.file.open('xb') as raw:
                data = sd.rec(int(a.seconds * a.rate), samplerate=a.rate, channels=1, dtype='int16', device=device)
                sd.wait()
                with wave.open(raw, 'wb') as out:
                    out.setnchannels(1)
                    out.setsampwidth(2)
                    out.setframerate(a.rate)
                    out.writeframes(data.tobytes())
            print('Recording saved:', a.file)
        elif a.action == 'play':
            with wave.open(str(a.file), 'rb') as src:
                if src.getsampwidth() != 2 or src.getcomptype() != 'NONE':
                    raise ValueError('only uncompressed 16-bit PCM WAV files are supported')
                rate, channels = src.getframerate(), src.getnchannels()
                data = np.frombuffer(src.readframes(src.getnframes()), dtype='<i2').reshape(-1, channels)
            sd.play(data, samplerate=rate, device=device)
            sd.wait()
        else:
            t = np.arange(int(a.seconds * a.rate)) / a.rate
            sd.play((0.1 * np.sin(2 * np.pi * 440 * t)).astype('float32'), samplerate=a.rate, device=device)
            sd.wait()
        return 0
    except (ImportError, OSError, ValueError, RuntimeError) as e:
        print(f'Audio test failed: {e}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
