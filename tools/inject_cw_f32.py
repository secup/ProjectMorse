#!/usr/bin/env python3
import argparse
import math
import os
from array import array


MORSE = {
    "A": ".-",
    "B": "-...",
    "C": "-.-.",
    "D": "-..",
    "E": ".",
    "F": "..-.",
    "G": "--.",
    "H": "....",
    "I": "..",
    "J": ".---",
    "K": "-.-",
    "L": ".-..",
    "M": "--",
    "N": "-.",
    "O": "---",
    "P": ".--.",
    "Q": "--.-",
    "R": ".-.",
    "S": "...",
    "T": "-",
    "U": "..-",
    "V": "...-",
    "W": ".--",
    "X": "-..-",
    "Y": "-.--",
    "Z": "--..",
    "0": "-----",
    "1": ".----",
    "2": "..---",
    "3": "...--",
    "4": "....-",
    "5": ".....",
    "6": "-....",
    "7": "--...",
    "8": "---..",
    "9": "----.",
    "/": "-..-.",
    "?": "..--..",
    "=": "-...-",
}


def text_to_key_segments(text: str):
    cleaned = " ".join(text.upper().split())
    if not cleaned:
        return []

    seg = []
    words = cleaned.split(" ")
    for wi, word in enumerate(words):
        for ci, ch in enumerate(word):
            code = MORSE.get(ch)
            if not code:
                continue

            for si, sym in enumerate(code):
                seg.append((True, 1 if sym == "." else 3))
                if si != len(code) - 1:
                    seg.append((False, 1))

            if ci != len(word) - 1:
                seg.append((False, 3))

        if wi != len(words) - 1:
            seg.append((False, 7))

    return seg


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def main():
    p = argparse.ArgumentParser(description="Inject synthetic CW into raw float32 mono .f32 audio.")
    p.add_argument("--input", required=True, help="Input .f32 file (mono float32)")
    p.add_argument("--output", required=True, help="Output merged .f32 file")
    p.add_argument("--text", required=True, help="CW text to inject (A-Z, 0-9, / ? =, spaces)")
    p.add_argument("--start-sec", type=float, default=5.0, help="Injection start in seconds")
    p.add_argument("--freq", type=float, default=750.0, help="CW tone frequency in Hz")
    p.add_argument("--wpm", type=float, default=20.0, help="CW speed in WPM")
    p.add_argument("--level-db", type=float, default=-18.0, help="Injected tone level in dBFS")
    p.add_argument("--sample-rate", type=int, default=48000, help="Sample rate (default 48000)")
    p.add_argument("--ramp-ms", type=float, default=4.0, help="Keying envelope ramp in ms")
    args = p.parse_args()

    if args.sample_rate <= 0:
        raise SystemExit("sample-rate must be > 0")
    if args.wpm <= 0:
        raise SystemExit("wpm must be > 0")

    input_size = os.path.getsize(args.input)
    if input_size % 4 != 0:
        raise SystemExit("input size is not multiple of 4 bytes; expected raw float32")

    total_samples = input_size // 4
    data = array("f")
    with open(args.input, "rb") as f:
        data.fromfile(f, total_samples)

    dot_sec = 1.2 / args.wpm
    dot_samples = max(1, int(round(dot_sec * args.sample_rate)))
    start_sample = max(0, int(round(args.start_sec * args.sample_rate)))
    level = 10.0 ** (args.level_db / 20.0)
    ramp_samples = max(1, int(round(args.ramp_ms * 0.001 * args.sample_rate)))

    seg = text_to_key_segments(args.text)
    if not seg:
        raise SystemExit("nothing to inject: text contains no mappable Morse symbols")

    omega = 2.0 * math.pi * (args.freq / args.sample_rate)
    env = 0.0
    phase = 0.0
    idx = start_sample

    for is_on, units in seg:
        target = 1.0 if is_on else 0.0
        seg_samples = units * dot_samples
        for _ in range(seg_samples):
            if idx >= len(data):
                break

            if env < target:
                env = min(target, env + (1.0 / ramp_samples))
            elif env > target:
                env = max(target, env - (1.0 / ramp_samples))

            tone = math.sin(phase) * env * level
            phase += omega
            if phase > math.pi:
                phase -= 2.0 * math.pi

            mixed = data[idx] + tone
            data[idx] = clamp(mixed, -1.0, 1.0)
            idx += 1

        if idx >= len(data):
            break

    with open(args.output, "wb") as f:
        data.tofile(f)

    injected_samples = max(0, min(len(data), idx) - start_sample)
    print(f"input={args.input}")
    print(f"output={args.output}")
    print(f"text='{args.text}'")
    print(f"start_sample={start_sample} injected_samples={injected_samples}")
    print(
        f"freq={args.freq:.1f}Hz wpm={args.wpm:.1f} level={args.level_db:.1f}dBFS "
        f"dot_samples={dot_samples} ramp_samples={ramp_samples}"
    )


if __name__ == "__main__":
    main()
