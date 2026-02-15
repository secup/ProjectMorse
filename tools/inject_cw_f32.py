#!/usr/bin/env python3
import argparse
import math
import os
import random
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
    p.add_argument("--input", help="Input .f32 file (mono float32). Optional if --duration-sec is provided.")
    p.add_argument("--output", required=True, help="Output merged .f32 file")
    p.add_argument("--duration-sec", type=float, default=0.0,
                   help="Generate silence buffer with this duration when --input is omitted")
    p.add_argument("--preamble", default="",
                   help="Optional CW preamble text injected before --text (separated by one word gap)")
    p.add_argument("--text", required=True, help="CW text to inject (A-Z, 0-9, / ? =, spaces)")
    p.add_argument("--start-sec", type=float, default=5.0, help="Injection start in seconds")
    p.add_argument("--freq", type=float, default=750.0, help="CW tone frequency in Hz")
    p.add_argument("--wpm", type=float, default=20.0, help="CW speed in WPM")
    p.add_argument("--level-db", type=float, default=-18.0, help="Injected tone level in dBFS")
    p.add_argument("--sample-rate", type=int, default=48000, help="Sample rate (default 48000)")
    p.add_argument("--ramp-ms", type=float, default=4.0, help="Keying envelope ramp in ms")
    p.add_argument("--ramp-auto", action="store_true",
                   help="Auto-adjust ramp from WPM (MRP40-style speed-aware shaping)")
    p.add_argument("--ramp-shape", choices=("linear", "cosine"), default="cosine",
                   help="Envelope transition shape (default: cosine)")
    p.add_argument("--noise-db", type=float,
                   help="Add white Gaussian background noise at this RMS dBFS level")
    p.add_argument("--seed", type=int, default=1337, help="Random seed used for --noise-db")
    args = p.parse_args()

    if args.sample_rate <= 0:
        raise SystemExit("sample-rate must be > 0")
    if args.wpm <= 0:
        raise SystemExit("wpm must be > 0")
    if args.input is None and args.duration_sec <= 0.0:
        raise SystemExit("either --input or --duration-sec (>0) must be provided")

    if args.input:
        input_size = os.path.getsize(args.input)
        if input_size % 4 != 0:
            raise SystemExit("input size is not multiple of 4 bytes; expected raw float32")

        total_samples = input_size // 4
        data = array("f")
        with open(args.input, "rb") as f:
            data.fromfile(f, total_samples)
    else:
        total_samples = int(round(args.duration_sec * args.sample_rate))
        if total_samples <= 0:
            raise SystemExit("duration-sec must produce at least 1 sample")
        data = array("f", [0.0] * total_samples)

    dot_sec = 1.2 / args.wpm
    dot_samples = max(1, int(round(dot_sec * args.sample_rate)))
    start_sample = max(0, int(round(args.start_sec * args.sample_rate)))
    level = 10.0 ** (args.level_db / 20.0)
    ramp_ms = args.ramp_ms
    if args.ramp_auto:
        # Speed-aware shaping: longer rise/fall for QRS, shorter for fast CW.
        # Keep within sane limits so dots/dits remain distinguishable while
        # reducing key-click sidebands in the waterfall.
        ramp_ms = clamp((dot_sec * 1000.0) * 0.34, 6.0, 36.0)
    ramp_samples = max(1, int(round(ramp_ms * 0.001 * args.sample_rate)))

    full_text = args.text
    if args.preamble.strip():
        full_text = f"{args.preamble.strip()} {args.text}"

    seg = text_to_key_segments(full_text)
    if not seg:
        raise SystemExit("nothing to inject: text contains no mappable Morse symbols")

    if args.noise_db is not None:
        rng = random.Random(args.seed)
        noise_std = 10.0 ** (args.noise_db / 20.0)
        for i in range(len(data)):
            data[i] = clamp(data[i] + rng.gauss(0.0, noise_std), -1.0, 1.0)

    omega = 2.0 * math.pi * (args.freq / args.sample_rate)
    env = 0.0
    phase = 0.0
    transition_start_env = 0.0
    transition_target_env = 0.0
    transition_pos = 0
    transition_len = max(1, ramp_samples)
    in_transition = False
    idx = start_sample

    for is_on, units in seg:
        target = 1.0 if is_on else 0.0
        seg_samples = units * dot_samples
        if abs(target - env) < 1e-6 or ramp_samples <= 0:
            env = target
            in_transition = False
        else:
            transition_start_env = env
            transition_target_env = target
            transition_pos = 0
            in_transition = True

        for _ in range(seg_samples):
            if idx >= len(data):
                break

            if in_transition:
                t = float(transition_pos + 1) / float(transition_len)
                t = clamp(t, 0.0, 1.0)
                if args.ramp_shape == "cosine":
                    s = 0.5 - 0.5 * math.cos(math.pi * t)
                else:
                    s = t
                env = transition_start_env + ((transition_target_env - transition_start_env) * s)
                transition_pos += 1
                if transition_pos >= transition_len:
                    in_transition = False
                    env = transition_target_env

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
    print(f"input={args.input if args.input else '(generated silence)'}")
    print(f"output={args.output}")
    print(f"text='{args.text}'")
    if args.preamble.strip():
        print(f"preamble='{args.preamble.strip()}'")
    print(f"start_sample={start_sample} injected_samples={injected_samples}")
    print(
        f"freq={args.freq:.1f}Hz wpm={args.wpm:.1f} level={args.level_db:.1f}dBFS "
        f"dot_samples={dot_samples} ramp_ms={ramp_ms:.2f} ramp_samples={ramp_samples} ramp_shape={args.ramp_shape}"
    )
    if args.noise_db is not None:
        print(f"noise_db={args.noise_db:.1f} seed={args.seed}")


if __name__ == "__main__":
    main()
