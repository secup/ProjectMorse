# ProjectMorse Decoder Master Plan

Last updated: February 15, 2026

## Goal
Build a top-tier real-time CW decoder that maximizes usable copy in noisy HF conditions while exposing calibrated confidence.

## Success Criteria (hard gates)
- `CER` (character error rate) on clean synthetic corpus: <= `1.0%`
- Callsign token F1 on labeled contest corpus: >= `0.90`
- False-track rate in noise-only captures: <= `0.15 tracks/sec`
- Mean decode latency (key-up to rendered char): <= `250 ms`
- Confidence calibration: for outputs reported at `>= 0.8`, observed accuracy >= `80%`

## Current Baseline
- Multi-track FFT detector + tracker + beam-style timing decoder.
- Replay harness exists: `tools/score_replays.sh` + `bench/replay_corpus.tsv`.
- Known gap: weak-signal accuracy is still limited; many outputs are near-miss text.

## Phased Implementation Plan

### Phase 0 - Instrumentation and Tracking (in progress)
- [x] Add persistent roadmap/tracking file (this document).
- [x] Add per-track decode confidence field and propagate to UI/logs.
- [x] Show confidence in active track lines and header aggregate.
- [ ] Add strict golden scorer (`pass/fail`) with deterministic corpus + expected text sidecar.
- [ ] Add noise-only false-positive benchmark target and CI-friendly script output.

### Phase 1 - Decoder Engine Split (in progress)
- [x] Split current decoder into pluggable backends:
  - `legacy_beam_v1`
  - `bayes_seq_v1` (scaffold currently aliases legacy behavior)
- [x] Add runtime switch (CLI + settings persistence).
- [x] Keep output schema stable across backends (`text`, `wpm`, `confidence`).

### Phase 2 - Bayesian Sequence Decoder (planned)
- [ ] Implement duration-aware state model (HSMM/HMM):
  - key-up/key-down latent states
  - adaptive duration priors for dit/dah/gaps
  - posterior decode with beam/Viterbi
- [ ] Integrate per-track frequency/timing drift compensation into observation model.
- [ ] Emit posterior confidence for each committed character.

### Phase 3 - Language Prior and Domain Heuristics (planned)
- [ ] Add soft language prior layer:
  - CQ/DE/599/5NN/TU/73 patterns
  - callsign grammar scoring
- [ ] Keep priors weighted (never hard overwrite raw decode).
- [ ] Expose likely-call/likely-exchange with confidence.

### Phase 4 - Calibration and Robustness (planned)
- [ ] Confidence calibration (isotonic or temperature scaling) using labeled replay corpus.
- [ ] Corpus expansion:
  - clean synthetic
  - WebSDR recordings
  - on-air noisy captures
  - overlap/pileup cases
- [ ] Regression dashboard from replay scripts.

## Immediate Work Queue
1. Add strict golden harness and make it the release gate for synthetic regression.
2. [x] Introduce backend routing and keep existing logic as `legacy_beam_v1` (bayes scaffold wired).
3. Start `bayes_seq_v1` with minimal key-up/key-down posterior model before full symbol model.

## Logging/Trace Requirements
- Keep structured decoder logs:
  - track id, freq, snr, wpm, confidence, text tail
- For Bayesian backend, add optional debug traces:
  - top posterior states
  - chosen transition
  - confidence decomposition

## Notes
- "Perfect decode" is physically impossible at very low SNR; target is best possible decode with honest confidence.
- Any algorithm upgrade must beat baseline on corpus metrics before becoming default.
