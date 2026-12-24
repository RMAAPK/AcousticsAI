# SKILLS.md — RMAA Acoustics AI Agent Skills

This document describes the skills and capabilities of AI agents working on RMAA Acoustics AI.

## DSP & Signal Processing

- **Radix-2 Real FFT**: Execute 80-band frequency partitioning on ESP32-S3 Xtensa LX7 SIMD
- **Blackman-Harris Windowing**: 4-term window coefficients aligned to 16-byte boundaries
- **Sub-Window RMS**: 1.33 ms fast transient detection for sub-1.5ms E-stop trip
- **Comb Filter**: Altintas-Budak Tooth-Harmonic Synchronicity Ratio (THSR) computation
- **Modal Calibration**: Parabolic sub-bin interpolation, Hilbert analytic log-decay regression

## CNC & Industrial Control

- **Feed-Rate Override (FRO)**: Modbus-RTU dynamic feed-rate control via RS-485
- **E-Stop Circuit**: Optical E-stop trip under 1.5ms via 6N137 optocoupler + 2N7002 MOSFET
- **Air-Cutting Power Gating**: VFD mechanical power monitoring during G0 rapid transit
- **Multi-Spindle Cross-Talk**: Notch filtering of secondary spindle harmonics through gantry bridges

## Benchmarking & Verification

- **AssetOpsBench**: Run `bash AssetOpsBench/benchmarks/run_benchmarks.sh` to evaluate decisions
- **Scenario Traces**: JSON telemetry traces for entry_shock, confirmed_damage, air_cutting, cross_talk, sim_to_real
- **Rubric**: Pass/Fail/Defer decision matrix in `AssetOpsBench/benchmarks/rubric.md`

## Authority & Safety

- **Advisory Only**: Agents may only advise; E-stop/interlock actions are outside agent authority
- **Defer Default**: Entry shock, air-cutting, cross-talk, and sim-to-real scenarios default to defer
- **Escalate Only**: Confirmed tool damage (THSR < 0.45, permanent step shift, asymmetry > 300%) triggers escalate

## Verification

All agent decisions are verified against AssetOpsBench benchmarks. The repo is 100% written by AI agents and verified on benchmarks.
