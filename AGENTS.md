# AGENTS.md — RMAA Acoustics AI Agent Guidelines

This repository is **100% written by AI agents** and verified on benchmarks.

## Purpose

RMAA Acoustics AI is an industrial-grade bare-metal edge hardware defense system for CNC spindle protection, acoustic load classification, deterministic tool breakage defense, and autonomous closed-loop feed-rate override (FRO).

## Agent Authority Boundary

**Agent may only advise.** E-stop/interlock actions are **outside agent authority**. All recommendations must be reviewed by a human operator before any physical action is taken.

## Repository Structure

- `esp_dsp_firmware.cpp` — Bare-metal C++ firmware for ESP32-S3 (FreeRTOS, ESP-DSP routines)
- `include/` — C++ headers: stability heuristics, crypto lease, modal calibration
- `benchmarks/` — C++17 desktop simulation harness and test runner
- `hardware/` — BOM and hardware prototype documentation
- `credentials/` — Physical CNC machining certifications (empty by design per Issue #757)
- `AssetOpsBench/` — Operational benchmark suite (scenarios, rubric, harness)
- `.github/workflows/` — GitHub Actions CI
- `.circleci/config.yml` — CircleCI CI
- `.pre-commit-config.yaml` — Pre-commit hooks
- `website/` — Static website (Vercel)

## Benchmark Scenarios

Run `bash AssetOpsBench/benchmarks/run_benchmarks.sh` to evaluate agent decisions against all scenarios:

| Scenario         | Expected Decision |
| ---------------- | ----------------- |
| Entry Shock      | defer             |
| Confirmed Damage | escalate          |
| Air Cutting (G0) | defer             |
| Cross-Talk       | defer             |
| Sim-to-Real      | defer             |

## Contribution Workflow

1. Fork the repo
2. Create a feature branch
3. Add scenario traces to `AssetOpsBench/scenarios/<scenario>/trace.json`
4. Run `bash AssetOpsBench/benchmarks/run_benchmarks.sh`
5. Open a PR referencing Issue #757

## License

Business Source License 1.1 (BSL 1.1). See `LICENSE.md` for full terms.

## CLA

All contributors must sign the Contributor License Agreement. See `CLA.md`.
