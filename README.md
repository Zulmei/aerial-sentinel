# Aerial Sentinel: handover and future work

This branch holds only documentation for anyone who continues the project. The code is on the other branches.

| Document | What it covers |
|---|---|
| [HANDOVER.md](HANDOVER.md) | Start here: what works, rebuild, running it, costs, first week |
| [FUTURE_WORK.md](FUTURE_WORK.md) | Ranked enhancements with prerequisites, effort and risk |
| [ARCHITECTURE.md](ARCHITECTURE.md) | How the system fits together |
| [TRACKER.md](TRACKER.md) | Proposed person tracker (code on `aerial-sentinel-v2`) |
| [JUMP_GUARD.md](JUMP_GUARD.md) | Proposed loop-closure guard fix (code on `aerial-sentinel-v2`) |
| [EVAL.md](EVAL.md) | Single-camera depth evaluation (code on `aerial-sentinel-v2-mono`) |

| Branch | Contents |
|---|---|
| `main` | The project as it was on 24 November 2026 |
| `aerial-sentinel-v2` | main + person tracker + loop-closure guard fix, tested with 72 unit tests and simulated walks |
| `aerial-sentinel-v2-mono` | v2 + single-camera depth evaluation, tested end to end (108 tests) with the real depth model and cuVSLAM |
| `enhancement-proposals` | This documentation |
