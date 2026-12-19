# HackFlows S1 — 你说得队

Hardware hackathon project. Theme: open. **Project: TBD** — see [ideas backlog](docs/ideas/backlog.md).

**New here (human or AI agent)? Read [AGENTS.md](AGENTS.md) first.**

## Our hardware
RDK X5 · 松果 CAM (AX630C) · ASUS Ascent GX10 (GB10, 128 GB) · Panthera arm · Mini Pi biped → [inventory](docs/hardware/inventory.md)

## Dev setup (macOS)
```bash
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
brew install gh node uv python@3.12 arduino-cli
gh auth login
```
ESP32 toolchain: `arduino-cli core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json`
