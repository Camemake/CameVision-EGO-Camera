# Coding tools

The instructions live in `agent/`. Each tool loads them from the file that tool already opens. `AGENTS.md` at the repository root is the shared start file. It tells the tool to follow `agent/START.md`.

| Tool | File it loads in this repository |
| --- | --- |
| Cursor, Grok Build | `AGENTS.md`, `.cursor/rules/camevision.mdc` |
| OpenAI Codex, ChatGPT coding | `AGENTS.md` |
| Claude Code | `CLAUDE.md`, which imports `AGENTS.md` |
| Google Gemini CLI, Antigravity | `GEMINI.md`, `AGENTS.md`, `.agents/AGENTS.md` |
| GitHub Copilot | `AGENTS.md`, `.github/copilot-instructions.md` |
| Kimi Code | `AGENTS.md`, `.kimi-code/AGENTS.md` |
| ZCode, GLM | `AGENTS.md` |
| DeepSeek Harness | `AGENTS.md` |
| Qwen Code | `AGENTS.md`, `QWEN.md` |
| WorkBuddy, CodeBuddy | `CODEBUDDY.md`, `.codebuddy/rules/camevision.md`, and `AGENTS.md` when `CODEBUDDY.md` is absent |
| Trae | `.trae/rules/camevision.md`. Trae also reads `AGENTS.md` when that import is turned on in settings. |
| Qoder | `AGENTS.md`, `.qoder/rules/camevision.md` |
| Cline | `AGENTS.md`, `.clinerules/camevision.md` |
| Continue | `.continue/rules/camevision.md` |
| OpenCode, Amp, Factory, Kilo, Goose, Warp, Amazon Q, Kiro, Augment, Mistral Vibe | `AGENTS.md` |
| Kiro | `AGENTS.md`, `.kiro/steering/camevision.md` |
| Windsurf, Devin Desktop | `AGENTS.md`, `.windsurf/rules/camevision.md`, `.devin/rules/camevision.md` |
| JetBrains Junie | `AGENTS.md` |
| Aider | `.aider.conf.yml` reads `AGENTS.md` and `agent/START.md` |
| Zed | `.github/copilot-instructions.md` |

Open the repository root so the tool can see these files. Then ask for the job: control the camera, compile a library, write a backend, write a frontend, or write a phone app.
