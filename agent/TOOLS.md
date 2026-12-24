# Coding tools

All instruction folders are inside `agent/`.

```text
agent/
  AGENTS.md
  START.md
  API.md
  BUILD.md
  BOARD.md
  BACKEND.md
  FRONTEND.md
  PHONE.md
  RECORD.md
  FLASH.md
  NPU.md
  PRODUCT.md
  TOOLS.md
  cursor/rules/
  claude/skills/
  agents/
  github/
  kimi-code/
  codebuddy/rules/
  trae/rules/
  qwen/rules/
  qoder/rules/
  clinerules/
  continue/rules/
  kiro/steering/
  windsurf/rules/
  devin/rules/
```

A coding tool opens a file at the repository root. Those root files only point here:

| Tool | Root file it opens | Folder inside `agent/` |
| --- | --- | --- |
| Cursor, Grok Build | `AGENTS.md` | `agent/cursor/rules/` |
| OpenAI Codex, ChatGPT coding, ZCode, GLM, DeepSeek Harness, OpenCode | `AGENTS.md` | |
| Claude Code | `CLAUDE.md` | `agent/claude/skills/` |
| Gemini CLI, Antigravity | `GEMINI.md`, `AGENTS.md` | `agent/agents/` |
| GitHub Copilot, Zed | `AGENTS.md` | `agent/github/` |
| Kimi Code | `AGENTS.md` | `agent/kimi-code/` |
| Qwen Code | `AGENTS.md`, `QWEN.md` | `agent/qwen/rules/` |
| WorkBuddy, CodeBuddy | `CODEBUDDY.md` | `agent/codebuddy/rules/` |
| Trae | `AGENTS.md` when that import is on | `agent/trae/rules/` |
| Qoder | `AGENTS.md` | `agent/qoder/rules/` |
| Cline | `AGENTS.md` | `agent/clinerules/` |
| Continue | open `agent/AGENTS.md` | `agent/continue/rules/` |
| Kiro, Windsurf, Devin Desktop | `AGENTS.md` | `agent/kiro/`, `agent/windsurf/`, `agent/devin/` |
| Aider | `.aider.conf.yml` | `agent/aider.conf.yml` |

Start with `agent/START.md`. Then open the guide for the job.
