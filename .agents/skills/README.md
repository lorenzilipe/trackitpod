# TrackIt Pod skills

Codex discovers these skills from `.agents/skills/` when a session starts in the repository. Claude Code finds the same files through the `.claude/skills` symlink, so add and edit skills here only. Invoke a skill by its folder name, such as `$brainstorming` in Codex or `/brainstorming` in Claude Code.

The Superpowers workflow skills and supporting files come from [obra/superpowers at 22f0b46](https://github.com/obra/superpowers/tree/22f0b463e7a5e579904dd6211a520321035526f7/skills). See [the upstream MIT license](LICENSE.superpowers).

`$interview-me`, `$asd-ste100`, and `$excalidraw-diagram` come from [Felipe's shared skill source](https://github.com/lorenzilipe/.claude-config/tree/main/skills). `asd-ste100` is [upstream work](https://github.com/danyuchn/asd-ste100-skill) under the MIT license in its folder.

`$esp32` comes from the [ESP32-AI-Agent-Skill](https://github.com/ezrover/ESP32-AI-Agent-Skill) plugin, with its `references/` and `scripts/` moved into the skill folder. It is under the MIT license in its folder.

These skills are converted from Anthropic's Claude Code plugins (Apache 2.0, see [LICENSE.claude-plugins](LICENSE.claude-plugins)):

- `$commit`, `$commit-push-pr`, and `$clean-gone` from `commit-commands`. They run only when you invoke them by name, because they write to git or delete branches. `agents/openai.yaml` sets this for Codex, and `disable-model-invocation` sets it for Claude Code.
- `$pr-code-review` from `code-review`. It is renamed so it does not clash with Claude Code's built-in `/code-review`.
- `$feature-dev` from `feature-dev`. Its three agent prompts are in `feature-dev/prompts/`.

The `context7` and `github` MCP servers for Codex are in [`.codex/config.toml`](../../.codex/config.toml). Codex loads them only after you trust the project. The GitHub server needs a personal access token in `GITHUB_PERSONAL_ACCESS_TOKEN`.

Rendering a preview with `$excalidraw-diagram` needs [uv](https://docs.astral.sh/uv/) and a one-time setup, described in its `SKILL.md`.
