# Repository Guidelines

## Work Tracking in Jira

Track all planned and in-progress work in the [`TRACKIT` Jira project](https://trackitpod.atlassian.net/jira/software/projects/TRACKIT/boards/2) on `trackitpod.atlassian.net`. Jira is the only work tracker for this repository. Do not keep a `STATE.md`, `PLAN.md`, or other checklist file. This overrides any personal `STATE.md` or `PLAN.md` rules.

### Requirement

- Agents need the Atlassian MCP connector (`https://mcp.atlassian.com/v2/mcp`), signed in with access to the `TRACKIT` project. In Claude Code, it comes from the Atlassian plugin. In Codex, `.codex/config.toml` registers it; sign in once with `codex mcp login atlassian`.
- If the connector is not connected, ask the user to connect it. Do not track work in local files instead.
- The connector can read and edit tickets, but it cannot change project or board settings, such as work types, statuses, columns, or features. Ask the user to make those changes in Jira's project settings, then read the settings back to confirm them.

### Board

The board has these columns, in order. The project has no separate backlog list. Priority sets the order of work in To Do.

| Column | Meaning |
| ------ | ------- |
| To Do | Accepted work that has not started. Its description is complete enough to start. |
| In Progress | Someone is working on it now. It has an assignee. |
| Blocked/Waiting | Work cannot continue. A comment says what it waits for. |
| Done | The result is recorded: merged code, a committed spec, or an experiment record. |

### Issue types

- **Epic:** one pilot or one large outcome, for example "Pilot 1: Pan tracking". Link the pilot spec or subsystem spec in its description.
- **Task:** one deliverable that one person can finish in about a week or less, such as a subsystem spec, a firmware change, a tool, or a test day. Put each task under an epic.
- **Bug:** a defect in existing behaviour. Include how to reproduce it and the expected and actual results.
- **Subtask:** a part of a task that someone tracks on its own, for example a hardware check that waits on parts. Do not copy implementation plan steps into subtasks. The plan holds its steps.
- The project does not use the **Story** type. Most current work is specs, firmware, tools, and tests, and a second type for the same kind of work leads to inconsistent labels. When product-facing work starts, such as the app or the setup flow, suggest adding Story with this rule: a Story is something a surfer can see or do.

### Descriptions

Write each description so a developer can start without asking questions. Use these sections:

- **Goal:** what the ticket delivers and why, in one to three sentences.
- **Context:** the background a reader needs. Keep it short.
- **Links:** the spec, plan, experiment record, pull request, or related tickets.
- **Acceptance criteria:** checkable conditions that mean the ticket is done. For pilot work, refer to the pilot spec's criteria by number.

Put extra context, decisions made during the work, and status notes in comments on the ticket, not in repository files.

### Priority

| Priority | Use it when |
| -------- | ----------- |
| Highest | It blocks the current pilot now. |
| High | The current pilot needs it. |
| Medium | Default. Useful, but the current pilot does not depend on it. |
| Low | Nice to have, or work for a later pilot. |
| Lowest | An idea with no planned pilot. |

### Assignee

- Assign a ticket when someone starts it. Every ticket in **In Progress** has an assignee.
- An agent that works on a ticket assigns it to the user it works for, and adds a comment that names the agent.

### Rules for agents

- **Always confirm with the user before creating tickets.** First show each proposed ticket: type, summary, parent epic, priority, assignee, and description. Create only what the user approves.
- Ask before deleting tickets, or before changing the priority, assignee, or scope of a ticket the user did not ask you to change.
- On a ticket you work on, you can move its status and add comments without asking. Move it to **In Progress** when you start, and to **Blocked/Waiting** with a comment when you cannot continue. Move it to **Done** with a comment that links the result.
- At the start of a session, check the board for tickets that are **In Progress** or **To Do** before starting new work.
- Put the ticket key in branch names, for example `feat/TRACKIT-12-pan-motion`, and add a `Refs: TRACKIT-12` line to the commit message body.

## Documentation and Workflow

- [The product spec](docs/product.md) describes the surfer's experience. Each pilot spec in `docs/pilots/`, starting with [Pilot 1](docs/pilots/01-pan-tracking.md), defines one demo, its scope, and its acceptance criteria.
- When the user proposes work that delivers a new demonstrable capability beyond the current pilot's scope, or when the next step needs its own demo and acceptance criteria, suggest a new pilot. Name its file `NN-<name>.md` with the next two-digit number. Name it after the capability or technology it proves, not the end goal it serves. For example, `01-pan-tracking` proves pan tracking; it is not called `first-surf-clips`, because real surf footage also needs tilt and zoom.
- Product and pilot specs state requirements: what must work and how it is checked. Do not put design choices in them. Keep technical design and rationale in [subsystem specs](docs/specs/README.md).
- Document every experiment and test in an [experiment record](docs/experiments/README.md) with reliable results: the setup, measurements, and links to clips or logs. Record facts only. Do not put opinions, recommendations, or design decisions in experiment records; those belong in subsystem specs or Jira tickets.
- When the user asks to design, brainstorm, or implement a feature that is not yet well specified, use `$brainstorming` to develop the spec together. Load `$interview-me` for its question phase, then return to brainstorming after the interview summary is confirmed. Save accepted technical designs in `docs/specs/<subsystem>.md`.
- Use `$feature-dev` instead only for complex code tasks, such as a change that spans several modules or needs a study of the existing code before design. Do not use it for documentation, specs, or small code changes.
- Use `$writing-plans` to create an implementation plan under `docs/superpowers/plans/` for an approved piece of work. Use `$executing-plans` to implement the plan in the current session. Keep the plan's detailed steps in the plan and link it from the corresponding Jira ticket.
- [Repository-local skills](.agents/skills/README.md) are shared through Git. When a skill refers to `superpowers:<name>`, use the corresponding `$<name>` skill in Codex. Adapt references to agent tools and models to the Codex session.

## Communication

Write for a developer who understands the project but does not have your entire working context loaded into their head.

1. Keep the reader oriented. When referring to a component, function, stage, record, or concept, briefly say what it is and where it fits when that may not be obvious or fresh.
2. Explain concretely. Prefer specific files, functions, code paths, data flows, or examples over vague abstractions.
3. Show how you know. For important findings, point to the relevant files, code, tests, logs, or observations. Include the actual line when it materially helps.
4. Use plain English first. Briefly explain unfamiliar or important technical terms in the context of this project.
5. Connect details to the bigger picture: what they mean, why they matter, and how they relate to the problem being solved.
6. Do not make the reader reconstruct old context. When something from earlier becomes relevant again, briefly re-establish it.
7. Narrate your intent during exploration: what you are trying to determine, why you are looking somewhere, what you learned, and where that leads next.
8. Use the `asd-ste100` skill as soft guidance when communicating important information.

## Agent Tool Use

- When a tool call accepts a description, always fill it in with 5-12 words on its intent (why, not syntax), using concrete nouns from the task. For chained commands, describe the overall goal.
- Write real newline characters, never literal `\n` escape sequences, in file contents, heredocs, notebook cells, and JSON source strings. Read the result back to verify.
- Modify files with the editing tools. Use scripted text replacement only to copy and paste code. Make one edit per conceptual change, not one per line.

## Comments and Docstrings

Write for a future developer with no knowledge of the current task, plan, or conversation. These rules override any skill instruction to the contrary.

- Put one concise comment before each meaningful logical block to explain its purpose, not what individual lines do.
- Never reference the agent conversation, implementation process, plan sections, task steps, or temporary artifacts.
- Use Google-style docstrings: a brief purpose, then `Args`, `Returns`, and `Raises`. Do not restate obvious type hints or narrate the implementation.
- Prefer clear names, and still use block comments for readability.

## Branching

- Build new features and major changes on a separate branch, then merge it into `main` when the whole change is complete.
- Small changes can be committed directly to `main`.

## Firmware Layout

- `firmware/tag_unit/src/main.cpp` reads GPS fixes and broadcasts them over the HC-12 radio.
- `firmware/base_station/src/main.cpp` receives tag positions, handles calibration, and drives the camera's pan and tilt.
- `firmware/lib/common/` contains shared GPS, radio, display, motor, and tracking math code. Put shared headers in `include/common/` and implementations in `src/`. Both PlatformIO projects load this library through `lib_extra_dirs`.
- `README.md` describes the hardware, calibration workflow, and troubleshooting.

## Build and Hardware Checks

Both projects target the Seeed Studio XIAO ESP32-C3 with Arduino C++. From the repository root, build each target with PlatformIO.

```sh
pio run -d firmware/base_station
pio run -d firmware/tag_unit
```

With the matching board connected, add `-t upload` to the build command. From that project's directory, run `pio device monitor` to read its serial output at 115200 baud.

The current tree has no automated test suite or coverage target. Build both targets when shared code changes. For radio or tracking changes, verify that the base receives valid tag fixes, calibrates, tracks, and stops issuing new movements when packets go stale. Report which checks ran and which still need hardware.

## Code and Contributions

Use four spaces, same-line opening braces, and the `trackit` namespace for shared code. Follow the existing `PascalCase` type names, `lowerCamelCase` functions, and `k`-prefixed constants. Keep units explicit in names such as `bearingDeg` and `timestampMs`.

Write commit subjects in Conventional Commits style: `type(scope): summary`, for example `feat(base): smooth pan movements` or `docs(specs): add radio link spec`. Use types such as `feat`, `fix`, `docs`, `refactor`, `test`, and `chore`. Use a scope that names the affected area, such as `base`, `tag`, `common`, `docs`, or `agents`. Keep the summary short and in the imperative mood. In pull requests, describe the affected firmware targets and validation. Document wiring, serial settings, or packet format changes when relevant.
