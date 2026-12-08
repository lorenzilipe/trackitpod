---
name: commit-push-pr
description: Commit the current changes, push them, and open a GitHub pull request. Use only when the user asks for it.
disable-model-invocation: true
---

## Context

Run these commands first to see the changes:

- `git status`
- `git diff HEAD`
- `git branch --show-current`

## Your task

Based on the above changes:

1. Create a new branch if on main.
2. Create a single commit with an appropriate message.
3. Push the branch to origin.
4. Create a pull request using `gh pr create`.

Do all of the above in as few steps as possible. Do not use any other tools or do anything else.
