---
name: Agent task
about: Work for a coding agent. Add the `ready` label only once every section is filled in.
title: ''
labels: ''
assignees: ''
---

<!--
Title: verb first, in plain words ("Fix kiosk checkout when a battery has no label"). One outcome per issue, small enough for one PR.
Dispatch picks this issue up when it is open, labelled `ready`, filed by the owner, a member or a collaborator (or a login in
issueAuthors in agent-workflow.json), and has a Tier line below filled in (or the `high-risk` label).
Tier honestly: the dispatcher trusts it. When unsure, use the `high-risk` label. High-risk work runs with Dan, never dispatched.
Never put secrets, match logs, or students' full names or contact details in an issue.
-->

Repo: MRT3216/MRT3216-Lib
Tier: <light, standard or high-risk>
Owner-reviewed paths touched: <list, or "none">

<!-- Owner-reviewed paths in every repo: .github/workflows/, .github/actions/, CODEOWNERS, agent-workflow.json, .claude/,
.codex/, .gemini/, .mcp.json, AGENTS.md, CLAUDE.md, GEMINI.md, .env*, .npmrc, *.pem, the Gradle wrapper, CNAME; plus this
repo's ownerReviewPaths in agent-workflow.json. A change to any of them stops for Dan's review. -->

## Context

<!-- What is wrong or missing, and why it matters. Link the PR, log, screenshot or plan section it came from. Quote exact
error text. For a bug: steps to reproduce, expected vs actual, and the commit or version it was seen on. Say whether it
blocks or depends on another issue or PR. -->

## Acceptance criteria

- [ ] <!-- an observable outcome, checkable by a test or a command -->
- [ ] `npm test` passes

## Files

<!-- One list item per file: the path in backticks, then what changes there. Include the test to add or extend. These are the only files
the agent reads, so name them; write "unknown" rather than guess. -->

## Out of scope

<!-- What must not change. -->

## Needs Dan

<!-- Any human step: a decision, a live system, a deploy, an account or settings change. Write "none" if none. -->
