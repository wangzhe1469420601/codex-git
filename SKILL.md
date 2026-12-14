---
name: agent-board
description: 多 Agent 协作、并行分工、子智能体进度可视化。用于用户要求多智能体分工、可视化看板，或项目规则要求多 Agent 协作的复杂任务。在聊天内汇报关键节点，同时维护本机看板。
---

# Agent Board

Use native subagents only when authorized. Respect user limits and existing planning workflows. Never simulate workers. Skip simple single-agent work unless explicitly requested.

## Start

Use Node 20+ and PowerShell. Resolve board.mjs beside this file. Generate a distinct run ID per assignment, not per worker.

~~~powershell
$board = Join-Path $HOME '.codex\skills\agent-board\board.mjs'
$run = [guid]::NewGuid().ToString()
node $board post $run root running '统筹验收' '已开始分工' '按独立职责拆分' '待核对任务依赖' '确认各项验收条件'
if (!(Get-NetTCPConnection -LocalPort 18436 -State Listen -ErrorAction SilentlyContinue)) {
    Start-Process -FilePath node.exe -ArgumentList @('"' + $board + '"','serve') -WindowStyle Hidden
    Start-Sleep -Seconds 1
}
Invoke-RestMethod "http://127.0.0.1:18436/events/$run"
~~~

Carry the literal run ID across calls. Verify the returned root event before sharing http://127.0.0.1:18436/#RUN with RUN substituted. If unavailable, report the failure and continue with chat updates. Never kill unrelated processes.

## Dispatch and track

- Announce a compact Chinese table in chat: Agent, assignment, dependency, status. Include the clickable board link. Update at meaningful changes and close with actual evidence.
- Split independent work, reserve integration for root. Give each worker a unique ASCII slug, goal, exclusive scope, dependencies, checks, and return format. Keep dependent tasks waiting until ready. Do not delegate recursively.
- Post one event per assignment and change. Include this exact pattern with resolved absolute path, shared RUN and slug in each worker brief:
  ~~~powershell
  node 'BOARD_PATH' post RUN SLUG running '分工' '当前里程碑' '采用的方案' '可核查依据或待验证项' '下一步或收尾结论'
  ~~~
  Require updates on start, substantive milestones, blockers and handoff. Preserve the task label. Use waiting, running, blocked, review, failed, stopped, done. Workers finish at review. Root reconciles with native status and reports on behalf of workers lacking write access. Only mark done after verification. Close root last.
- For every agent including root, replace the last three fields with concise user-facing summaries of the method, observable evidence or uncertainty, and next action. Include these in chat updates. When reporting for another agent append '主 Agent 汇总' as the source. Never invent a rationale or request private reasoning.
- Summarize in Chinese. No secrets, raw logs, private prompts or hidden reasoning. Local data persists in ignored data/RUN files; same-machine readers with the ID can read summaries. This is milestone reporting, not passive monitoring. Never fabricate percentages.
