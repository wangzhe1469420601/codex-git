# codex-git

Personal repository initialized from the Codex desktop app.

## About

This repo was created on 2026-10-11 to hold project files from
`C:\Users\admin\Desktop\git`.
## Projects

Each independent local project keeps its Git history on a `projects/<project>` branch. The `main` branch is the project index.

| Project | Source branch | Latest synchronized commit | Synced on |
| --- | --- | --- | --- |
| RoArm-M2 / Arm Studio | [projects/arms](https://github.com/wangzhe1469420601/codex-git/tree/projects/arms) | [`1fb8c1c`](https://github.com/wangzhe1469420601/codex-git/commit/1fb8c1ceebc11ad0723c97502c892520e38e1b79) | 2026-12-11 |
| Gemini 2 Eye-to-Hand Calibration | [projects/eye-to-hand-calibration](https://github.com/wangzhe1469420601/codex-git/tree/projects/eye-to-hand-calibration) | [`94133b3`](https://github.com/wangzhe1469420601/codex-git/commit/94133b30fbeac868290087aecc35f9805dd33efe) | 2026-12-11 |

The arms branch preserves 30 existing commits. Its source, tests, configuration, and version records are available in that branch. Uncommitted local work is not included in this synchronization.

The eye-to-hand project contains a live Gemini 2 RGB-D preflight, calibration and coordinate-conversion tools, and 53 passing offline tests. Physical paired-pose calibration and grasp accuracy validation are pending. Raw scene images and depth arrays remain local.

Normal updates are validated locally, committed, pushed to the corresponding project branch, and checked against the remote commit. Credentials, `.env` files, private device backups, and local environments must remain outside the repository.
