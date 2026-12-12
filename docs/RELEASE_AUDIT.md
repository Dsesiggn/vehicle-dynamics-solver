# Release audit

Every release candidate starts from its Git commit in a clean checkout. GitHub Actions runs the full audit on push, pull request and manual dispatch. Submit one independently releasable change per commit and push each candidate for verification. Render uses the checks on `codex/hybrid-engineering-backend` to decide whether to deploy.

## Evidence for a release

Open the candidate's **Studio checks** run. The job summary records the candidate, the comparison revision and the result of each check. The **studio-release-audit** artifact contains the logs, system summary and function inventory. A pull request checks the merged candidate against its base. A push checks the new tip against the previous tip. For a new branch or a manual dispatch the comparison starts at the candidate's first parent. The first commit compares against an empty tree.

| System | Evidence generated for each candidate |
| --- | --- |
| Geometry, coordinate frames, vehicle schema and data | Node and Python regression suites cover topology, front/rear origins, older designs, import, serialization, and mirroring. A clean browser exercises an import, a save, and a reload. |
| Suspension and steering solvers | Constraint closure, analytical constructions, limiting cases, derivatives, and comparisons between implementations are exercised in the model suites. The independent reference job checks its upstream commit and input hashes and reports maximum and RMS differences for the supported comparison channels. |
| Editors, 3D views and kinematics dashboard | Fresh Chromium contexts exercise the deployed entry points, including geometry edits, heave results and CSV export, and steering. Browser logs identify failed scenarios. |
| Service, setup and assets | The real server entry point is started with the candidate SHA. Checks verify health, routes, cache behavior and vendored checksums. The function report includes first-party Python and JavaScript in the release, including launch code and inline scripts. |
| Preserved root tools | The original CR26 drawing is checked for left/right geometry and plot paths. The legacy dashboard is checked for calculations and plotting data in its available fallback mode. The plot collectors check the data supplied to the rendering library. |

For a workstation replay, use a fresh Git checkout of the candidate, a new virtual environment with the pinned `backend/requirements-dev.txt`, and the Node and Python versions in the workflow. Copy the audit's two npm manifests to an empty directory, run `npm ci` there and use its `playwright-core` to install Chromium into an empty `PLAYWRIGHT_BROWSERS_PATH`. Set `NODE_PATH` to that directory's `node_modules`. Run the command below with the new environment's Python. The workflow contains the exact installation commands. The audit creates a new evidence directory outside the checkout and starts a loopback server on port 8769 by default.

```sh
python tools/release-audit/run.py --commit "$(git rev-parse HEAD)" \
  --base "$(git rev-parse HEAD^)" --output "$evidence_directory"
```

## Review before publishing

1. Read the diff from the previous revision, including deleted functions, changed defaults, dependencies and test expectations. Identify affected callers, units, coordinate conventions, file formats and previously saved designs.
2. Review the complete system results and the per-function execution evidence. For uncovered functions record the affected system, what inspection or experiment supports it, and any remaining gap. For changed behavior supply an assertion that would fail for the previous defect or an incorrect implementation. A call count establishes execution only.
3. Compare numerical changes with an independent source or analytically known case. Keep the reference data and acceptance limits pinned. Changing either requires a stated engineering justification and a reviewable diff. Never regenerate expected values solely from the candidate and then use their agreement to approve it.
4. Keep failed checks and unexplained differences visible. Correct the cause in a new commit and rerun from a clean checkout. Include the SHA, check link and known limitations in the release record. For model changes, report bench or vehicle agreement separately with its measurement uncertainty.
5. Verify that the hosted `/api/v1/health` reports the released SHA, then exercise the changed workflow with a fresh browser context. Store any local test designs in that context. The cold run uses temporary storage and preserves users' saved designs and Git history.
