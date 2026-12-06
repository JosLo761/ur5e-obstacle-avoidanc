# Synchronize the Entire UR5e Submission from a Phone

This update keeps the source code, recorded physics results, media, and complete mathematical webpage together. Replacing only the HTML is insufficient for this revision because the repository also needs the complete-project entry point and consistency checks.

## Files

- `UR5e_Project_Sync.zip`: only files changed or added since the first published project. It is an update payload, not a new robot simulation.
- `sync-project.yml`: the GitHub Actions workflow that imports this update and deploys the existing GitHub Pages homepage.
- `UR5e_MuJoCo_Project.zip`: the full revised project, suitable for the instructor's computer or a complete local checkout.

## Update the existing repository

1. Download `UR5e_Project_Sync.zip` without extracting or renaming it.
2. Open the existing `JosLo761/ur5e-obstacle-avoidance` repository in Chrome and go to its **Code** page, at the repository root.
3. Select **Add file > Upload files**, upload the sync ZIP, and commit directly to **main** with message `Upload complete project synchronization`.
4. Keep **Settings > Pages > Source = GitHub Actions**.
5. Select **Add file > Create new file**. Enter exactly `.github/workflows/sync-project.yml` as the filename.
6. Paste the entire supplied `sync-project.yml` contents, using its copy button when displayed in chat. Confirm that the final line is `uses: actions/deploy-pages@v4`.
7. Commit directly to **main** with message `Synchronize project code and mathematical presentation`.
8. Open **Actions > Synchronize UR5e project and webpage**. Wait for its job to finish successfully, then refresh the existing homepage.

The workflow verifies the payload checksum, refuses unsafe archive paths, preserves Git history, commits the updated project files without a force push, and deploys the `docs/` directory. It uses the standard repository-scoped GitHub Actions token and requires no personal access token or password from chat. GitHub-hosted execution is pending until this workflow runs in your repository.

## Reproduce the exact submitted experiment

After installing the Ubuntu prerequisites documented in README.md:

```bash
bash setup.sh
bash run_demo.sh --complete
```

This reconstructs the original comparison and unobstructed control, the three additional obstacle positions, all three physics-step refinements, the webpage videos, figures, recorded-state inspector, and the full mathematical webpage. The final integrity report is `results/project_consistency.json`.

`--complete --no-video` recomputes the numerical experiments and reuses video only when the saved recordings and media hashes still match. A different computer can produce slightly different floating-point samples; rerender without `--no-video` when the integrity check requests it. The main `--no-video` mode remains available for numerical inspection without graphics.

The supplied mathematical narrative describes the fixed submitted task. The integrity check refuses incompatible settings instead of displaying the original derivation for a different experiment. The method is local reactive avoidance; the demonstrated success is scoped to the selected scenarios, not a global safety guarantee.
