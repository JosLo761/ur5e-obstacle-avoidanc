# Synchronize the Entire UR5e Submission from a Phone

This update keeps the source code, recorded physics results, media, and complete mathematical webpage together. Replacing only the HTML is insufficient for this revision because the repository also needs the complete-project entry point and consistency checks.

## Files

- `UR5e_Project_Sync.zip`: only files changed or added since the first published project. It is an update payload, not a new robot simulation.
- `sync-project.yml`: the GitHub Actions workflow that imports this update and deploys the existing GitHub Pages homepage.
- `UR5e_MuJoCo_Project.zip`: the full revised project, suitable for the instructor's computer or a complete local checkout.

## Update the existing repository

This revision improves the presentation typography and narrative. Apply the
workflow change **before** uploading the new ZIP, because the existing workflow
pins the checksum of the previous update.

1. Download the new `UR5e_Project_Sync.zip` and the accompanying `sync-project.yml`. Keep the ZIP filename unchanged and do not extract it.
2. In the existing course repository, open `.github/workflows/sync-project.yml` and use the pencil button to edit it.
3. Replace the workflow contents with the supplied version. Its `expected` checksum must match the new update. Commit directly to main with message `Prepare refined presentation update`.
4. Return to the repository root. Select **Add file > Upload files**, upload the new `UR5e_Project_Sync.zip`, and commit directly to main with message `Improve mathematical presentation and narrative`.
5. Keep **Settings > Pages > Source = GitHub Actions**.
6. Open **Actions > Synchronize UR5e project and webpage** and wait for the newest run to succeed. Refresh the existing homepage.

If the synchronization workflow does not yet exist, create it at the same path before uploading the ZIP. An initial missing-revision error on a brand-new repository is resolved by the subsequent payload upload; this update is intended for the existing course repository containing the original complete project.

The workflow verifies the payload checksum, refuses unsafe archive paths,
preserves Git history, commits updated files without force-pushing, and deploys
`docs/`. It uses GitHub's repository-scoped Actions token. No personal token or
password is requested in chat. Public deployment remains pending until the new
workflow completes in your repository.

The delivered page uses static STIX vector equations, accessible MathML, and
original TeX annotations. Normal reproduction does not require any new math
package. Only the optional equation-editing tool uses
`requirements-website-math.txt`. Public source links adapt to either documented
project name, with or without the final e, in the GitHub Pages URL.

## Reproduce the exact submitted experiment

After installing the Ubuntu prerequisites documented in README.md:

```bash
bash setup.sh
bash run_demo.sh --complete
```

This reconstructs the original comparison and unobstructed control, the three additional obstacle positions, all three physics-step refinements, the webpage videos, figures, recorded-state inspector, and the full mathematical webpage. The final integrity report is `results/project_consistency.json`.

`--complete --no-video` recomputes the numerical experiments and reuses video only when the saved recordings and media hashes still match. A different computer can produce slightly different floating-point samples; rerender without `--no-video` when the integrity check requests it. The main `--no-video` mode remains available for numerical inspection without graphics.

The supplied mathematical narrative describes the fixed submitted task. The integrity check refuses incompatible settings instead of displaying the original derivation for a different experiment. The method is local reactive avoidance; the demonstrated success is scoped to the selected scenarios, not a global safety guarantee.
