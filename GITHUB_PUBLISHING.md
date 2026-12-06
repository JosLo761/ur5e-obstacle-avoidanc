# Publish the Project and Homepage on GitHub

Account owner: **JosLo761**. Suggested repository name: **ur5e-obstacle-avoidance**.

This guide uses GitHub directly. Connecting GitHub to ChatGPT is not required. For the existing published course repository, use `SYNC_PROJECT_FROM_PHONE.md` to update the source code, reproducible data, and mathematical webpage together. Keep its existing **Pages > Source = GitHub Actions** setting. A locally prepared revision is not confirmation of its next public deployment. The repository-creation and manual-upload sections below are alternatives for a new checkout.

## Create the repository

1. Sign in to GitHub in a desktop browser.
2. Choose **New repository**. Confirm the owner is **JosLo761**.
3. Set the name to **ur5e-obstacle-avoidance**.
4. Choose **Public**, so the instructor can access the code and the homepage using GitHub Free.
5. Enable **Add a README file**, then create the repository. The project README will replace this placeholder during upload.

If that repository already exists, open it and inspect its contents before replacing anything. This package is intended for the dedicated course repository, not an unrelated project.

## Upload the extracted project contents

Download and extract the complete project archive on your computer. Open the inner folder containing `README.md`, `controllers.py`, `setup.sh`, and `models/`.

**Upload the contents of that folder, not the ZIP and not another outer folder.** The repository root must contain the actual Python and shell files. A repository containing only a ZIP is insufficient for direct source inspection.

From the repository choose **Add file > Upload files**. Use two batches to stay below the web uploader's 100-file limit:

- **Batch 1 (66 files):** all files directly in the project root, plus the `models/`, `lessons/`, and `scenarios/` folders. Include `.gitignore` and `.gitattributes` if your file browser shows them. Commit these files.
- **Batch 2 (82 files):** `results/`, `reference_easy/`, and `docs/`. Commit these folders without changing their names or internal structure.

Drag whole selected folders into the upload area to preserve their paths. Every individual file in the prepared package is below the 25 MiB browser-upload limit. The archive itself can be larger because it is meant to be extracted before uploading.

Alternatively, GitHub Desktop or ordinary Git can publish the complete extracted directory in one commit. Do not upload a `.venv` folder or installation logs; `.gitignore` already excludes them.

After upload, inspect these files in the repository:

```text
README.md
setup.sh
run_demo.sh
run_complete_project.py
verify_project.py
controllers.py
models/scene.xml
models/ur5e/assets/base_0.obj
docs/index.html
results/three_positions/summary.json
```

The exact OBJ filenames are supplied under `models/ur5e/assets/`; preserve all 20 mesh files and the original BSD license.

## Enable GitHub Pages

**Existing repository:** keep GitHub Actions as the publishing source and use the supplied synchronization workflow. Do not change it to branch deployment during that update.

**Fresh manual-upload alternative without an Actions publishing workflow:**

1. Open repository **Settings > Pages**.
2. Under **Build and deployment**, choose **Deploy from a branch**.
3. Choose branch **main** and folder **/docs**.
4. Save, then wait for GitHub's Pages deployment to complete.
5. Use the live URL displayed by GitHub Pages. Verify it in a signed-out/private window so the instructor can access it.

Expected URLs after successful publication:

- Code: `https://github.com/JosLo761/ur5e-obstacle-avoidance`
- Homepage: `https://joslo761.github.io/ur5e-obstacle-avoidance/`

The supplied homepage uses relative media paths and includes its media under `docs/assets/`. It does not need Node, npm, a backend, or an external CDN. All controls and prose are in English. A normal browser can play the recorded comparisons and inspect the results without installing Python.

## Verify the instructor experience

1. Download **Code > Download ZIP** from the published repository into a fresh directory.
2. Follow **Instructor quick start** in the README using Ubuntu 24.04 or WSL2.
3. Confirm `bash setup.sh` and `bash run_demo.sh --no-video` succeed.
4. Confirm `bash run_demo.sh --complete` regenerates all experiments, media, and the mathematical webpage, and ends with a passed consistency report.
5. Open the live homepage and select each experiment in the video selector.
6. Check that the repository links, walkthrough, recorded videos, and exact metrics are accessible.

The author should be able to explain the controller equations and source comments independently. Use `CODE_WALKTHROUGH.md` as the reading guide.

## Update the homepage after rerunning experiments

The webpage table and media are built from stored results, not manually entered measurements. Reproduce the entire validated revision using:

```bash
bash run_demo.sh --complete
```

For text-only changes with already matched recordings, run `python build_homepage.py` and `python verify_project.py --check-webpage`.

Upload the updated `docs/` and `results/` folders. The existing Actions workflow deploys after a commit that changes `docs/`; the fresh manual alternative builds from the configured main/docs branch source. `homepage_template.html` is the editable source; `docs/index.html` is the generated static page.

## Official references

- [Creating a repository](https://docs.github.com/en/repositories/creating-and-managing-repositories/creating-a-new-repository)
- [Uploading files and browser limits](https://docs.github.com/en/repositories/working-with-files/managing-files/adding-a-file-to-a-repository)
- [Configuring the Pages publishing source](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)
