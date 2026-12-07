# Publish the scientific project page

Use the existing public course repository `JosLo761/ur5e-obstacle-avoidanc`.
Keep **Settings → Pages → Source** set to **GitHub Actions**.

1. In **`.github/workflows/`**, use **Add file → Upload files** to add
   `publish-scientific.yml` to `main`. Check that the breadcrumb shows
   `.github/workflows/publish-scientific.yml`.
2. Return to the repository root and use **Add file → Upload files** to commit
   `UR5e_Scientific_Update.zip` with its exact name. Upload the ZIP intact.
3. Open **Actions → Publish scientific UR5e presentation**. After both jobs
   succeed, open <https://joslo761.github.io/ur5e-obstacle-avoidanc/>.

The workflow verifies the package, rebuilds the webpage from the committed
recordings, commits the resulting sources, and publishes the `docs/` folder.
The ZIP is an update to the existing project. It uses the robot assets and
recordings already in this repository.

To preview locally after publication, open `docs/index.html`. For a full
reproduction on Ubuntu or WSL2, see the repository README.
