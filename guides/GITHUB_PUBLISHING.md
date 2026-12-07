# Publish the static site on GitHub Pages

The canonical website is `docs/index.html` with its relative `docs/assets/`
folder. The HTML already contains the equations, figures, tables, and viewer
data. Hosting these files requires no Python or robotics packages.

For an existing repository checkout, copy the files from this archive into the
checkout while retaining its Git history. Commit the new files. If the existing
GitHub Pages source is **GitHub Actions**, publish the updated `docs/` folder
using the repository's Pages workflow or install the included
`.github/workflows/pages.yml`. The included workflow triggers on changes to
`docs/` or on manual dispatch. It uploads the committed static assets and then
deploys them.

For a new repository, you can instead choose **Settings → Pages → Deploy from a
branch**, then choose `main` and `/docs`. Add the repository link and Pages URL to
the assignment submission.

Verify that the homepage, equations, architecture diagram, and a comparison
video load at the published URL. The uploaded project archive is for source
distribution. GitHub Pages publishes the committed files under `docs/`.
