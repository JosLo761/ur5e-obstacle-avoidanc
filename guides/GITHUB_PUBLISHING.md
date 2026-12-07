# Publish the static site on GitHub Pages

The public site uses `docs/index.html` and the adjacent `docs/assets/` folder.
The HTML contains the equations, figures, tables, and recorded-state viewer.
Readers need only a browser to use the page.

## Update the existing repository

1. Edit the source in `website/homepage_template.html`.
2. Run `python3 build_homepage.py` to assemble the page from recorded evidence.
3. Run `.venv/bin/python verify_project.py --check-webpage` to check the page,
   figures, and media against the recordings.
4. Commit the source and rebuilt page to `main`. The
   [Pages workflow](../.github/workflows/organize-ur5e.yml) publishes the
   `docs/` directory. It can also be run manually from GitHub Actions.

If the experiment changes, run `bash run_demo.sh --complete` to regenerate the
recordings and site together. Keep `docs/assets/` beside `docs/index.html` when
viewing the page offline.
