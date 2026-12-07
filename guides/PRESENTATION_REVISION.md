# Scientific presentation revision

The project now opens with the paired wrist-passage recording, then follows the
same task through model geometry, reference tracking, projected avoidance,
torque execution, and the controlled comparisons. The introductory recording
shows the spatial mechanism. The free-space comparison and the three additional
placements quantify its consequences.

- **Formulation.** Added the frame chain, closest-point projection, weighted
  clearance potential, gravity term, and explicit distinction between the
  cutoff-based SVD pseudoinverse and a damped alternative. The latter is
  discussed to show why damping would change the projection, and has no role
  in the reported controller or experiments.
- **Architecture and code.** Added a vector closed-loop diagram with the two
  update periods, and a mapping from equations to the Python functions that
  implement them. The baseline uses the same torque loop and zero posture
  correction.
- **Methodology and evidence.** Distinguished the free-space control, primary
  same-obstacle pair, placement sensitivity, model verification, and
  half-step repeat. Added the original contact and saturation counts, extracted
  event times, clearer line styles in vector figures, and a synchronized
  recorded-state explorer. The interactive traces use 50 ms samples. Published
  totals and extrema use the original logs and physics sample counts.
- **Reproducibility.** Consolidated Ubuntu and WSL2 setup, expected outputs and
  troubleshooting. The website is generated from prepared evidence and deploys
  as static files. Equation typesetting is only required when editing formulas.

The core controller, kinematics, geometry, simulator, model, raw trajectories,
and MP4 recordings are the supplied validated artifacts. The NumPy verifier
recomputes metrics, checks the provenance of the clips, and compares the
published table and 726 viewer frames to the original recordings. The claims
are limited to the given model, reference, and selected obstacle placements.
