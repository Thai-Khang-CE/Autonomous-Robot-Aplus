# Robot Aplus team report

The editable manuscript starts at `main.tex`. Keep this directory as the shared source and use Git commits for revision history.

## Overleaf

Upload the report ZIP as a new project from the Overleaf project dashboard. The archive root contains `main.tex` and its supporting folders. In the project settings, select `main.tex` as the main document and pdfLaTeX as the compiler. Share that project with the team if Overleaf is the editing workspace.

If the team uses GitHub as the editing workspace, connect the report to Overleaf through GitHub Sync where the plan supports it. Keep changes to one side at a time and synchronize before editing on the other side. Overleaf's GitHub integration targets the default branch of a connected repository. For the report branch in the shared application repository, the ZIP import is the portable option. A dedicated report repository with the manuscript at its root also works for direct synchronization.

## Local build

Run `latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex` here. Keep rendered previews and auxiliary build files outside the source tree.
