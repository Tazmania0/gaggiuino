# Repository instructions

## Nextion HMI

- Follow the [Nextion editing workflow](lcd-hmi/HMI/README.md) for display event changes. Use `lcd-hmi/HMI/nextion-lcd-flags-fixes.HMI` when the task names the working machine HMI.
- Export the selected HMI with `Nextion2Text.py` into a temporary directory before reviewing or editing events. The checked-in text exports can differ from a deployed or working HMI.
- Use `Text2Nextion.py` to edit existing event bodies. Keep each exported page's filename, component definitions, and event headings intact. Run a dry run, then write the result to a new `.HMI` file.
- Re-extract the output and compare the affected pages with the intended scripts. Compile the candidate in Nextion Editor 1.68.2 before calling it verified. Obtain explicit authorization before flashing or committing an HMI binary.
