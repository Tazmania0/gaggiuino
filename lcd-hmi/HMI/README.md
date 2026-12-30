# Editing Nextion events with Text2Nextion

`Text2Nextion.py` applies changes to existing event scripts in a compatible Nextion project. It uses the bundled `Nextion2Text.py` parser and checks that the edited pages round-trip through it. The tool preserves the page and component definitions and writes a new project file.

## Export, edit, and compile

Run these commands in PowerShell from the repository root with Python 3. Use the working `nextion-lcd-flags-fixes.HMI` when reviewing the machine's display. If that local file is unavailable, choose the source HMI appropriate to the task.

```powershell
$hmiSource = "lcd-hmi/HMI/nextion-lcd-flags-fixes.HMI"
$hmiEditDir = Join-Path ([System.IO.Path]::GetTempPath()) ("gaggiuino-hmi-" + [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $hmiEditDir | Out-Null
$hmiExport = Join-Path $hmiEditDir "export"
python -B lcd-hmi/HMI/Nextion2Text.py -i $hmiSource -o $hmiExport
```

Edit the body of an existing event in an exported page such as `home.txt`. Preserve the file's ANSI encoding, its filename, the event headings, and the four-space indentation steps. To clear a body, leave a comment in the event.

```powershell
$hmiPage = Join-Path $hmiExport "home.txt"
$hmiCandidate = Join-Path $hmiEditDir "nextion-lcd-flags-candidate.HMI"

# Dry run
python -B lcd-hmi/HMI/Text2Nextion.py $hmiSource $hmiPage

# After the dry run passes
python -B lcd-hmi/HMI/Text2Nextion.py $hmiSource $hmiPage -o $hmiCandidate
```

Pass additional distinct page exports before `-o` to patch several pages in one run. Omitting `-o` validates the edits without writing a file. The output path must be a new `.HMI` file. When the exports already match the HMI, the tool reports no event changes and creates no output.

Export the candidate again and compare the affected pages with the edited text. Open the candidate in **Nextion Editor 1.68.2** and select **Compile**. Use the compiler result to verify the event syntax before promoting the candidate to a working HMI.

## Supported changes

Use the default `Nextion2Text.py` export options. `Text2Nextion.py` accepts existing event-body edits on unlocked pages in the supported HMI layout. Use Nextion Editor for component attributes, layout, resources, new events, and `Program.s`.
