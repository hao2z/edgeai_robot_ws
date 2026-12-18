# WSL Bash Button

Small local VS Code extension for Windows windows. Open a saved `.sh` file and
click **Run Bash File in WSL** (triangle in the editor title). The file is saved
before execution. Output and input use an integrated task terminal; Ctrl+C stops
the foreground script. Working directory is the containing workspace root.

The extension runs locally; only the selected script runs through `wsl.exe`.
Windows paths are passed as arguments and converted using `wslpath` inside WSL.
No script arguments are supplied. Settings: `wslBashButton.distribution`
(default `Ubuntu-24.04`).

Build and install from the repository root on Windows:

```powershell
python tools/vscode-wsl-runner/package.py --install
```

The generated VSIX is stored under ignored `runtime/tools/`. If the button does
not appear after installation, run **Developer: Reload Window**. Disable the old
Bash Runner for this workspace if it adds a confusing second run button.
