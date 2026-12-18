'use strict';
const vscode = require('vscode');
const path = require('path');

function activate(context) {
  context.subscriptions.push(vscode.commands.registerCommand('wslBashButton.run', async () => {
    const document = vscode.window.activeTextEditor?.document;
    if (!document || document.uri.scheme !== 'file' || path.extname(document.fileName) !== '.sh') {
      return;
    }
    if (!vscode.workspace.isTrusted) {
      return vscode.window.showWarningMessage('Trust this workspace before running Bash files.');
    }
    if (document.isDirty && !await document.save()) return;
    const folder = vscode.workspace.getWorkspaceFolder(document.uri);
    const cwd = folder?.uri.fsPath || path.dirname(document.fileName);
    const distribution = vscode.workspace.getConfiguration('wslBashButton', document.uri)
      .get('distribution', 'Ubuntu-24.04');
    const task = new vscode.Task(
      { type: 'wsl-bash-button', file: document.fileName },
      folder || vscode.TaskScope.Global,
      `WSL: ${path.basename(document.fileName)}`, 'WSL Bash Button',
      new vscode.ProcessExecution('wsl.exe', [
        '--distribution', distribution, '--cd', cwd,
        '--exec', 'bash', '-c', 'exec bash -- "$(wslpath -u "$1")"',
        'vscode-wsl', document.fileName
      ]), []
    );
    task.presentationOptions = { reveal: vscode.TaskRevealKind.Always, focus: true,
      panel: vscode.TaskPanelKind.Dedicated, clear: false };
    try {
      const active = vscode.tasks.taskExecutions.some(execution =>
        execution.task.definition.type === 'wsl-bash-button' &&
        execution.task.definition.file === document.fileName);
      if (active) return vscode.window.showInformationMessage('This Bash file is already running.');
      await vscode.tasks.executeTask(task);
    } catch (error) {
      vscode.window.showErrorMessage(`WSL Bash launch failed: ${error.message}`);
    }
  }));
}
module.exports = { activate };
