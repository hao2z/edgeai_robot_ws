"""Build a dependency-free local VSIX; optionally install with --install."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

root = Path(__file__).resolve().parent
manifest = json.loads((root / 'package.json').read_text(encoding='utf-8'))
output = root.parents[1] / 'runtime' / 'tools' / 'wsl-bash-button.vsix'
output.parent.mkdir(parents=True, exist_ok=True)
with ZipFile(output, 'w', ZIP_DEFLATED) as archive:
    archive.writestr('[Content_Types].xml', '''<?xml version="1.0"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="json" ContentType="application/json"/>
<Default Extension="js" ContentType="application/javascript"/>
<Default Extension="vsixmanifest" ContentType="text/xml"/>
</Types>''')
    archive.writestr('extension.vsixmanifest', f'''<?xml version="1.0"?>
<PackageManifest Version="2.0.0" xmlns="http://schemas.microsoft.com/developer/vsx-schema/2011">
<Metadata><Identity Language="en-US" Id="{manifest['name']}" Version="{manifest['version']}" Publisher="{manifest['publisher']}"/>
<DisplayName>{manifest['displayName']}</DisplayName><Description xml:space="preserve">{manifest['description']}</Description></Metadata>
<Installation><InstallationTarget Id="Microsoft.VisualStudio.Code"/></Installation>
<Dependencies/><Assets><Asset Type="Microsoft.VisualStudio.Code.Manifest" Path="extension/package.json" Addressable="true"/></Assets>
</PackageManifest>''')
    for name in ('package.json', 'extension.js'):
        archive.write(root / name, 'extension/' + name)
print(output)
if '--install' in sys.argv:
    code = shutil.which('code')
    if not code:
        raise SystemExit('VS Code command "code" is not on PATH.')
    subprocess.run([code, '--install-extension', str(output), '--force'], check=True)
