$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$py = 'D:\Python310\python.exe'
if (-not (Test-Path $py)) { throw "Python not found: $py" }
& $py -m venv (Join-Path $root '.venv')
$venvPy = Join-Path $root '.venv\Scripts\python.exe'
& $venvPy -m pip install --disable-pip-version-check -r (Join-Path $PSScriptRoot 'requirements.txt')
Write-Host "Ready: $venvPy"
