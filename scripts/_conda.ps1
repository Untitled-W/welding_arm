# hw2 conda launcher helper
param(
    [Parameter(Mandatory = $true)][string]$Script,
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
$ScriptsDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$PythonScript = Join-Path $ScriptsDir $Script

if (-not (Test-Path $PythonScript)) {
    Write-Error "Script not found: $PythonScript"
    exit 1
}
if (-not (Get-Command conda -ErrorAction SilentlyContinue)) {
    Write-Error "conda not found. Install Anaconda/Miniconda first."
    exit 1
}

$condaArgs = @("run", "-n", "hw2", "python", $PythonScript) + $ExtraArgs
& conda @condaArgs
