# 下载 Menagerie（默认代理 127.0.0.1:7890）
#   .\scripts\download_menagerie.ps1

$env:MUJOCO_MENAGERIE_PROXY = "http://127.0.0.1:7890"
Write-Host ">>> 下载 Menagerie (proxy=$env:MUJOCO_MENAGERIE_PROXY) ..."
& "$PSScriptRoot\_conda.ps1" -Script "download_menagerie.py"
