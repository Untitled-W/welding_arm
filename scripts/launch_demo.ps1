# MuJoCo 最小 demo
#   .\scripts\launch_demo.ps1
#   .\scripts\launch_demo.ps1 -Model path\to\model.xml

param([string]$Model = "")

$args = @()
if ($Model) { $args += @("--model", $Model) }

Write-Host ">>> hw2 启动 MuJoCo demo ..."
& "$PSScriptRoot\_conda.ps1" -Script "run_demo.py" @args
