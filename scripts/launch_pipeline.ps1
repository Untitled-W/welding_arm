# Config-driven plan + execute pipeline
#   .\scripts\launch_pipeline.ps1
#   .\scripts\launch_pipeline.ps1 -Config configs\scenes\grasp_galbot.yaml -Headless

param(
    [string]$Config = "configs\scenes\grasp_panda.yaml",
    [switch]$Headless,
    [switch]$PlanOnly,
    [switch]$PreviewTrajectory
)

$args = @("--config", $Config)
if ($Headless) { $args += "--headless" }
if ($PlanOnly) { $args += "--plan-only" }
if ($PreviewTrajectory) { $args += "--preview-trajectory" }

Write-Host ">>> hw2 pipeline ($Config) ..."
& "$PSScriptRoot\_conda.ps1" -Script "run_pipeline.py" @args
