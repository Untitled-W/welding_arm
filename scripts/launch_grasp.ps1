# 抓取场景 GUI
#   .\scripts\launch_grasp.ps1
#   .\scripts\launch_grasp.ps1 -Robot panda -Seed 0
#   .\scripts\launch_grasp.ps1 -ListRobots

param(
    [string]$Robot = "galbot",
    [string]$Obj = "power_drill",
    [int]$Seed = -1,
    [switch]$ListRobots
)

$args = @()
if ($ListRobots) {
    $args += "--list-robots"
} else {
    $args += @("--robot", $Robot, "--obj", $Obj)
    if ($Seed -ge 0) { $args += @("--seed", "$Seed") }
}

Write-Host ">>> hw2 启动抓取场景 ..."
& "$PSScriptRoot\_conda.ps1" -Script "run_grasp_env.py" @args
