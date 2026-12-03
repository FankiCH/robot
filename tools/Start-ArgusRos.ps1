param(
    [ValidateSet('patrol', 'lidar', 'depth')]
    [string]$Scene = 'patrol',
    [string]$Distro = 'Ubuntu-24.04'
)

$ErrorActionPreference = 'Stop'
$project = (Split-Path -Parent $PSScriptRoot).Replace('\', '/')
$linuxPath = & wsl.exe -d $Distro -- wslpath -u $project
if ($LASTEXITCODE -ne 0 -or -not $linuxPath) {
    throw "Cannot start WSL distribution '$Distro'. See ROS.md for the required Ubuntu and ROS 2 setup."
}
& wsl.exe -d $Distro --cd $linuxPath.Trim() -- bash ./tools/start-argus-ros.sh $Scene
exit $LASTEXITCODE
