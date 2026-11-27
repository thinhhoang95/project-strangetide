# Load the Visual Studio developer environment (clang-cl, linker, Windows SDK)
# into the current PowerShell session. Dot-source it from the repo root:
#     . .\scripts\vsenv.ps1
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
if (-not (Test-Path $vswhere)) { throw "vswhere.exe not found; is Visual Studio installed?" }

$vsPath = & $vswhere -latest -products * `
    -requires Microsoft.VisualStudio.Component.VC.Llvm.Clang `
    -property installationPath
if (-not $vsPath) {
    throw "No Visual Studio install with the 'C++ Clang Compiler for Windows' component was found."
}

# VsDevCmd itself looks for vswhere on PATH
$env:PATH = "$(Split-Path $vswhere);$env:PATH"
& "$vsPath\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64 -HostArch amd64 -SkipAutomaticLocation | Out-Null
Write-Host "VS dev environment loaded from $vsPath"
Write-Host "clang-cl: $((Get-Command clang-cl -ErrorAction SilentlyContinue).Source)"
