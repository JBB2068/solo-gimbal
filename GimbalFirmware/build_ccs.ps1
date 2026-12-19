# Build the gimbal firmware (.ax) on Windows with a current TI Code Composer Studio.
#
#   powershell -ExecutionPolicy Bypass -File GimbalFirmware\build_ccs.ps1
#
# Tested with CCS 21.0.1 and the C2000 compiler 25.11.1.LTS. 3DR built 1.3.6 with a much
# older compiler, so three flags keep today's compiler compatible without source changes:
#   --abi=coffabi              the bundled IQmath/BootROM .lib files are TI-COFF (25.x defaults to ELF)
#   -D_POSIX_C_SOURCE=200112   hides math.h's M_PI, which clashes with the project's own (float) M_PI
#   --diag_remark=188          new "pointless comparison" warning; the build treats warnings as errors
# -SelfRescue builds a test image that sends itself back to the bootloader if it hears
# MAVLink-looking traffic for 60 s but never decodes a good frame (see mavlink_gimbal_interface.c).
# Needs python (3.x is fine) and git on the PATH; the version comes from `git describe --tags`.
param(
    [string]$CcsRoot = "C:\ti\ccs2101\ccs",
    [string]$Compiler = "ti-cgt-c2000_25.11.1.LTS",
    [switch]$SelfRescue
)
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
$env:TI_ROOT = (Join-Path $CcsRoot "tools\compiler\$Compiler") -replace '\\', '/'
$env:COMMFLAGS = "--abi=coffabi -D_POSIX_C_SOURCE=200112 --diag_remark=188"
if ($SelfRescue) { $env:COMMFLAGS += " -DGIMBAL_MAVLINK_SELF_RESCUE" }
# the only file the switch changes; rebuild it every time so the image matches the switch
Remove-Item Source\mavlink_interface\mavlink_gimbal_interface.o -ErrorAction SilentlyContinue
$env:PATH = (Join-Path $CcsRoot "utils\bin") + ";" + $env:PATH
Remove-Item Headers\version_git.h -ErrorAction SilentlyContinue   # regenerate the version each build
& (Join-Path $CcsRoot "utils\bin\gmake.exe") PM_Sensorless_F2806x.hex
if ($LASTEXITCODE -ne 0) { throw "gmake failed ($LASTEXITCODE)" }
python ..\Tools\src\firmware_release.py --image=PM_Sensorless_F2806x.hex --outdir=.
if ($LASTEXITCODE -ne 0) { throw "firmware_release.py failed ($LASTEXITCODE)" }
