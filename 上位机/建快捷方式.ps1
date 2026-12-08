# 建一个带中文名和图标的快捷方式（exe 本体必须是 ASCII 名，见 打包.py 顶部说明）
#
#   powershell -ExecutionPolicy Bypass -File 建快捷方式.ps1
#   powershell -ExecutionPolicy Bypass -File 建快捷方式.ps1 -Desktop   # 再放一份到桌面

param([switch]$Desktop)

$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$exe  = Join-Path $here 'dist\BM_Serial_Assistant.exe'
$ico  = Join-Path $here 'app.ico'
$lnk  = Join-Path $here 'BM串口助手.lnk'

if (-not (Test-Path $exe)) { throw "找不到 $exe，先运行 python 打包.py" }

$shell = New-Object -ComObject WScript.Shell
$s = $shell.CreateShortcut($lnk)
$s.TargetPath        = $exe
$s.WorkingDirectory  = Split-Path -Parent $exe
$s.IconLocation      = "$ico,0"
$s.Description       = 'STM32F407 差速底盘 BM V1 串口助手'
$s.WindowStyle       = 1
$s.Save()
Write-Host "已生成 $lnk"

if ($Desktop) {
    $desk = [Environment]::GetFolderPath('Desktop')
    $copy = Join-Path $desk 'BM串口助手.lnk'
    Copy-Item $lnk $copy -Force
    Write-Host "已复制到桌面 $copy"
}
