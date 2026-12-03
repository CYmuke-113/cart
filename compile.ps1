param(
    [switch]$Clean
)

$ErrorActionPreference = 'Stop'

$projectRoot = $PSScriptRoot
$userProfilePath = [Environment]::GetFolderPath('UserProfile')
$installedCli = Join-Path $userProfilePath 'AppData\Local\Programs\arduino-ide\resources\app\lib\backend\resources\arduino-cli.exe'
$cliCommand = Get-Command arduino-cli.exe -ErrorAction SilentlyContinue

if (Test-Path -LiteralPath $installedCli -PathType Leaf) {
    $cli = $installedCli
} elseif ($cliCommand) {
    $cli = $cliCommand.Source
} else {
    throw 'Arduino CLI not found. Install Arduino IDE or add arduino-cli.exe to PATH.'
}

$arduinoData = Join-Path $userProfilePath 'AppData\Local\Arduino15'
if (-not (Test-Path -LiteralPath (Join-Path $arduinoData 'packages\arduino\hardware\avr') -PathType Container)) {
    throw 'Arduino AVR Boards is not installed. Install it in Arduino IDE Boards Manager.'
}

$buildPath = Join-Path $env:TEMP 'cart-arduino-build'
$downloadPath = Join-Path $env:TEMP 'cart-arduino-downloads'
$configPath = Join-Path $env:TEMP 'cart-arduino-cli.yaml'
$sketchbook = Split-Path -Parent $projectRoot

@"
directories:
  data: '$($arduinoData.Replace('\', '/'))'
  downloads: '$($downloadPath.Replace('\', '/'))'
  user: '$($sketchbook.Replace('\', '/'))'
"@ | Set-Content -LiteralPath $configPath -Encoding utf8

$compileArgs = @('--config-file', $configPath, 'compile', '--fqbn', 'arduino:avr:uno', '--build-path', $buildPath)
if ($Clean) {
    $compileArgs += '--clean'
}
$compileArgs += $projectRoot

& $cli @compileArgs
exit $LASTEXITCODE
