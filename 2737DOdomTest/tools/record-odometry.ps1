param(
    [Parameter(Mandatory = $true)]
    [ValidatePattern('^COM[1-9][0-9]*$')]
    [string]$Port,
    [switch]$BrainUsb
)

$ErrorActionPreference = 'Stop'
$logDir = Join-Path (Split-Path -Parent $PSScriptRoot) 'logs'
$logPath = Join-Path $logDir ('odometry-{0:yyyyMMdd-HHmmss-fff}.csv' -f (Get-Date))
$samplePattern = 'ODOM,(?<row>[0-9]+,-?[0-9]+\.[0-9]{2},-?[0-9]+\.[0-9]{2},-?[0-9]+\.[0-9]{2})\r?$'
$hasSamples = $false

Write-Host "Listening on $Port. Run the updated program on the Brain. Press Ctrl+C when done."
& {
    if ($BrainUsb) {
        $serial = [System.IO.Ports.SerialPort]::new($Port, 115200)
        $serial.ReadTimeout = 500
        try {
            $serial.Open()
            while ($serial.IsOpen) {
                try { $serial.ReadLine() } catch [System.TimeoutException] { continue }
            }
        } finally {
            $serial.Dispose()
        }
    } else {
        $vexTools = Join-Path $env:APPDATA 'Code/User/globalStorage/vexrobotics.vexcode/tools/vexcom'
        $vexcom = Get-ChildItem -LiteralPath $vexTools -Recurse -Filter 'vexcom.exe' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
        if (!$vexcom) {
            throw 'vexcom.exe was not found. Install the VEX Robotics extension in local VS Code.'
        }
        & $vexcom.FullName --quiet --user $Port
    }
} | ForEach-Object {
    if ($_ -match $samplePattern) {
        if (!$hasSamples) {
            New-Item -ItemType Directory -Path $logDir -Force | Out-Null
            Set-Content -LiteralPath $logPath -Value 'time_ms,x_in,y_in,heading_deg' -Encoding ASCII
            Write-Host "Recording to $logPath"
            $hasSamples = $true
        }
        Add-Content -LiteralPath $logPath -Value $Matches.row -Encoding ASCII
    }
}

if (!$BrainUsb -and $LASTEXITCODE -ne 0) {
    throw "vexcom could not read $Port (exit $LASTEXITCODE). Disable the VEX User Terminal and check the controller's link to the Brain."
}
if (!$hasSamples) {
    Write-Host 'No pose samples received. Check that the updated program is running.'
}
