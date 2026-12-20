param(
    [Parameter(Mandatory=$true,Position=0)]
    [ValidatePattern('^COM[0-9]+$')][string]$Port,
    [Parameter(Position=1)][int]$Seconds=0
)
$ErrorActionPreference='Stop'
$serial=[System.IO.Ports.SerialPort]::new($Port,115200)
$serial.ReadTimeout=1000
$writer=$null
$path=Join-Path (Get-Location) ("Radio-{0}-{1}.csv" -f $Port,(Get-Date -Format 'yyyyMMdd-HHmmss'))
try {
    $serial.Open()
    $timer=[Diagnostics.Stopwatch]::StartNew()
    $nextRequest=0
    $count=0
    while ($true) {
        if (!$writer -and $timer.Elapsed.TotalSeconds -ge $nextRequest) {
            if ($nextRequest -ge 10) { throw "No S3 radio CSV header on $Port" }
            $serial.Write('?')
            $nextRequest++
        }
        try { $line=$serial.ReadLine().Trim() } catch [TimeoutException] {
            if ($writer -and $Seconds -gt 0 -and $timer.Elapsed.TotalSeconds -ge $Seconds) { break }
            continue
        }
        if ($line.StartsWith('s3_ms,fc_ui_ms,')) {
            if (!$writer) {
                $columns=$line.Split(',').Length
                $writer=[IO.StreamWriter]::new($path,$false,[Text.UTF8Encoding]::new($true))
                $writer.AutoFlush=$true
                $writer.WriteLine("received_at,$line")
                Write-Host "Recording $path (Ctrl+C to stop)"
                $timer.Restart()
            }
        } elseif ($writer -and $line -match '^\d+,' -and $line.Split(',').Length -eq $columns) {
            $writer.WriteLine("$(Get-Date -Format o),$line")
            $count++
        }
        if ($writer -and $Seconds -gt 0 -and $timer.Elapsed.TotalSeconds -ge $Seconds) { break }
    }
} finally {
    if ($writer) { $writer.Dispose(); Write-Host "$count rows saved" }
    $serial.Dispose()
}
