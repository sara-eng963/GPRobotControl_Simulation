# Read Timer0 without enabling CAN. Bound the tick rate using host request/response brackets.
param([string]$Port='COM5',[ValidateRange(5,40)][int]$Seconds=30)
$ErrorActionPreference='Stop'
$s=[IO.Ports.SerialPort]::new($Port,115200)
$s.ReadTimeout=1500
$s.WriteTimeout=500
try {
    $s.Open()
    Start-Sleep -Milliseconds 150
    $s.DiscardInBuffer()
    $s.Write("!?`n")
    if ($s.ReadLine().Trim() -cne 'READY,V=4,CAN_DISABLED') { throw 'Require idle V4' }
    $timer=[Diagnostics.Stopwatch]::StartNew()
    $samples=@(foreach ($i in 0..39) {
        if ($i -eq 20) { Start-Sleep -Seconds $Seconds }
        $a=$timer.Elapsed.TotalSeconds
        $s.Write("T`n")
        $line=$s.ReadLine().Trim()
        $b=$timer.Elapsed.TotalSeconds
        if ($line -cnotmatch '^TIME,tick=(\d+),mhz=(16|80)$') {throw "Unexpected reply $line"}
        [pscustomobject]@{start=$a;end=$b;tick=[double]$Matches[1];mhz=[int]$Matches[2]}
    })
    $lo=0; $hi=[double]::PositiveInfinity
    foreach ($x in $samples[0..19]) {
        foreach ($y in $samples[20..39]) {
            if ($x.mhz -ne $y.mhz -or ($y.end-$x.start) -gt 50) {throw 'Clock changed or ambiguous wrap'}
            $ticks=($y.tick-$x.tick+4294967296.0)%4294967296.0
            $lo=[math]::Max([double]$lo,($ticks-1)/($y.end-$x.start))
            $hi=[math]::Min($hi,($ticks+1)/($y.start-$x.end))
        }
    }
    if ($lo -gt $hi) {throw 'Inconsistent samples'}
    "HOST_BRACKET,nominal_mhz=$($x.mhz),seconds=$Seconds,low_hz=$([math]::Floor($lo)),high_hz=$([math]::Ceiling($hi))"
} finally { $s.Dispose() }
