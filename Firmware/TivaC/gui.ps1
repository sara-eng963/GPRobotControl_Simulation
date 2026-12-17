param([string]$Port = 'COM5')
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
[Windows.Forms.Application]::EnableVisualStyles()
$names=@('Baseline 81.25%','Sample 62.5%','Sample 68.75%','Sample 75%','Sample 87.5%','SJW 2 @81.25%','SJW 3 @81.25%','SJW 4 @75%','20 ms gap','5 ms gap','Bounded auto retry','DLC4 vendor-style','Silent loopback RAM','Silent loopback Basic','80 MHz PLL baseline')
$nl=[Environment]::NewLine
$form=New-Object Windows.Forms.Form
$form.Text='Tiva C | J6 embedded characterization V3'
$form.Size=New-Object Drawing.Size(1200,780)
$form.MinimumSize=New-Object Drawing.Size(950,650)
$form.StartPosition='CenterScreen'
$top=New-Object Windows.Forms.FlowLayoutPanel
$top.Dock='Top'; $top.Height=90; $top.WrapContents=$true
function New-Button($caption,$width) {
    $b=New-Object Windows.Forms.Button
    $b.Text=$caption; $b.Width=$width; $b.Height=32
    $top.Controls.Add($b); return $b
}
$ports=New-Object Windows.Forms.ComboBox
$ports.Width=80; $ports.DropDownStyle='DropDown'
$ports.Items.AddRange([object[]][IO.Ports.SerialPort]::GetPortNames())
$ports.Text=$Port; $top.Controls.Add($ports)
$connect=New-Button 'Connect' 90
$choice=New-Object Windows.Forms.ComboBox
$choice.Width=185; $choice.DropDownStyle='DropDownList'
$choice.Items.AddRange([object[]]$names); $choice.SelectedIndex=0
$top.Controls.Add($choice)
$countLabel=New-Object Windows.Forms.Label
$countLabel.Text='Reads:'; $countLabel.AutoSize=$true; $top.Controls.Add($countLabel)
$counts=New-Object Windows.Forms.NumericUpDown
$counts.Minimum=1; $counts.Maximum=222; $counts.Value=100; $counts.Width=60
$top.Controls.Add($counts)
$single=New-Button 'Run selected' 110
$all=New-Button 'Run all' 85
$stop=New-Button 'Stop' 65
$copy=New-Button 'Copy report' 100
$clear=New-Button 'Clear' 65
$confirm=New-Object Windows.Forms.CheckBox
$confirm.Text='J6 independently torque inhibited; sole active CAN controller; wiring verified'
$confirm.AutoSize=$true; $top.SetFlowBreak($clear,$true); $top.Controls.Add($confirm)
$status=New-Object Windows.Forms.Label
$status.Dock='Top'; $status.Height=28; $status.Text='Disconnected'
$status.Font=New-Object Drawing.Font('Segoe UI',10)
$grid=New-Object Windows.Forms.DataGridView
$grid.Dock='Top'; $grid.Height=310; $grid.ReadOnly=$true
$grid.AllowUserToAddRows=$false; $grid.AllowUserToDeleteRows=$false
$grid.AutoSizeColumnsMode='Fill'; $grid.RowHeadersVisible=$false
foreach($col in @('Profile','Result','Reason','Valid/planned','Attempted','ACK events','Recovered','Peak TEC','Peak REC','Reply us min-max','Gap us min-max')){
    [void]$grid.Columns.Add($col,$col)
}
$grid.Columns[0].FillWeight=160; $grid.Columns[2].FillWeight=150
$log=New-Object Windows.Forms.TextBox
$log.Dock='Fill'; $log.Multiline=$true; $log.ReadOnly=$true
$log.ScrollBars='Both'; $log.WordWrap=$false
$log.Font=New-Object Drawing.Font('Consolas',10)
$form.Controls.Add($log); $form.Controls.Add($grid); $form.Controls.Add($status); $form.Controls.Add($top)
$script:serial=$null; $script:ready=$false; $script:running=$false
$script:active=-1; $script:pending=@(); $script:buffer=''
$script:deadline=[DateTime]::MinValue; $script:abort=$false
$script:count=100; $script:seenStart=$false
function Write-Log([string]$line) { $log.AppendText($line+$nl) }
function Update-Controls {
    $open=$null -ne $script:serial -and $script:serial.IsOpen
    $connect.Enabled=-not $script:running
    if($open){$connect.Text='Disconnect'}else{$connect.Text='Connect'}
    $ports.Enabled=-not $open
    $canRun=$open -and $script:ready -and -not $script:running -and $confirm.Checked
    $single.Enabled=$canRun; $all.Enabled=$canRun
    $stop.Enabled=$open -and $script:running
    $choice.Enabled=-not $script:running; $counts.Enabled=-not $script:running
    $clear.Enabled=-not $script:running; $confirm.Enabled=-not $script:running
}
function Send-Text([string]$line) { $script:serial.Write($line) }
function End-Queue([string]$why) {
    $script:pending=@(); $script:running=$false; $script:active=-1
    $status.Text=$why; Update-Controls
}
function Request-Stop {
    $script:abort=$true; $script:pending=@()
    if($script:serial -and $script:serial.IsOpen) {
        try { Send-Text '!' } catch { Write-Log "STOP_SEND_FAILED: $_" }
    }
    $status.Text='Stop requested; waiting for CAN_DISABLED confirmation'
}
function Start-Next {
    if($script:abort -or $script:pending.Count -eq 0) {
        if($script:abort){End-Queue 'Queue stopped | CAN disabled'}
        else{End-Queue 'Finished | CAN disabled'}
        return
    }
    $script:active=[int]$script:pending[0]
    $script:pending=@($script:pending | Select-Object -Skip 1)
    $script:ready=$false; $script:seenStart=$false
    $script:deadline=[DateTime]::UtcNow.AddSeconds(45)
    $status.Text="Running $($names[$script:active]) | $($script:pending.Count) remaining"
    Send-Text (("R,{0},{1}" -f $script:active,$script:count)+[char]10)
}
function Begin-Queue($ids) {
    if(-not $confirm.Checked -or -not $script:ready -or $script:running){return}
    $script:count=[int]$counts.Value
    $script:pending=@($ids); $script:abort=$false; $script:running=$true
    Write-Log ("=== Campaign {0:yyyy-MM-dd HH:mm:ss} | count={1} | node 6 ===" -f (Get-Date),$script:count)
    Update-Controls
    try { Start-Next } catch { Request-Stop; Write-Log "START_FAILED: $_" }
}
function Handle-Line([string]$line) {
    if(-not $line){return}
    Write-Log $line
    if($line -eq 'READY,V=3,CAN_DISABLED') {
        $script:ready=$true
        if($script:running) {
            if($script:active -ge 0) {
                $script:abort=$true
                End-Queue 'Unexpected READY before END; stopped'
            }else{Start-Next}
        }else{$status.Text='Connected | ready; CAN disabled'}
        Update-Controls; return
    }
    if($line.StartsWith('START,')) {
        if($script:running){$script:seenStart=$true}
        return
    }
    if($line.StartsWith('END,')) {
        $m=@{}
        foreach($part in ($line.Split(',') | Select-Object -Skip 1)){
            $kv=$part.Split('=',2); if($kv.Count -eq 2){$m[$kv[0]]=$kv[1]}
        }
        if(-not $script:running -or -not $script:seenStart -or $m.profile -ne [string]$script:active){
            Request-Stop; return
        }
        $i=[int]$m.profile
        $row=$grid.Rows.Add([object[]]@($names[$i],$m.result,$m.reason,("$($m.test_valid)/$($m.planned)"),$m.attempted,$m.ack_events,$m.recovered,$m.peak_tec,$m.peak_rec,("$($m.min_reply_us)-$($m.max_reply_us)"),("$($m.min_gap_us)-$($m.max_gap_us)")))
        if($m.result -eq 'PASS' -and [int]$m.ack_events -eq 0){$grid.Rows[$row].DefaultCellStyle.BackColor=[Drawing.Color]::Honeydew}
        elseif($m.result -eq 'PASS'){$grid.Rows[$row].DefaultCellStyle.BackColor=[Drawing.Color]::LemonChiffon}
        else{$grid.Rows[$row].DefaultCellStyle.BackColor=[Drawing.Color]::MistyRose}
        # An isolated transmitter bit error is a measured profile failure, not
        # a reason to abandon the entire read-only timing comparison.
        $boundedBitError = $m.reason -eq 'CAN_ERROR' -and $m.lec -in @('4','5') -and
            $m.peak_tec -eq '8' -and $m.peak_rec -eq '0' -and $m.rec -eq '0' -and $m.tec -eq '8'
        if($m.reason -notin @('NONE','ACK','RETRY_LIMIT','TX_OR_REPLY_TIMEOUT') -and -not $boundedBitError){
            $script:abort=$true
        }
        if($boundedBitError){Write-Log 'ISOLATED_TX_BIT_ERROR: profile failed; next profile only after CAN_DISABLED'}
        $script:active=-1
        return
    }
    if($line.StartsWith('ERR,')){Request-Stop}
}
$connect.Add_Click({
    try {
        if($script:serial -and $script:serial.IsOpen){
            $script:serial.Close(); $script:serial.Dispose(); $script:serial=$null
            $script:ready=$false; $status.Text='Disconnected'
        }else{
            $script:serial=New-Object IO.Ports.SerialPort $ports.Text,115200,None,8,One
            $script:serial.WriteTimeout=500; $script:serial.Open()
            $script:buffer=''; $script:ready=$false
            $status.Text='Connected; waiting for V3 READY (reset board if needed)'
            Send-Text ("?" + [char]10)
        }
    }catch{Write-Log "CONNECT_FAILED: $_"; $status.Text='Connection failed'}
    Update-Controls
})
$confirm.Add_CheckedChanged({Update-Controls})
$single.Add_Click({Begin-Queue @($choice.SelectedIndex)})
$all.Add_Click({Begin-Queue @(12,13,0,14,11)})
$stop.Add_Click({Request-Stop})
$copy.Add_Click({
    try{
        $header=($grid.Columns | ForEach-Object HeaderText) -join ' | '
        $rows=@(foreach($row in $grid.Rows){ ($row.Cells | ForEach-Object Value) -join ' | ' })
        $report='J6 Tiva CAN characterization'+$nl+$header+$nl+($rows -join $nl)+$nl+$nl+$log.Text
        [Windows.Forms.Clipboard]::SetText($report)
        $status.Text='Report copied to clipboard'
    }catch{Write-Log "COPY_FAILED: $_"}
})
$clear.Add_Click({$grid.Rows.Clear();$log.Clear()})
$timer=New-Object Windows.Forms.Timer
$timer.Interval=50
$timer.Add_Tick({
    if(-not $script:serial -or -not $script:serial.IsOpen){return}
    try{
        $script:buffer+=$script:serial.ReadExisting()
        while(($at=$script:buffer.IndexOf([char]10)) -ge 0){
            $line=$script:buffer.Substring(0,$at).Trim()
            $script:buffer=$script:buffer.Substring($at+1)
            Handle-Line $line
        }
        if($script:running -and [DateTime]::UtcNow -gt $script:deadline){
            Request-Stop
            $script:ready=$false
            End-Queue 'Timeout | CAN disabled NOT verified; maintain inhibition and reset Tiva'
        }
    }catch{
        Request-Stop; Write-Log "SERIAL_ERROR: $_"
        $script:ready=$false
        End-Queue 'Serial error | CAN disabled NOT verified'
    }
})
$form.Add_FormClosing({
    if($script:running){Request-Stop; $_.Cancel=$true; return}
    $timer.Stop()
    if($script:serial){$script:serial.Dispose()}
})
Update-Controls
$timer.Start()
[void]$form.ShowDialog()
