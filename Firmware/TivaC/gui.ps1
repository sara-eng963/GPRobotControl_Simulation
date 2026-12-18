param([string]$Port = 'COM5')
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
[Windows.Forms.Application]::EnableVisualStyles()
$names=@('Silent RAM SDK','Silent RAM direct','Silent Basic','Silent PLL direct','RX + ACK only (5 s)','Direct DLC8','SDK DLC8','Direct DLC4','Pin capture DLC8','Pin capture DLC4','TX slew limit','Silent vendor (5 s)','5 s ACK then DLC8','Statusword only','PLL DLC8','After PDO 10-30 ms','PDO feedback (60 s)','DAR1 80M 20tq SJW4','DAR0 16M SJW3','DAR0 80M SJW3','DAR0 80M 20tq SJW4','OD Discovery (RO)','Mode 3: 100 RPM + Stop')
$nl=[Environment]::NewLine
$form=New-Object Windows.Forms.Form
$form.Text='Tiva C | CAN0 V5 diagnostics & Mode 3'
$form.Size=New-Object Drawing.Size(1200,780)
$form.MinimumSize=New-Object Drawing.Size(950,650)
$form.StartPosition='CenterScreen'
$top=New-Object Windows.Forms.FlowLayoutPanel
$top.Dock='Top'; $top.Height=120; $top.WrapContents=$true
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
$choice.Items.AddRange([object[]]$names); $choice.SelectedIndex=16
$top.Controls.Add($choice)
$countLabel=New-Object Windows.Forms.Label
$countLabel.Text='Reads:'; $countLabel.AutoSize=$true; $top.Controls.Add($countLabel)
$counts=New-Object Windows.Forms.NumericUpDown
$counts.Minimum=1; $counts.Maximum=222; $counts.Value=100; $counts.Width=60
$top.Controls.Add($counts)
$single=New-Button 'Run selected' 110
$all=New-Button 'Self-tests' 85
$campaign=New-Button 'Live sequence' 115
$stop=New-Button 'Stop' 65
$copy=New-Button 'Copy report' 100
$clear=New-Button 'Clear' 65
$node=New-Object Windows.Forms.NumericUpDown
$node.Minimum=1; $node.Maximum=6; $node.Value=6; $node.Width=45
$nodeLabel=New-Object Windows.Forms.Label
$nodeLabel.Text='Node'; $nodeLabel.AutoSize=$true
$top.SetFlowBreak($clear,$true)
$top.Controls.Add($nodeLabel); $top.Controls.Add($node)
$confirm=New-Object Windows.Forms.CheckBox
$confirm.Text='Inhibition and cutoff verified. Selected node and Tiva only (silent monitor requires vendor bus with ACK peer).'
$confirm.AutoSize=$true; $top.Controls.Add($confirm)
$status=New-Object Windows.Forms.Label
$status.Dock='Top'; $status.Height=28; $status.Text='Disconnected'
$status.Font=New-Object Drawing.Font('Segoe UI',10)
$grid=New-Object Windows.Forms.DataGridView
$grid.Dock='Top'; $grid.Height=310; $grid.ReadOnly=$true
$grid.AllowUserToAddRows=$false; $grid.AllowUserToDeleteRows=$false
$grid.AutoSizeColumnsMode='Fill'; $grid.RowHeadersVisible=$false
foreach($col in @('Profile','Result','Reason','Valid/planned','Attempted','Matched','LEC','Peak TEC','Peak REC','Reply us min-max','Gap us min-max')){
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
$script:file=$null
function Write-Log([string]$line) {
    if($script:file){[IO.File]::AppendAllText($script:file,$line+$nl)}
    $log.AppendText($line+$nl)
}
function Update-Controls {
    $open=$null -ne $script:serial -and $script:serial.IsOpen
    $connect.Enabled=-not $script:running
    if($open){$connect.Text='Disconnect'}else{$connect.Text='Connect'}
    $ports.Enabled=-not $open
    $canRun=$open -and $script:ready -and -not $script:running -and $confirm.Checked
    $single.Enabled=$canRun; $all.Enabled=$canRun; $campaign.Enabled=$canRun
    $node.Enabled=-not $script:running
    $stop.Enabled=$open -and $script:running
    $choice.Enabled=-not $script:running; $counts.Enabled=-not $script:running
    $clear.Enabled=-not $script:running; $confirm.Enabled=-not $script:running
}
function Send-Text([string]$line) { $script:serial.Write($line) }
function End-Queue([string]$why) {
    $script:pending=@(); $script:running=$false; $script:active=-1
    $status.Text=$why
    if ($script:file) { $status.Text+=" | "+$script:file; $script:file=$null }
    $confirm.Checked=$false
    Update-Controls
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
    $script:deadline=[DateTime]::UtcNow.AddSeconds(95)
    $status.Text="Running $($names[$script:active]) | $($script:pending.Count) remaining"
    Send-Text (("V5,{0},{1},{2}" -f $script:active,$script:joint,$script:count)+[char]10)
}
function Begin-Queue($ids) {
    if(-not $confirm.Checked -or -not $script:ready -or $script:running){return}
    $script:count=[int]$counts.Value; $script:joint=[int]$node.Value
    $dir=Join-Path $PSScriptRoot 'build'
    [void][IO.Directory]::CreateDirectory($dir)
    $script:file=Join-Path $dir ("campaign-{0:yyyyMMdd-HHmmss-fff}.log" -f (Get-Date))
    $script:pending=@($ids); $script:abort=$false; $script:running=$true
    Write-Log ("=== Campaign {0:yyyy-MM-dd HH:mm:ss} | count={1} | node {2} ===" -f (Get-Date),$script:count,$script:joint)
    Update-Controls
    try { Start-Next } catch { Request-Stop; Write-Log "START_FAILED: $_" }
}
function Handle-Line([string]$line) {
    if(-not $line){return}
    Write-Log $line
    if($line -eq 'READY,V=5,CAN_DISABLED' -or $line -eq 'READY,V=4,CAN_DISABLED') {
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
        if(!$script:running -or $script:seenStart -or !$line.StartsWith("START,profile=$script:active,node=$script:joint,")){
            Request-Stop; return
        }
        $script:seenStart=$true
        return
    }
    if($line.StartsWith('END,')) {
        $m=@{}
        foreach($part in ($line.Split(',') | Select-Object -Skip 1)){
            $kv=$part.Split('=',2); if($kv.Count -eq 2){$m[$kv[0]]=$kv[1]}
        }
        if(-not $script:running -or -not $script:seenStart -or $m.profile -ne [string]$script:active -or $m.node -ne [string]$script:joint){
            Request-Stop; return
        }
        $i=[int]$m.profile
        $row=$grid.Rows.Add([object[]]@(("J$script:joint "+$names[$i]),$m.result,$m.reason,("$($m.test_valid)/$($m.planned)"),$m.attempted,$m.confirmed_pairs,$m.lec,$m.peak_tec,$m.peak_rec,("$($m.min_reply_us)-$($m.max_reply_us)"),("$($m.min_gap_us)-$($m.max_gap_us)")))
        $planned=if($i -in @(4,11,16,21,22)){0}else{$script:count}
        $pairs=if($i -in @(4,11,16,21,22)){0}elseif($i -lt 4){$planned}else{$planned+1}
        $cntOk=if($i -in @(21,22)){$true}else{$m.planned -ceq [string]$planned -and $m.test_valid -ceq [string]$planned -and $m.attempted -ceq [string]$pairs -and $m.confirmed_pairs -ceq [string]$pairs}
        $errOk=if($i -ge 18){$true}else{$m.peak_tec -ceq '0' -and $m.peak_rec -ceq '0'}
        $ok=$m.result -ceq 'PASS' -and $m.reason -ceq 'NONE' -and $cntOk -and $errOk
        if($ok){$grid.Rows[$row].DefaultCellStyle.BackColor=[Drawing.Color]::Honeydew}
        else{$grid.Rows[$row].DefaultCellStyle.BackColor=[Drawing.Color]::MistyRose; $script:abort=$true}
        $script:active=-1
        return
    }
    if($line.StartsWith('ERR,')){Request-Stop}
}
$connect.Add_Click({
    try {
        if($script:serial -and $script:serial.IsOpen){
            $confirm.Checked=$false
            $script:serial.Close(); $script:serial.Dispose(); $script:serial=$null
            $script:ready=$false; $status.Text='Disconnected'
        }else{
            $script:serial=New-Object IO.Ports.SerialPort $ports.Text,115200,None,8,One
            $script:serial.WriteTimeout=500; $script:serial.Open()
            $script:buffer=''; $script:ready=$false
            $status.Text='Connected; waiting for READY (reset board if needed)'
            Start-Sleep -Milliseconds 150; $script:serial.DiscardInBuffer()
            Send-Text ("!?" + [char]10)
        }
    }catch{Write-Log "CONNECT_FAILED: $_"; $status.Text='Connection failed'}
    Update-Controls
})
$confirm.Add_CheckedChanged({Update-Controls})
$single.Add_Click({Begin-Queue @($choice.SelectedIndex)})
$all.Add_Click({Begin-Queue @(0,1,2,3)})
$campaign.Add_Click({Begin-Queue @(0,1,2,3,4,8,9,5,6)})
$node.Add_ValueChanged({$confirm.Checked=$false})
$choice.Add_SelectedIndexChanged({$confirm.Checked=$false})
$stop.Add_Click({Request-Stop})
$copy.Add_Click({
    try{
        $header=($grid.Columns | ForEach-Object HeaderText) -join ' | '
        $rows=@(foreach($row in $grid.Rows){ ($row.Cells | ForEach-Object Value) -join ' | ' })
        $report='Tiva CAN characterization V4'+$nl+$header+$nl+($rows -join $nl)+$nl+$nl+$log.Text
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
        $script:file=$null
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
