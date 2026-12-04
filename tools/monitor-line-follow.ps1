[CmdletBinding()]
param(
    [string]$PortName = 'COM11',
    [int]$BaudRate = 115200
)

$ErrorActionPreference = 'Stop'

# 中文注释：此脚本只读串口，不发送任何命令；关闭 DTR/RTS，避免打开串口时复位 NUCLEO。
$serial = [System.IO.Ports.SerialPort]::new(
    $PortName,
    $BaudRate,
    [System.IO.Ports.Parity]::None,
    8,
    [System.IO.Ports.StopBits]::One
)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 250
$serial.DtrEnable = $false
$serial.RtsEnable = $false

# 中文注释：采集日志写入系统临时目录，避免把现场串口数据误加到仓库。
$logTimestamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$script:logPath = Join-Path $env:TEMP "line-follow-monitor-$logTimestamp.log"
$script:writer = $null
$script:sessionStarted = Get-Date
$script:lastReceive = $null
$script:lastState = $null
$script:stateSince = $null
$script:lastRaw = $null
$script:lastBlack = $null
$script:lastL2Fix = $null
$script:lastB1 = $null
$script:lastPosition = $null
$script:lastPwmLeft = $null
$script:lastPwmRight = $null
$script:lastFrame = '<尚未收到完整传感器帧>'
$script:rxNumber = 0
$script:gapReported = $false
$script:counts = @{
    lines = 0
    frames = 0
    stateChanges = 0
    rawChanges = 0
    b1Presses = 0
    b1Releases = 0
    pwmStarts = 0
    pwmStops = 0
    i2cErrors = 0
    stopEvents = 0
    startEvents = 0
    startTSeen = 0
    finishEvents = 0
}
$script:stateFrameCounts = @{}

function Write-MonitorRecord {
    param(
        [Parameter(Mandatory = $true)][string]$Kind,
        [Parameter(Mandatory = $true)][string]$Message
    )

    $stamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff'
    $record = "[$stamp][$Kind] $Message"
    Write-Host $record
    if ($null -ne $script:writer) {
        $script:writer.WriteLine($record)
    }
}

function Format-Pattern {
    param([int]$Value)

    # 中文注释：固定输出 bit7 到 bit0；当前配置中该顺序对应车体左侧 L1 到右侧 L8。
    return [Convert]::ToString($Value, 2).PadLeft(8, '0')
}

function Write-FrameDetails {
    param(
        [string]$Line,
        [datetime]$ReceivedAt
    )

    $pattern = 'state=(?<state>\S+)\s+raw=0x(?<raw>[0-9A-Fa-f]{1,2})\s+black=0x(?<black>[0-9A-Fa-f]{1,2})\s+l2fix=(?<l2fix>\d+)\s+count=(?<count>\d+)\s+b1=(?<b1>\d+)\s+pos=(?<pos>-?\d+)\s+pwmL=(?<pwmL>\d+)\s+pwmR=(?<pwmR>\d+)'
    $match = [regex]::Match($Line, $pattern)
    if (-not $match.Success) {
        return $false
    }

    $state = $match.Groups['state'].Value
    $raw = [Convert]::ToInt32($match.Groups['raw'].Value, 16)
    $black = [Convert]::ToInt32($match.Groups['black'].Value, 16)
    $l2fix = [int]$match.Groups['l2fix'].Value
    $blackCount = [int]$match.Groups['count'].Value
    $b1 = [int]$match.Groups['b1'].Value
    $position = [int]$match.Groups['pos'].Value
    $pwmLeft = [int]$match.Groups['pwmL'].Value
    $pwmRight = [int]$match.Groups['pwmR'].Value
    $script:rxNumber++
    $script:counts.frames++
    if (-not $script:stateFrameCounts.ContainsKey($state)) {
        $script:stateFrameCounts[$state] = 0
    }
    $script:stateFrameCounts[$state]++

    $deltaText = '首帧'
    if ($null -ne $script:lastReceive) {
        $deltaMs = [int][Math]::Round(($ReceivedAt - $script:lastReceive).TotalMilliseconds)
        $deltaText = "帧间隔=${deltaMs}ms"
        if ($deltaMs -gt 250) {
            Write-MonitorRecord 'RX_GAP' "帧间隔 ${deltaMs}ms，超过正常约 100ms 的日志周期。"
        }
    }
    if ($script:gapReported) {
        $gapStart = if ($null -ne $script:lastReceive) { $script:lastReceive } else { $script:sessionStarted }
        $gapDuration = [int][Math]::Round(($ReceivedAt - $gapStart).TotalMilliseconds)
        Write-MonitorRecord 'RX_RECOVERED' "收到新帧，前一段串口静默约 ${gapDuration}ms。"
    }

    if ($null -eq $script:lastState -or $state -ne $script:lastState) {
        if ($null -ne $script:lastState) {
            $dwellMs = [int][Math]::Round(($ReceivedAt - $script:stateSince).TotalMilliseconds)
            Write-MonitorRecord 'STATE' "$($script:lastState) -> $state；上一状态停留 ${dwellMs}ms。"
            $script:counts.stateChanges++
        } else {
            Write-MonitorRecord 'STATE' "首次观测状态：$state。"
        }
        $script:lastState = $state
        $script:stateSince = $ReceivedAt
    }

    if ($null -ne $script:lastRaw -and ($raw -ne $script:lastRaw -or $black -ne $script:lastBlack)) {
        Write-MonitorRecord 'SENSOR' ("raw 0x{0:X2}->{1:X2} [{2}->{3}]；black 0x{4:X2}->{5:X2} [{6}->{7}]；count={8} l2fix={9}" -f `
            $script:lastRaw, $raw, (Format-Pattern $script:lastRaw), (Format-Pattern $raw), `
            $script:lastBlack, $black, (Format-Pattern $script:lastBlack), (Format-Pattern $black), `
            $blackCount, $l2fix)
        $script:counts.rawChanges++
    }

    if ($null -ne $script:lastB1 -and $b1 -ne $script:lastB1) {
        if ($b1 -eq 1) {
            Write-MonitorRecord 'B1' '按下沿：b1=1（固件定义为按下）。'
            $script:counts.b1Presses++
        } else {
            Write-MonitorRecord 'B1' '松开沿：b1=0。'
            $script:counts.b1Releases++
        }
    }

    if ($null -ne $script:lastPosition -and $position -ne $script:lastPosition) {
        Write-MonitorRecord 'POSITION' "循线位置 $($script:lastPosition) -> $position。"
    }

    $currentOn = ($pwmLeft -gt 0 -or $pwmRight -gt 0)
    if ($null -eq $script:lastPwmLeft -or $null -eq $script:lastPwmRight) {
        if ($currentOn) {
            Write-MonitorRecord 'PWM_INITIAL' "首次读到帧时 PWM 已非零：L=$pwmLeft‰ R=$pwmRight‰；这是固件命令值，不是电机端实测电压/电流。"
            $script:counts.pwmStarts++
        }
    } elseif ($pwmLeft -ne $script:lastPwmLeft -or $pwmRight -ne $script:lastPwmRight) {
        $previousOn = ($script:lastPwmLeft -gt 0 -or $script:lastPwmRight -gt 0)
        if (-not $previousOn -and $currentOn) {
            Write-MonitorRecord 'PWM_ON' "首次出现非零 PWM：L=$pwmLeft‰ R=$pwmRight‰。这是固件命令值，不是电机端实测电压/电流。"
            $script:counts.pwmStarts++
        } elseif ($previousOn -and -not $currentOn) {
            Write-MonitorRecord 'PWM_OFF' '左右 PWM 均回到 0‰。'
            $script:counts.pwmStops++
        } else {
            Write-MonitorRecord 'PWM_CHANGE' ("L {0}->{1}‰，R {2}->{3}‰。" -f `
                $script:lastPwmLeft, $pwmLeft, $script:lastPwmRight, $pwmRight)
        }
    }

    $stateAgeMs = [int][Math]::Round(($ReceivedAt - $script:stateSince).TotalMilliseconds)
    $b1Text = if ($b1 -eq 1) { '按下' } else { '松开' }
    $lineSummary = ("RX#{0:D5} {1} state={2} stateAge={3}ms raw=0x{4:X2}[{5}] black=0x{6:X2}[{7}] l2fix={8} count={9} b1={10}({11}) pos={12} pwmL={13}‰ pwmR={14}‰" -f `
        $script:rxNumber, $deltaText, $state, $stateAgeMs, $raw, (Format-Pattern $raw), `
        $black, (Format-Pattern $black), $l2fix, $blackCount, $b1, $b1Text, `
        $position, $pwmLeft, $pwmRight)
    Write-MonitorRecord 'FRAME' $lineSummary

    $script:lastState = $state
    $script:lastRaw = $raw
    $script:lastBlack = $black
    $script:lastL2Fix = $l2fix
    $script:lastB1 = $b1
    $script:lastPosition = $position
    $script:lastPwmLeft = $pwmLeft
    $script:lastPwmRight = $pwmRight
    $script:lastReceive = $ReceivedAt
    $script:gapReported = $false
    $script:lastFrame = $lineSummary
    return $true
}

function Write-SessionSummary {
    $duration = [int][Math]::Round(((Get-Date) - $script:sessionStarted).TotalSeconds)
    $stateCounts = if ($script:stateFrameCounts.Count -gt 0) {
        ($script:stateFrameCounts.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join ', '
    } else {
        '无'
    }

    Write-MonitorRecord 'SUMMARY' ("监听时长=${duration}s；接收行=$($script:counts.lines)，解析帧=$($script:counts.frames)，状态变化=$($script:counts.stateChanges)，传感器变化=$($script:counts.rawChanges)，B1按下/松开=$($script:counts.b1Presses)/$($script:counts.b1Releases)，PWM启动/归零=$($script:counts.pwmStarts)/$($script:counts.pwmStops)，I2C错误=$($script:counts.i2cErrors)，STOP事件=$($script:counts.stopEvents)，START=$($script:counts.startEvents)，START_T_SEEN=$($script:counts.startTSeen)，FINISH_T=$($script:counts.finishEvents)。")
    Write-MonitorRecord 'SUMMARY' "各状态收到帧数：$stateCounts。"
    Write-MonitorRecord 'SUMMARY' "最后一帧：$($script:lastFrame)"
    Write-MonitorRecord 'SUMMARY' "完整日志：$($script:logPath)"
}

try {
    $serial.Open()
    $script:writer = [System.IO.StreamWriter]::new(
        $script:logPath,
        $false,
        [System.Text.UTF8Encoding]::new($false)
    )
    $script:writer.AutoFlush = $true
    $queuedBytes = $serial.BytesToRead
    Write-MonitorRecord 'INFO' "只读监听已启动：$PortName @ $BaudRate baud, 8N1；DTR/RTS 已关闭；不会发送串口数据。"
    Write-MonitorRecord 'INFO' "固件每约 100ms 输出一帧；raw/black 位图按 bit7 到 bit0 显示，当前配置对应 L1 到 L8。"
    Write-MonitorRecord 'INFO' "打开时串口队列有 $queuedBytes 个旧字节；将清掉队列，避免把打开前的帧误当成新采样。"
    Write-MonitorRecord 'INFO' "日志文件：$script:logPath；测试结束按 Ctrl+C，脚本会输出汇总。"
    $serial.DiscardInBuffer()

    while ($true) {
        try {
            $line = $serial.ReadLine().Trim()
            $receivedAt = Get-Date
            if ([string]::IsNullOrWhiteSpace($line)) {
                continue
            }

            $script:counts.lines++
            if (-not (Write-FrameDetails -Line $line -ReceivedAt $receivedAt)) {
                Write-MonitorRecord 'RAW' $line
                if ($line -match 'I2C_ERR\s+stage=(?<stage>\S+)\s+code=(?<code>\S+)') {
                    $script:counts.i2cErrors++
                    Write-MonitorRecord 'I2C_ERROR' "stage=$($Matches.stage) code=$($Matches.code)"
                }
                if ($line -match 'START;') {
                    $script:counts.startEvents++
                    Write-MonitorRecord 'START_EVENT' '固件接受 B1 启动请求。'
                }
                if ($line -match 'START_T_SEEN') {
                    $script:counts.startTSeen++
                    Write-MonitorRecord 'START_T' '固件识别到起点 T。'
                }
                if ($line -match 'STOP\s+state=') {
                    $script:counts.stopEvents++
                    Write-MonitorRecord 'STOP_EVENT' '固件进入停止或故障锁定状态。'
                }
                # 中文注释：只识别固件明确的 FINISH_T 事件，避免把 START 行里的提示文字误报为结束。
                if ($line -match 'FINISH_T;|STOP\s+state=FINISHED') {
                    $script:counts.finishEvents++
                    Write-MonitorRecord 'FINISH_EVENT' '固件日志包含结束标志。'
                }
            } else {
                Write-MonitorRecord 'RAW_FRAME' $line
            }
        }
        catch [System.TimeoutException] {
            if (-not $script:gapReported) {
                $gapStart = if ($null -ne $script:lastReceive) { $script:lastReceive } else { $script:sessionStarted }
                $silenceMs = [int][Math]::Round(((Get-Date) - $gapStart).TotalMilliseconds)
                if ($silenceMs -ge 1000) {
                    Write-MonitorRecord 'NO_RX' "已 ${silenceMs}ms 没有收到完整新帧；可能是串口断开、固件停止输出或波特率不符。"
                    $script:gapReported = $true
                }
            }
        }
    }
}
finally {
    try {
        Write-SessionSummary
    } finally {
        if ($serial.IsOpen) {
            $serial.Close()
        }
        $serial.Dispose()
        if ($null -ne $script:writer) {
            $script:writer.Dispose()
        }
    }
}
