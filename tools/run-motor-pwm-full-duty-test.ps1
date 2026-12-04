[CmdletBinding()]
param(
    [string]$PortName = 'COM11',
    [int]$BaudRate = 115200
)

$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new(
    $PortName,
    $BaudRate,
    [System.IO.Ports.Parity]::None,
    8,
    [System.IO.Ports.StopBits]::One
)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 300
$serial.DtrEnable = $false
$serial.RtsEnable = $false

# 中文注释：日志放在系统临时目录，不把电机测试记录混入项目文件。
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$script:logPath = Join-Path $env:TEMP "motor-pwm-full-duty-$stamp.log"
$script:writer = $null

function Write-DiagnosticLog {
    param(
        [Parameter(Mandatory = $true)][string]$Kind,
        [Parameter(Mandatory = $true)][string]$Message
    )

    $record = "[$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss.fff')][$Kind] $Message"
    Write-Host $record
    if ($null -ne $script:writer) {
        $script:writer.WriteLine($record)
    }
}

function Read-LineUntil {
    param(
        [Parameter(Mandatory = $true)][string]$Pattern,
        [Parameter(Mandatory = $true)][int]$TimeoutSeconds
    )

    $deadline = (Get-Date).AddSeconds($TimeoutSeconds)
    while ((Get-Date) -lt $deadline) {
        try {
            $line = $serial.ReadLine().Trim()
            if (-not [string]::IsNullOrWhiteSpace($line)) {
                Write-DiagnosticLog 'RX' $line
                if ($line -match $Pattern) {
                    return $line
                }
            }
        }
        catch [System.TimeoutException] {
            # 中文注释：短读超时只为允许循环检查总期限，不代表 MCU 故障。
        }
    }

    return $null
}

function Invoke-ArmedPulse {
    param([Parameter(Mandatory = $true)][ValidateSet('A', 'B')][string]$Channel)

    Write-DiagnosticLog 'TX' 'ARM'
    $serial.WriteLine('ARM')
    # 中文注释：只有明确带 1000permille 标识的回复才是本诊断固件；ARM 本身不会驱动电机。
    $armedLine = Read-LineUntil -Pattern '^ARMED 5s; send A or B; PWM 1000permille$' -TimeoutSeconds 2
    if ($null -eq $armedLine) {
        throw '未确认 1000permille PWM 对照固件；A/B 点动命令未发送。'
    }

    Write-DiagnosticLog 'TX' $Channel
    $serial.WriteLine($Channel)
    $startLine = Read-LineUntil -Pattern ("^$($Channel)_START") -TimeoutSeconds 2
    if ($null -eq $startLine) {
        throw "未收到 $Channel 的启动确认。"
    }

    $doneLine = Read-LineUntil -Pattern ("^$($Channel)_DONE") -TimeoutSeconds 3
    if ($null -eq $doneLine) {
        throw "$Channel 脉冲没有收到归零确认；请关闭 AT8236 的 VM 电源。"
    }
    Write-DiagnosticLog 'RESULT' "$Channel 通道脉冲结束，固件确认 PWM 已归零。"
}

try {
    $script:writer = [System.IO.StreamWriter]::new(
        $script:logPath,
        $false,
        [System.Text.UTF8Encoding]::new($false)
    )
    $script:writer.AutoFlush = $true

    $serial.Open()
    Write-DiagnosticLog 'INFO' "已打开 $PortName @ $BaudRate baud，DTR/RTS 关闭。"
    Write-DiagnosticLog 'INFO' "测试流程：逐个驱动右轮 A、左轮 B，各输出 1000‰ PWM、200ms；先核验固件版本。"
    Write-DiagnosticLog 'INFO' "测试记录：$script:logPath"

    $confirmation = Read-Host '确认车架已稳固架起、两个驱动轮离地且 VM 已开启后，输入 RUN。随后脚本会用 ARM 回复核验诊断固件'
    if ($confirmation -cne 'RUN') {
        Write-DiagnosticLog 'CANCELLED' '未输入 RUN；没有发送串口命令。'
        return
    }

    Invoke-ArmedPulse -Channel 'A'
    Start-Sleep -Milliseconds 1000
    Invoke-ArmedPulse -Channel 'B'
    Write-DiagnosticLog 'DONE' '两路测试均完成；A=右轮，B=左轮。'
}
finally {
    if ($serial.IsOpen) {
        $serial.Close()
    }
    $serial.Dispose()
    if ($null -ne $script:writer) {
        $script:writer.Dispose()
    }
}
