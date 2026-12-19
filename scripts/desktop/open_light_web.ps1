Add-Type -AssemblyName System.Windows.Forms

$candidates = @("10.4.231.1", "10.4.232.1")
$port = 8093

function Test-TcpPort([string]$ip, [int]$p) {
    try {
        $tcp = New-Object System.Net.Sockets.TcpClient
        $iar = $tcp.BeginConnect($ip, $p, $null, $null)
        if ($iar.AsyncWaitHandle.WaitOne(700, $false) -and $tcp.Connected) {
            $tcp.EndConnect($iar)
            $tcp.Close()
            return $true
        }
        $tcp.Close()
    } catch { }
    return $false
}

$targetUrl = $null
foreach ($ip in $candidates) {
    if (Test-TcpPort $ip $port) {
        $targetUrl = "http://${ip}:${port}/"
        break
    }
}

if (-not $targetUrl) {
    # If camera is connected via USB, auto-start light_web.py on MaixCAM (no UART/camera conflict)
    $usbIp = $null
    foreach ($ip in $candidates) {
        if (Test-Connection -ComputerName $ip -Count 1 -Quiet -ErrorAction SilentlyContinue) {
            $usbIp = $ip
            break
        }
    }
    if ($usbIp) {
        $ap = [System.IO.Path]::GetTempFileName() + ".cmd"
        try {
            if (-not $env:MAIXCAM_PASS) { throw "请先设置环境变量 MAIXCAM_PASS（MaixCAM SSH 密码）或配置 SSH 免密登录" }; Set-Content -Path $ap -Value ("@echo " + $env:MAIXCAM_PASS) -Encoding ASCII
            $env:SSH_ASKPASS = $ap
            $env:SSH_ASKPASS_REQUIRE = "force"
            $env:DISPLAY = "1"
            & ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 "root@$usbIp" "pgrep -f '[l]ight_web.py' >/dev/null 2>&1 || (setsid python3 -u /root/sorting/light_web.py --port 8093 >/tmp/light_web.log 2>&1 </dev/null &)" | Out-Null
        } finally {
            Remove-Item -Force -ErrorAction SilentlyContinue $ap
        }
        for ($i = 0; $i -lt 10; $i++) {
            Start-Sleep -Milliseconds 300
            if (Test-TcpPort $usbIp $port) {
                $targetUrl = "http://${usbIp}:${port}/"
                break
            }
        }
    }
}

if ($targetUrl) {
    Start-Process $targetUrl
} else {
    [System.Windows.Forms.MessageBox]::Show(
        "未检测到 MaixCAM 连接，或补光灯服务未能启动。`n`n请确认 MaixCAM 已通过 USB 线连好电脑并已开机进入桌面，然后再双击重试。",
        "补光灯调节",
        [System.Windows.Forms.MessageBoxButtons]::OK,
        [System.Windows.Forms.MessageBoxIcon]::Warning
    ) | Out-Null
}
