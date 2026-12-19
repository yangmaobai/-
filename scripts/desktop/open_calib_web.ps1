Add-Type -AssemblyName System.Windows.Forms

$candidates = @("10.4.231.1", "10.4.232.1")
$targetUrl = $null

foreach ($ip in $candidates) {
    try {
        $tcp = New-Object System.Net.Sockets.TcpClient
        $iar = $tcp.BeginConnect($ip, 8090, $null, $null)
        if ($iar.AsyncWaitHandle.WaitOne(800, $false) -and $tcp.Connected) {
            $tcp.EndConnect($iar)
            $tcp.Close()
            $targetUrl = "http://${ip}:8090/desktop"
            break
        }
        $tcp.Close()
    } catch { }
}

if ($targetUrl) {
    Start-Process $targetUrl
} else {
    # Check if USB link is reachable at all to give a clearer hint
    $usbOk = $false
    foreach ($ip in $candidates) {
        if (Test-Connection -ComputerName $ip -Count 1 -Quiet -ErrorAction SilentlyContinue) {
            $usbOk = $true
            break
        }
    }
    if ($usbOk) {
        [System.Windows.Forms.MessageBox]::Show(
            "已连上 MaixCAM，但「网页标定」应用还没打开。`n`n请先在 MaixCAM 屏幕上打开「网页标定」，然后再双击桌面上的「网页标定」快捷方式。",
            "网页标定",
            [System.Windows.Forms.MessageBoxButtons]::OK,
            [System.Windows.Forms.MessageBoxIcon]::Information
        ) | Out-Null
    } else {
        [System.Windows.Forms.MessageBox]::Show(
            "未检测到 MaixCAM 的 USB 连接。`n`n请确认 MaixCAM 已通过 USB 线连好电脑并已开机进入桌面，然后再试。",
            "网页标定",
            [System.Windows.Forms.MessageBoxButtons]::OK,
            [System.Windows.Forms.MessageBoxIcon]::Warning
        ) | Out-Null
    }
}