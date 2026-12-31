param(
    [string]$PortName = "COM8",
    [int]$BaudRate = 115200,
    [int]$ListenSeconds = 5,
    [switch]$VerifyOnly
)

$ErrorActionPreference = "Stop"

# Key IDs for u-blox ZED-F9P (Gen 9)
$Keys = @(
    [PSCustomObject]@{ Name = "CFG-USBOUTPROT-UBX";           Id = [uint32]0x10780001; Target = [byte]1 }
    [PSCustomObject]@{ Name = "CFG-MSGOUT-UBX_NAV_PVT_USB";   Id = [uint32]0x20910009; Target = [byte]1 }
    [PSCustomObject]@{ Name = "CFG-MSGOUT-UBX_RXM_SFRBX_USB"; Id = [uint32]0x20910234; Target = [byte]1 }
)

function New-UbxFrame {
    param(
        [byte]$Cls,
        [byte]$Id,
        [byte[]]$Payload = @()
    )
    $len = $Payload.Length
    $lenL = [byte]($len -band 0xFF)
    $lenH = [byte](($len -shr 8) -band 0xFF)

    $body = New-Object System.Collections.Generic.List[byte]
    $body.Add($Cls)
    $body.Add($Id)
    $body.Add($lenL)
    $body.Add($lenH)
    if ($len -gt 0) {
        $body.AddRange($Payload)
    }

    [int]$ckA = 0
    [int]$ckB = 0
    foreach ($b in $body) {
        $ckA = ($ckA + $b) -band 0xFF
        $ckB = ($ckB + $ckA) -band 0xFF
    }

    $frame = New-Object System.Collections.Generic.List[byte]
    $frame.Add(0xB5)
    $frame.Add(0x62)
    $frame.AddRange($body)
    $frame.Add([byte]$ckA)
    $frame.Add([byte]$ckB)
    return $frame.ToArray()
}

function Read-UbxFrames {
    param(
        [System.IO.Ports.SerialPort]$Port,
        [int]$TimeoutMs = 1500,
        [scriptblock]$StopCondition = $null
    )
    $buf = New-Object System.Collections.Generic.List[byte]
    $frames = New-Object System.Collections.Generic.List[object]
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $tmp = New-Object byte[] 4096

    while ($sw.ElapsedMilliseconds -lt $TimeoutMs) {
        if ($Port.BytesToRead -gt 0) {
            $n = $Port.Read($tmp, 0, [Math]::Min($tmp.Length, $Port.BytesToRead))
            for ($i = 0; $i -lt $n; $i++) {
                $buf.Add($tmp[$i])
            }

            # Parse complete UBX frames from buffer
            while ($buf.Count -ge 8) {
                # Find sync 0xB5 0x62
                $syncIdx = -1
                for ($i = 0; $i -lt ($buf.Count - 1); $i++) {
                    if ($buf[$i] -eq 0xB5 -and $buf[$i + 1] -eq 0x62) {
                        $syncIdx = $i
                        break
                    }
                }
                if ($syncIdx -lt 0) {
                    # Keep last byte in case it's 0xB5
                    if ($buf[$buf.Count - 1] -eq 0xB5) {
                        $buf.RemoveRange(0, $buf.Count - 1)
                    } else {
                        $buf.Clear()
                    }
                    break
                }
                if ($syncIdx -gt 0) {
                    $buf.RemoveRange(0, $syncIdx)
                }
                if ($buf.Count -lt 8) { break }

                $cls = $buf[2]
                $id  = $buf[3]
                $len = [int]$buf[4] + ([int]$buf[5] -shl 8)

                if ($len -gt 4096) {
                    # Bogus length, skip this sync byte
                    $buf.RemoveAt(0)
                    continue
                }

                $totalLen = 6 + $len + 2
                if ($buf.Count -lt $totalLen) {
                    break
                }

                # Verify checksum
                [int]$ckA = 0
                [int]$ckB = 0
                for ($i = 2; $i -lt (6 + $len); $i++) {
                    $ckA = ($ckA + $buf[$i]) -band 0xFF
                    $ckB = ($ckB + $ckA) -band 0xFF
                }

                if ($ckA -eq $buf[6 + $len] -and $ckB -eq $buf[6 + $len + 1]) {
                    $payload = New-Object byte[] $len
                    if ($len -gt 0) {
                        $buf.CopyTo(6, $payload, 0, $len)
                    }
                    $frameObj = [PSCustomObject]@{
                        Cls     = $cls
                        Id      = $id
                        Payload = $payload
                    }
                    $frames.Add($frameObj)
                    $buf.RemoveRange(0, $totalLen)

                    if ($null -ne $StopCondition -and (& $StopCondition $frames)) {
                        return $frames
                    }
                } else {
                    $buf.RemoveAt(0)
                }
            }
        } else {
            Start-Sleep -Milliseconds 15
        }
    }
    return $frames
}

function Parse-ValGetPayload {
    param([byte[]]$Payload)
    $result = @{}
    if ($Payload.Length -lt 4) { return $result }
    # Header: version(1), layer(1), position(2)
    $offset = 4
    while (($offset + 4) -le $Payload.Length) {
        $keyId = [BitConverter]::ToUInt32($Payload, $offset)
        $offset += 4
        $sizeCode = ($keyId -shr 28) -band 0x07
        switch ($sizeCode) {
            1 { $valLen = 1 }
            2 { $valLen = 1 }
            3 { $valLen = 2 }
            4 { $valLen = 4 }
            5 { $valLen = 8 }
            default { $valLen = 1 }
        }
        if (($offset + $valLen) -gt $Payload.Length) { break }
        if ($valLen -eq 1) {
            $val = $Payload[$offset]
        } elseif ($valLen -eq 2) {
            $val = [BitConverter]::ToUInt16($Payload, $offset)
        } elseif ($valLen -eq 4) {
            $val = [BitConverter]::ToUInt32($Payload, $offset)
        } else {
            $val = [BitConverter]::ToUInt64($Payload, $offset)
        }
        $result[$keyId] = $val
        $offset += $valLen
    }
    return $result
}

function Get-LayerValues {
    param(
        [System.IO.Ports.SerialPort]$Port,
        [byte]$LayerIndex
    )
    $payload = New-Object System.Collections.Generic.List[byte]
    $payload.Add(0x00)        # version
    $payload.Add($LayerIndex) # 0=RAM, 1=BBR, 2=Flash
    $payload.Add(0x00)        # position L
    $payload.Add(0x00)        # position H
    foreach ($k in $Keys) {
        $payload.AddRange([BitConverter]::GetBytes([uint32]$k.Id))
    }

    $Port.DiscardInBuffer()
    $req = New-UbxFrame -Cls 0x06 -Id 0x8B -Payload $payload.ToArray()
    $Port.Write($req, 0, $req.Length)

    $frames = Read-UbxFrames -Port $Port -TimeoutMs 2000 -StopCondition {
        param($fs)
        $hasValGet = $false
        $hasAck = $false
        foreach ($f in $fs) {
            if ($f.Cls -eq 0x06 -and $f.Id -eq 0x8B) { $hasValGet = $true }
            if ($f.Cls -eq 0x05 -and ($f.Id -eq 0x01 -or $f.Id -eq 0x00) -and $f.Payload.Length -ge 2 -and $f.Payload[0] -eq 0x06 -and $f.Payload[1] -eq 0x8B) { $hasAck = $true }
        }
        return ($hasValGet -and $hasAck)
    }

    $valMap = $null
    $ackStatus = "TIMEOUT"
    foreach ($f in $frames) {
        if ($f.Cls -eq 0x06 -and $f.Id -eq 0x8B) {
            $valMap = Parse-ValGetPayload -Payload $f.Payload
        } elseif ($f.Cls -eq 0x05 -and $f.Payload.Length -ge 2 -and $f.Payload[0] -eq 0x06 -and $f.Payload[1] -eq 0x8B) {
            $ackStatus = if ($f.Id -eq 0x01) { "ACK" } else { "NAK" }
        }
    }
    return [PSCustomObject]@{ Ack = $ackStatus; Values = $valMap }
}

$port = New-Object System.IO.Ports.SerialPort $PortName, $BaudRate, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$port.ReadTimeout = 500
$port.WriteTimeout = 1000
$port.DtrEnable = $true
$port.RtsEnable = $true

try {
    Write-Output "Opening $PortName..."
    $port.Open()
    Start-Sleep -Milliseconds 200

    # 1. Poll UBX-MON-VER (0x0A 0x04) to confirm device identity
    $port.DiscardInBuffer()
    $monVerReq = New-UbxFrame -Cls 0x0A -Id 0x04
    $port.Write($monVerReq, 0, $monVerReq.Length)
    $verFrames = Read-UbxFrames -Port $port -TimeoutMs 1500 -StopCondition {
        param($fs)
        foreach ($f in $fs) { if ($f.Cls -eq 0x0A -and $f.Id -eq 0x04) { return $true } }
        return $false
    }
    $monVer = $verFrames | Where-Object { $_.Cls -eq 0x0A -and $_.Id -eq 0x04 } | Select-Object -First 1
    if ($null -ne $monVer -and $monVer.Payload.Length -ge 40) {
        $swVer = [System.Text.Encoding]::ASCII.GetString($monVer.Payload, 0, 30).Trim([char]0)
        $hwVer = [System.Text.Encoding]::ASCII.GetString($monVer.Payload, 30, 10).Trim([char]0)
        Write-Output "=== Device Info (UBX-MON-VER) ==="
        Write-Output "SW Version : $swVer"
        Write-Output "HW Version : $hwVer"
        $extOff = 40
        while (($extOff + 30) -le $monVer.Payload.Length) {
            $ext = [System.Text.Encoding]::ASCII.GetString($monVer.Payload, $extOff, 30).Trim([char]0)
            if ($ext) { Write-Output "Extension  : $ext" }
            $extOff += 30
        }
    } else {
        Write-Output "WARNING: No UBX-MON-VER reply received."
    }

    # 2. Read BEFORE values from RAM
    Write-Output "`n=== Before Configuration (RAM) ==="
    $before = Get-LayerValues -Port $port -LayerIndex 0
    Write-Output "VALGET(RAM) Status: $($before.Ack)"
    if ($null -ne $before.Values) {
        foreach ($k in $Keys) {
            $v = if ($before.Values.ContainsKey($k.Id)) { $before.Values[$k.Id] } else { "MISSING" }
            Write-Output ("  {0,-32} (0x{1:X8}) = {2}" -f $k.Name, $k.Id, $v)
        }
    }

    # 3. Send UBX-CFG-VALSET to RAM + BBR + Flash (layers = 0x07)
    if (-not $VerifyOnly) {
        Write-Output "`n=== Sending UBX-CFG-VALSET (RAM + BBR + Flash = 0x07) ==="
        $setPayload = New-Object System.Collections.Generic.List[byte]
        $setPayload.Add(0x00) # version
        $setPayload.Add(0x07) # layers: RAM(1) | BBR(2) | Flash(4)
        $setPayload.Add(0x00) # reserved0[0]
        $setPayload.Add(0x00) # reserved0[1]
        foreach ($k in $Keys) {
            $setPayload.AddRange([BitConverter]::GetBytes([uint32]$k.Id))
            $setPayload.Add($k.Target)
        }

        $port.DiscardInBuffer()
        $valSetFrame = New-UbxFrame -Cls 0x06 -Id 0x8A -Payload $setPayload.ToArray()
        $port.Write($valSetFrame, 0, $valSetFrame.Length)

        $ackFrames = Read-UbxFrames -Port $port -TimeoutMs 2500 -StopCondition {
            param($fs)
            foreach ($f in $fs) {
                if ($f.Cls -eq 0x05 -and ($f.Id -eq 0x01 -or $f.Id -eq 0x00) -and $f.Payload.Length -ge 2 -and $f.Payload[0] -eq 0x06 -and $f.Payload[1] -eq 0x8A) {
                    return $true
                }
            }
            return $false
        }
        $ack = $ackFrames | Where-Object { $_.Cls -eq 0x05 -and $_.Payload.Length -ge 2 -and $_.Payload[0] -eq 0x06 -and $_.Payload[1] -eq 0x8A } | Select-Object -First 1
        if ($null -eq $ack) {
            Write-Output "VALSET Result: NO ACK (TIMEOUT)"
        } elseif ($ack.Id -eq 0x01) {
            Write-Output "VALSET Result: UBX-ACK-ACK (SUCCESS)"
        } else {
            Write-Output "VALSET Result: UBX-ACK-NAK (REJECTED)"
        }
        Start-Sleep -Milliseconds 300
    }

    # 4. Verify all 3 layers via UBX-CFG-VALGET
    Write-Output "`n=== Verification Readback (UBX-CFG-VALGET) ==="
    $layerNames = @(
        @{ Idx = [byte]0; Name = "RAM" }
        @{ Idx = [byte]1; Name = "BBR" }
        @{ Idx = [byte]2; Name = "Flash" }
    )
    $allPass = $true
    foreach ($layer in $layerNames) {
        $res = Get-LayerValues -Port $port -LayerIndex $layer.Idx
        Write-Output "Layer [$($layer.Name)] (Ack=$($res.Ack)):"
        foreach ($k in $Keys) {
            if ($null -ne $res.Values -and $res.Values.ContainsKey($k.Id)) {
                $actual = $res.Values[$k.Id]
                $ok = ($actual -eq $k.Target)
                if (-not $ok) { $allPass = $false }
                $mark = if ($ok) { "PASS" } else { "FAIL" }
                Write-Output ("  [{0}] {1,-32} (0x{2:X8}) = {3} (expected {4})" -f $mark, $k.Name, $k.Id, $actual, $k.Target)
            } else {
                $allPass = $false
                Write-Output ("  [FAIL] {0,-32} (0x{1:X8}) = MISSING" -f $k.Name, $k.Id)
            }
        }
    }
    Write-Output ("`nOverall Config Verification: {0}" -f ($(if ($allPass) { "ALL PASS" } else { "FAILED" })))

    # 5. Listen for live UBX-NAV-PVT and UBX-RXM-SFRBX frames
    Write-Output "`n=== Live Stream Check (${ListenSeconds}s) ==="
    $port.DiscardInBuffer()
    $liveFrames = Read-UbxFrames -Port $port -TimeoutMs ($ListenSeconds * 1000)

    $pvtFrames = @($liveFrames | Where-Object { $_.Cls -eq 0x01 -and $_.Id -eq 0x07 })
    $sfrbxFrames = @($liveFrames | Where-Object { $_.Cls -eq 0x02 -and $_.Id -eq 0x13 })

    Write-Output "UBX-NAV-PVT   packets received: $($pvtFrames.Count)"
    if ($pvtFrames.Count -gt 0) {
        $lastPvt = $pvtFrames[$pvtFrames.Count - 1].Payload
        if ($lastPvt.Length -ge 92) {
            $year    = [BitConverter]::ToUInt16($lastPvt, 4)
            $month   = $lastPvt[6]
            $day     = $lastPvt[7]
            $hour    = $lastPvt[8]
            $min     = $lastPvt[9]
            $sec     = $lastPvt[10]
            $fixType = $lastPvt[20]
            $numSV   = $lastPvt[23]
            $lon     = [BitConverter]::ToInt32($lastPvt, 24) / 1e7
            $lat     = [BitConverter]::ToInt32($lastPvt, 28) / 1e7
            $hMSL    = [BitConverter]::ToInt32($lastPvt, 36) / 1000.0
            $fixMap  = @{ 0="No Fix"; 1="Dead Reckoning"; 2="2D Fix"; 3="3D Fix"; 4="GNSS+DR"; 5="Time Only" }
            $fixStr  = if ($fixMap.ContainsKey([int]$fixType)) { $fixMap[[int]$fixType] } else { "Type $fixType" }
            Write-Output ("  Latest PVT: {0:D4}-{1:D2}-{2:D2} {3:D2}:{4:D2}:{5:D2} UTC | Fix={6} | SVs={7} | Lat={8:F7}, Lon={9:F7}, Alt={10:F2}m" -f $year, $month, $day, $hour, $min, $sec, $fixStr, $numSV, $lat, $lon, $hMSL)
        }
    }

    Write-Output "UBX-RXM-SFRBX packets received: $($sfrbxFrames.Count)"
    if ($sfrbxFrames.Count -gt 0) {
        $gnssMap = @{ 0="GPS"; 1="SBAS"; 2="Galileo"; 3="BeiDou"; 5="QZSS"; 6="GLONASS" }
        $grouped = $sfrbxFrames | Group-Object {
            $gid = [int]$_.Payload[0]
            if ($gnssMap.ContainsKey($gid)) { $gnssMap[$gid] } else { "GNSS($gid)" }
        }
        foreach ($g in $grouped) {
            $svs = ($g.Group | ForEach-Object { [int]$_.Payload[1] } | Sort-Object -Unique) -join ","
            Write-Output ("  {0,-8}: {1} subframes (svIds: {2})" -f $g.Name, $g.Count, $svs)
        }
    } else {
        Write-Output "  (No SFRBX subframes in ${ListenSeconds}s - if Fix=No Fix / indoor, place antenna outdoors to receive satellite broadcast subframes.)"
    }
} finally {
    if ($port.IsOpen) {
        $port.Close()
        Write-Output "`nClosed $PortName."
    }
    $port.Dispose()
}
