# fr9_sim.ps1
#
# Plays the fr9 logger for a frtag3 PRIMARY on the bench, over the tag's debug
# UART (the ST-LINK's virtual COM port), so the primary's whole logger flow -
# RDY, time sync, settings, the AT+BLOG discovery upload, the firmware check -
# can be exercised before a daughter board ever sits in an fr9. Written for the
# first V3 RevA primary (2026-12-09), which had no fr9 to plug into.
#
# Needs a tag image built with FR9_LINK_ON_DEBUG_UART (fr_app/inc/config/
# build_config.h). That option frames the link on the debug UART:
#
#   tag -> PC   "@FR+"           PA0 rose: a session request (answer RDY)
#               "@FR-"           PA0 fell: the tag released the logger
#               "@FR>AT+..."     an AT command
#               "@FR#<hex>"      raw bytes (the AT+BLOG payload)
#   PC -> tag   "@<text>"        arrives at the tag as "<text>\r\n"
#               "@#<hex>"        arrives as raw bytes
#
# Any other line the tag prints is its debug log and is shown as it is. Lines
# typed at this console (when it is an interactive console) go to the tag
# unchanged, so the kernel commands work as on any terminal - but a kernel
# command opens a kernel session, and that stops whatever the tag was doing,
# campaign included.
#
# What this fr9 answers, and how its answers relate to the real one
# (../fr9_application/fr_app/src/frtag.c):
#   RDY          "RDY,B" ~0.3 s after "@FR+" (the real fr9 takes about 1 s);
#                ",B" says the logger accepts AT+BLOG.
#   AT+TSREQ     the PC's current UTC as 10 digits, which is what the fr9 sends.
#   AT+SETREQ    "<interval>,<basic>,<gps>,<lorawan>,<leds>" from the
#                -Interval/-Gps/-LoRaWan/-Leds parameters (basic is always 0 -
#                frtag3 has no basic mode).
#   AT+BLOG      "Logger ready", collects the payload, checks its length and
#                CRC-16/CCITT-FALSE, prints the header and every record, and
#                answers "OK" or "ERR". -BlogVerdict ERR forces an ERR to
#                exercise the tag's retry.
#   AT+FWCHECK   "+FWCHECK: OK".  AT+FWDONE "OK" (the verdict is logged).
#   AT+FWREQ     "FW,NONE", or with -FwBin "FW,<ver>,<bytes>,<xor8>": the
#                version is read from the image's own .fw_info (offset 0x200,
#                three uint16 major/minor/patch, ver = M*10000 + m*100 + p)
#                and the XOR-8 is over the whole file, as the fr9 serves it.
#                The tag only fetches it when that version is newer than the
#                one it runs.
#   AT+FWGET     "<off>,<len>": the file bytes as "@#" hex lines, then
#                "FB,<off>,<xor8 of the block>". Each "@#" line carries
#                -FwLineBytes bytes (default 14): the tag reads the debug UART
#                into FrKernel's 32-byte line buffer (FRKERNEL_LINE_BUF_LEN),
#                and "@#" + 28 hex digits is the most that fits. The lines are
#                paced -FwLineGapMs apart so the tag's 128-byte RX ring, which
#                a low-priority task drains, cannot overrun.
#
# Examples
#   .\fr9_sim.ps1                         run until Ctrl+C
#   .\fr9_sim.ps1 -Reset                  reset the tag over SWD first, so its
#                                         boot campaign runs against this fr9
#   .\fr9_sim.ps1 -Seconds 90 -Reset -LogFile sim.log
#   .\fr9_sim.ps1 -Interval 30 -Leds 0    settings the fr9 hands out
#   .\fr9_sim.ps1 -FwBin frtag3.bin       offer this image for OTA
#   .\fr9_sim.ps1 -Port COM8 -StlinkSn 0671FF485277504867131733 -Reset
#                                         a second tag on its own ST-LINK
#   .\fr9_sim.ps1 -CmdFile cmd.txt -LogFile sim.log
#                                         unattended: every line appended to
#                                         cmd.txt goes to the tag as if typed
#                                         (for a script or another process
#                                         driving the bench, where the console
#                                         is not interactive)

param(
    [string] $Port = 'COM5',
    [int]    $Baud = 115200,
    [int]    $Seconds = 0,            # 0 = until Ctrl+C
    [switch] $Reset,                  # SWD hardware reset before listening
    [int]    $Interval = 15,          # AT+SETREQ: wake interval, minutes
    [ValidateSet(0, 1)] [int] $Gps = 1,
    [ValidateSet(0, 1)] [int] $LoRaWan = 0,
    [ValidateSet(0, 1)] [int] $Leds = 1,
    [ValidateSet('auto', 'OK', 'ERR')] [string] $BlogVerdict = 'auto',
    [int]    $RdyDelayMs = 300,
    [switch] $SimOnly,                # print only the fr9 traffic, not the debug log
    [string] $LogFile = '',
    [string] $FwBin = '',             # app-only .bin to offer on AT+FWREQ
    [ValidateRange(1, 14)] [int] $FwLineBytes = 14,
    [int]    $FwLineGapMs = 4,
    [string] $StlinkSn = '',          # which ST-LINK -Reset uses, when several are plugged in
    [string] $CmdFile = '',           # lines appended to this file go to the tag, as if typed
    [string] $Programmer = 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
)

$ErrorActionPreference = 'Stop'

# The log is written through one stream opened with FileShare.ReadWrite.
# Add-Content opened the file per line and threw "Stream was not readable"
# (ending the sim) whenever anything else had the file open to read it.
$script:LogWriter = $null
if ($LogFile) {
    $fs = New-Object System.IO.FileStream($LogFile, [System.IO.FileMode]::Create,
                                          [System.IO.FileAccess]::Write, [System.IO.FileShare]::ReadWrite)
    $script:LogWriter = New-Object System.IO.StreamWriter($fs)
    $script:LogWriter.AutoFlush = $true
}

function Write-Out([string] $text, [string] $color = '') {
    $stamp = (Get-Date).ToString('HH:mm:ss.fff')
    if ($color) { Write-Host "$stamp $text" -ForegroundColor $color } else { Write-Host "$stamp $text" }
    if ($script:LogWriter) { $script:LogWriter.WriteLine("$stamp $text") }
}

# ---- Firmware on offer (-FwBin) ----------------------------------------------

$script:Fw = $null
if ($FwBin) {
    $bytes = [IO.File]::ReadAllBytes((Resolve-Path $FwBin))
    if ($bytes.Length -lt 0x206) { throw "$FwBin is too short to hold .fw_info at 0x200" }
    $maj = [BitConverter]::ToUInt16($bytes, 0x200)
    $min = [BitConverter]::ToUInt16($bytes, 0x202)
    $pat = [BitConverter]::ToUInt16($bytes, 0x204)
    $x = 0
    foreach ($b in $bytes) { $x = $x -bxor $b }
    $script:Fw = @{ Bytes = $bytes; Ver = $maj * 10000 + $min * 100 + $pat; Text = "$maj.$min.$pat"; Xor = $x
                    Blocks = 0; Started = $null }
}

function Send-ToTag([string] $line, [string] $label = 'fr9') {
    $script:Sp.Write("$line`r")
    Write-Out ("{0,-4}> {1}" -f $label, $line) 'Cyan'
}

# CRC-16/CCITT-FALSE, the one fr_app/inc/crc16.h computes (poly 0x1021, init
# 0xFFFF, no reflection, no final xor).
function Get-Crc16([byte[]] $data) {
    $crc = 0xFFFF
    foreach ($b in $data) {
        # [int] first: PowerShell keeps a [byte] a byte through -shl, so
        # ($b -shl 8) would be 0 and the CRC silently wrong.
        $crc = $crc -bxor ([int]$b -shl 8)
        for ($i = 0; $i -lt 8; $i++) {
            if ($crc -band 0x8000) { $crc = (($crc -shl 1) -bxor 0x1021) -band 0xFFFF }
            else                   { $crc = ($crc -shl 1) -band 0xFFFF }
        }
    }
    return $crc
}

function Get-U16([byte[]] $b, [int] $o) { return [int]$b[$o] -bor ([int]$b[$o + 1] -shl 8) }
function Get-I16([byte[]] $b, [int] $o) { $v = Get-U16 $b $o; if ($v -ge 0x8000) { $v -= 0x10000 }; return $v }
function Get-U32([byte[]] $b, [int] $o) { return [BitConverter]::ToUInt32($b, $o) }
function Get-I32([byte[]] $b, [int] $o) { return [BitConverter]::ToInt32($b, $o) }

# Print an AT+BLOG payload. Layout: Farmranger.h (FR_BLOG_*) - a 12-byte
# header (ver, type, count u16, primary id u32, duration s u32), then 24-byte
# records (v3) or 26-byte ones (v4: the RSSI source id's high half appended at
# 24..25, so "via" is the full 32-bit device id).
function Show-Blog([byte[]] $p) {
    if ($p.Length -lt 12) { Write-Out "BLOG: payload too short for a header ($($p.Length) B)" 'Red'; return }
    $count = Get-U16 $p 2
    $recLen = $(if ($p[0] -ge 4) { 26 } else { 24 })
    Write-Out ("BLOG: format v{0} type {1}, {2} record(s), primary {3:X8}, discovery {4} s" -f `
        $p[0], $p[1], $count, (Get-U32 $p 4), (Get-U32 $p 8)) 'Green'
    for ($i = 0; $i -lt $count; $i++) {
        $o = 12 + $recLen * $i
        if ($o + $recLen -gt $p.Length) { Write-Out "BLOG: record $i truncated" 'Red'; break }
        $flags = $p[$o + 21]
        $via = [uint32](Get-U16 $p ($o + 16))
        if ($recLen -ge 26) { $via = $via -bor ([uint32](Get-U16 $p ($o + 24)) -shl 16) }
        Write-Out ("  [{0}] id {1:X8}  lat {2,11:F6} lon {3,11:F6}  rssi {4} dBm  bat {5} mV  via {6:X8} hops {7} wave {8} fw .{9}  {10} gps={11} moves {12}" -f `
            $i, (Get-U32 $p $o), ((Get-I32 $p ($o + 4)) / 1e6), ((Get-I32 $p ($o + 8)) / 1e6),
            (Get-I16 $p ($o + 12)), (Get-U16 $p ($o + 14)), $via,
            $p[$o + 18], $p[$o + 19], $p[$o + 20],
            $(if ($flags -band 1) { 'still' } else { 'moving' }), [int](($flags -band 2) -ne 0),
            (Get-U16 $p ($o + 22))) 'Green'
    }
}

# ---- Firmware blocks (AT+FWGET) ----------------------------------------------

# Answer one AT+FWGET: the bytes as paced "@#" lines, then the FB trailer. The
# data lines are not echoed one by one (a 170 KB image is ~12 000 of them);
# one line per block says what went out.
function Send-FwBlock([int] $off, [int] $len) {
    $f = $script:Fw
    if (-not $f) { Write-Out "FW: AT+FWGET with no -FwBin - no answer" 'Yellow'; return }
    if ($off -lt 0 -or $off -ge $f.Bytes.Length) { Write-Out "FW: AT+FWGET offset $off is past the end" 'Red'; return }
    $len = [Math]::Min($len, $f.Bytes.Length - $off)
    if (-not $f.Started) { $f.Started = Get-Date }

    $sw = [Diagnostics.Stopwatch]::StartNew()
    $x = 0
    for ($i = 0; $i -lt $len; $i += $FwLineBytes) {
        $n = [Math]::Min($FwLineBytes, $len - $i)
        $sb = New-Object System.Text.StringBuilder (2 + 2 * $n)
        [void]$sb.Append('@#')
        for ($k = 0; $k -lt $n; $k++) {
            $b = $f.Bytes[$off + $i + $k]
            $x = $x -bxor $b
            [void]$sb.Append($b.ToString('X2'))
        }
        $script:Sp.Write($sb.ToString() + "`r")
        # Busy-wait: Start-Sleep is ~15 ms granular on Windows.
        $until = $sw.ElapsedMilliseconds + $FwLineGapMs
        while ($sw.ElapsedMilliseconds -lt $until) { }
    }
    $script:Sp.Write(('@FB,{0},{1:X2}' -f $off, $x) + "`r")
    $f.Blocks++
    Write-Out ('FW: block @{0} ({1} B, xor {2:X2}) in {3} ms - {4:F0}% of {5}' -f `
        $off, $len, $x, $sw.ElapsedMilliseconds, (100.0 * ($off + $len) / $f.Bytes.Length), $f.Text) 'DarkCyan'
}

# ---- AT command handling ---------------------------------------------------

$script:Blog = $null      # @{ Len; Crc; Bytes = List[byte]; Deadline }

function Complete-Blog([string] $why) {
    $b = $script:Blog
    $script:Blog = $null
    $data = $b.Bytes.ToArray()
    $ok = $true
    if ($why) { Write-Out "BLOG: $why" 'Red'; $ok = $false }
    elseif ($data.Length -ne $b.Len) { Write-Out "BLOG: got $($data.Length) B, announced $($b.Len)" 'Red'; $ok = $false }
    else {
        $crc = Get-Crc16 $data
        if ($crc -ne $b.Crc) { Write-Out ("BLOG: CRC {0:X4}, announced {1:X4}" -f $crc, $b.Crc) 'Red'; $ok = $false }
        else { Write-Out ("BLOG: {0} B, CRC {1:X4} OK" -f $data.Length, $crc) 'Green' }
        Show-Blog $data
    }
    $verdict = $(if ($BlogVerdict -ne 'auto') { $BlogVerdict } elseif ($ok) { 'OK' } else { 'ERR' })
    Send-ToTag "@$verdict"
}

function Invoke-AtCommand([string] $cmd) {
    if ($cmd -eq 'AT+TSREQ') {
        Send-ToTag ("@{0}" -f [DateTimeOffset]::UtcNow.ToUnixTimeSeconds())
    } elseif ($cmd -eq 'AT+SETREQ') {
        Send-ToTag ("@{0},0,{1},{2},{3}" -f $Interval, $Gps, $LoRaWan, $Leds)
    } elseif ($cmd -match '^AT\+BLOG=(\d+),(\d+),([0-9A-Fa-f]{4})$') {
        if ($script:Blog) { Complete-Blog 'a new AT+BLOG arrived before the last payload was complete' }
        $script:Blog = @{
            Len = [int]$Matches[1]; Crc = [Convert]::ToInt32($Matches[3], 16)
            Bytes = New-Object System.Collections.Generic.List[byte]
            Deadline = (Get-Date).AddSeconds(5)      # the fr9's silence timeout
        }
        Write-Out ("BLOG: {0} B announced, primary fw {1}, CRC {2}" -f $Matches[1], $Matches[2], $Matches[3].ToUpper())
        Send-ToTag '@Logger ready'
    } elseif ($cmd -match '^AT\+FWCHECK=') {
        Send-ToTag '@+FWCHECK: OK'
    } elseif ($cmd -eq 'AT+FWREQ') {
        if ($script:Fw) {
            Send-ToTag ('@FW,{0},{1},{2:X2}' -f $script:Fw.Ver, $script:Fw.Bytes.Length, $script:Fw.Xor)
        } else {
            Send-ToTag '@FW,NONE'
        }
    } elseif ($cmd -match '^AT\+FWGET=(\d+),(\d+)$') {
        Send-FwBlock ([int]$Matches[1]) ([int]$Matches[2])
    } elseif ($cmd -match '^AT\+FWDONE=(\w+)') {
        $f = $script:Fw
        $took = $(if ($f -and $f.Started) { ' after {0:F0} s, {1} block(s) served' -f ((Get-Date) - $f.Started).TotalSeconds, $f.Blocks } else { '' })
        Write-Out "FW: tag reports $($Matches[1])$took" $(if ($Matches[1] -eq 'OK') { 'Green' } else { 'Red' })
        if ($f) { $f.Started = $null; $f.Blocks = 0 }
        Send-ToTag '@OK'
    } else {
        Write-Out "fr9: no answer for '$cmd'" 'Yellow'
    }
}

function Invoke-SimLine([string] $kind, [string] $body) {
    switch ($kind) {
        '+' {
            Write-Out 'tag : PA0 high - session request' 'Magenta'
            Start-Sleep -Milliseconds $RdyDelayMs
            Send-ToTag '@RDY,B'
        }
        '-' { Write-Out 'tag : PA0 low - logger released' 'Magenta' }
        '>' { Write-Out "tag > $body" 'Magenta'; Invoke-AtCommand $body.Trim() }
        '#' {
            if (-not $script:Blog) { Write-Out "tag # $($body.Length / 2) B with no AT+BLOG open" 'Yellow'; return }
            for ($i = 0; $i + 1 -lt $body.Length; $i += 2) {
                $script:Blog.Bytes.Add([Convert]::ToByte($body.Substring($i, 2), 16))
            }
            if ($script:Blog.Bytes.Count -ge $script:Blog.Len) { Complete-Blog '' }
        }
    }
}

# ---- Main loop -------------------------------------------------------------

if ($script:LogWriter) { $script:LogWriter.WriteLine("fr9_sim on $Port, $(Get-Date -Format o)") }

$script:Sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$script:Sp.NewLine = "`n"
# Latin-1 maps every byte to one char, so garbage shows as its real hex value
# instead of the ASCII decoder's "?".
$script:Sp.Encoding = [Text.Encoding]::GetEncoding(28591)
$script:Sp.ReadTimeout = 50
$script:Sp.Open()
$script:Sp.DiscardInBuffer()
Write-Out ("fr9 sim on {0}: SETREQ -> {1},0,{2},{3},{4}" -f $Port, $Interval, $Gps, $LoRaWan, $Leds) 'Green'
if ($script:Fw) {
    Write-Out ("FW: offering {0} = v{1} ({2}), {3} B, xor {4:X2}" -f `
        $FwBin, $script:Fw.Text, $script:Fw.Ver, $script:Fw.Bytes.Length, $script:Fw.Xor) 'Green'
}

if ($Reset) {
    # With several ST-LINKs plugged in, the CLI takes the first one it finds
    # unless told which - -StlinkSn names it.
    $connect = @('-c', 'port=SWD', 'mode=UR')
    if ($StlinkSn) { $connect += "sn=$StlinkSn" }
    & $Programmer @connect -hardRst | Out-Null
    Write-Out ("tag reset over SWD{0}" -f $(if ($StlinkSn) { " (ST-LINK $StlinkSn)" } else { '' })) 'Green'
}

$interactive = -not [Console]::IsInputRedirected

# -CmdFile: only what is appended after start-up is sent, so an old file does
# not replay its history into the tag.
$cmdPos = 0
if ($CmdFile) {
    if (-not (Test-Path $CmdFile)) { New-Item -ItemType File $CmdFile | Out-Null }
    $cmdPos = (Get-Item $CmdFile).Length
}
$typed = ''
$end = $(if ($Seconds -gt 0) { (Get-Date).AddSeconds($Seconds) } else { [DateTime]::MaxValue })

# Lines are split here rather than with SerialPort.ReadLine(): bytes that never
# end in "\n" (a wrong baud, a floating TX line while the tag sleeps) would sit
# in ReadLine's buffer unseen for ever. A partial line older than a second is
# shown as it is, in hex if it is not printable.
$pending = ''
$pendingSince = Get-Date
$lines = New-Object System.Collections.Generic.Queue[string]

try {
    while ((Get-Date) -lt $end) {
        $chunk = $script:Sp.ReadExisting()
        if ($chunk.Length -gt 0) {
            if ($pending.Length -eq 0) { $pendingSince = Get-Date }
            $pending += $chunk
            $nl = $pending.IndexOf("`n")
            while ($nl -ge 0) {
                $lines.Enqueue($pending.Substring(0, $nl).TrimEnd("`r"))
                $pending = $pending.Substring($nl + 1)
                $pendingSince = Get-Date
                $nl = $pending.IndexOf("`n")
            }
        } else {
            Start-Sleep -Milliseconds 20
        }
        if ($pending.Length -gt 0 -and ((Get-Date) - $pendingSince).TotalSeconds -gt 1) {
            if ($pending -match '^[\x20-\x7E\r\t]*$') { $lines.Enqueue($pending.TrimEnd("`r")) }
            else {
                $hex = ($pending.ToCharArray() | ForEach-Object { '{0:X2}' -f [int]$_ }) -join ' '
                Write-Out ("?? {0} unterminated byte(s): {1}" -f $pending.Length, $hex) 'Yellow'
            }
            $pending = ''
        }

        while ($lines.Count -gt 0) {
            $line = $lines.Dequeue()
            if ($line -match '@FR([+\->#])(.*)$') {
                Invoke-SimLine $Matches[1] $Matches[2]
            } elseif (-not $SimOnly -and $line.Trim() -ne '') {
                Write-Out "     $line"
            }
        }

        if ($script:Blog -and (Get-Date) -gt $script:Blog.Deadline) { Complete-Blog 'payload timed out' }

        if ($CmdFile) {
            $len = (Get-Item $CmdFile).Length
            if ($len -gt $cmdPos) {
                $fs = [IO.File]::Open($CmdFile, 'Open', 'Read', 'ReadWrite')
                [void]$fs.Seek($cmdPos, 'Begin')
                $rd = New-Object IO.StreamReader($fs)
                $new = $rd.ReadToEnd()
                $rd.Close()
                $cmdPos = $len
                foreach ($l in ($new -split "`n")) {
                    $l = $l.TrimEnd("`r")
                    if ($l -ne '') { Send-ToTag $l 'cmd' }
                }
            }
        }

        if ($interactive) {
            while ([Console]::KeyAvailable) {
                $k = [Console]::ReadKey($true)
                if ($k.Key -eq 'Enter') {
                    if ($typed -ne '') { Send-ToTag $typed 'you' }
                    $typed = ''
                } elseif ($k.Key -eq 'Backspace') {
                    if ($typed.Length -gt 0) { $typed = $typed.Substring(0, $typed.Length - 1) }
                } elseif ($k.KeyChar -ne [char]0) {
                    $typed += $k.KeyChar
                }
            }
        }
    }
} finally {
    $script:Sp.Close()
    Write-Out 'fr9 sim stopped' 'Green'
    if ($script:LogWriter) { $script:LogWriter.Close() }
}
