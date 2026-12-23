# provision_tag.ps1
#
# frtag3 production station: program, test, serialise and power-check one tag,
# and leave a secondary in production sleep.
#
# Station wiring
#   - ST-LINK (V3) on the tag's SWD header. Its virtual COM port carries the
#     tag's debug UART (USART2, 115200 8N1); the script finds that port on its
#     own unless -ComPort names one.
#   - Optionally an Otii Arc on the tag's battery input. Primary and
#     secondary run from the same battery type, so both are supplied at 3.8 V
#     (-SupplyV). With it the script powers the board itself, power-cycles it,
#     and measures current, driving the Arc through the Otii 3 app's TCP
#     server.
#     Without it (no Otii 3 app running, its TCP server off, no Arc, or no
#     Otii Automation licence) the run says so in a note and the board must
#     be powered some other way; every step still runs except the
#     current measurements, and resets go through the ST-LINK instead.
#
# What one run does
#   1. Programs the firmware over SWD (newest combined bootloader+app hex in
#      ..\Debug - for a primary the newest *_primary_prod.hex, for a
#      secondary the newest other one - unless -FlashHex names one; -NoFlash
#      skips it).
#   2. Reads the chip's 96-bit UID and its OTP identity slots over SWD, derives
#      the radio id (same formula as LORARADIO_u32GetUniqueId) and checks the
#      unit database: a radio id or serial already owned by another chip stops
#      the run. A chip seen before keeps its serial.
#   3. Secondary only: boots the board and lets its boot GPS fix run (up to
#      5 min), then records the tag's session summary - TTFF, peak satellites
#      and peak C/N0 - as the unit's antenna figure (GPS_* columns; recorded,
#      not judged).
#   4. Resets the board and opens a kernel session on the debug UART inside the
#      boot window, then runs the production test (kernel 'u'): live flash,
#      accelerometer, GPS and radio checks, battery and solar readings, then
#      everything switched on for -HoldS seconds while the Otii measures the
#      ALL-ON CURRENT. With an Otii the tag's battery reading is also checked
#      against the voltage the Otii is supplying.
#   5. Writes the serial number (kernel 'N') if the unit has none - only after
#      the production test passed, so a failed board does not use a serial -
#      and reads it back (kernel 'n').
#   5b. Secondary: reads the LoRaWAN DevEUI (kernel 'l') and, when the run
#      passes, adds the unit to a The Things Stack import file (see "TTN
#      import" below).
#   6. Secondary: puts the tag into production sleep (kernel 'P', persisted, so
#      the tag stays asleep through resets until its panel or a shake wakes it).
#      Primary: ends the kernel session ('x'). Both then wait for the board to
#      end its boot window and sleep. With an Otii, both then measure the SLEEP
#      CURRENT (SleepEnd_* columns). The limit applies to the floor between
#      wakes, not the average (25 uA secondary, 5 uA primary, -SleepMaxUA
#      overrides); the average and peak are logged beside it, see
#      Measure-Sleep. It is measured only here, after every
#      peripheral has been through the test, which proves that everything the
#      test switched on was switched off and de-initialised again. The
#      ST-LINK must be off the tag for it: the station stops and asks the
#      operator to unplug the ST-LINK cable at the tag, waits for a key,
#      measures, then stops again until it is plugged back in.
#   7. Resets once more and verifies the OTP record over SWD, independently of
#      what the firmware said. After that reset a secondary runs its boot GPS
#      fix again and then goes back to production sleep by itself (it is not
#      in service); with an Otii the board is switched off long before that.
#   7b. A unit that passed everything gets its label printed on the
#      Brother PT-P750W (print_label.ps1, see "Labels" below).
#   8. Switches the Otii off, appends one row to the production test log and
#      updates the unit's own folder (see "Unit folders" below).
#
# Every run is logged, including re-runs of a unit that went through before:
# the unit keeps its serial and the log gets another row with the run number.
# A full transcript of each run, UART traffic included, goes to -RunLogDir.
#
# Labels
#   print_label.ps1 fills a P-touch Editor layout and prints it through
#   Brother b-PAC; the station passes it -Role, which picks the layout. A
#   secondary (the collar tag) gets frtag3_label.lbx (logo, QR code, serial in
#   text; the QR code and the text come from one string, so they always
#   match), a primary gets Label_Prim.lbx (the serial in text only). Only a
#   unit that passed, with its serial verified in OTP, gets one.
#   -LabelLayout primary|secondary prints the other role's layout instead,
#   and -LabelSheet a sheet of it other than the layout's own (print_label.ps1
#   -Sheet), e.g. Label_Prim.lbx Sheet 6 on a secondary
#   (provision_secondary_primlabel.cmd); the reprint command keeps both. A label that does not
#   print - no b-PAC, printer off, tape out - is a note, not a failure: the
#   unit itself is good, and its folder holds print_label.cmd to print the
#   label again. -NoLabel skips printing, -LabelPrinter picks another queue
#   (e.g. 'Brother PT-P750W USB'), -LabelCopies prints more than one.
#
# Unit folders
#   Every unit the station identified gets a folder under -UnitDir, named by
#   its serial (31000001), or unserialised_<UID> while the chip holds no
#   serial yet; that folder is folded into the serial one once it has one.
#   Each run adds <stamp>_<result>_report.txt (everything this run measured
#   and decided) and <stamp>_run.log (the full transcript). The station
#   rewrites info.txt (identity and the unit's whole run history from the
#   test log), print_label.cmd (double-click to reprint the label; an optional
#   argument is the number of copies) and label.bmp (what was printed) every
#   run. notes.txt is the operator's: created once and never overwritten.
#
# The serial number is permanent (STM32WL OTP, see
# fr_app/settings/Identity_Config.h); a wrong one can only be superseded with
# -Fix, and each chip has 32 slots for that in total.
#
# Serial number format: 8 hex digits, 0xVRCNNNNN - V hardware version (3 for
# every frtag3; units with the same hardware version run the same code base),
# R hardware revision (1..F, -HwRevision, Tagskaap V3 RevA = 1), C product
# class, NNNNN unit number. The class keeps the two products apart: a primary
# is the radio add-on for the fr9, not a tag, and must never carry a number
# from the tag series.
#   secondary (tag)         C = 0..E, counted straight through as the top
#                           digit of the unit number: 31000001 .. 31EFFFFF
#   primary (radio add-on)  C = F: 31F00001 .. 31FFFFFF
# A new unit gets the next free number in its role's series and revision from
# the unit database; -Serial overrides that, but only with a serial of the
# station's -Role. The firmware refuses any other format, and refuses a serial
# whose class does not match the board's role strap.
# A chip that already holds a serial of the other series (serialised before
# the class digit existed, or on the wrong launcher) stops the run; -Fix then
# gives it the next number of its own series, using one OTP slot.
#
# The unit database is this station's own file. Two stations each with their
# own database would hand out the same numbers: run one station, or share the
# database between them (one run at a time).
#
# TTN import
#   A secondary in LoRaWAN mode only gets online once it is registered in The
#   Things Stack under its DevEUI, which only the tag can tell us. Typing those
#   in one by one is where a batch of tags would stall, so every passing
#   secondary is appended to ttn_import_<yyyyMMdd>.csv in -TtnImportDir, in the
#   Console's CSV import format (semicolon separated; Applications > your app >
#   End devices > Import end devices > CSV). Upload the day's file once, then
#   move it away; a DevEUI already in the file is not added twice.
#   The JoinEUI and AppKey come from -KeysFile, the same git-ignored
#   lorawan_keys.h the firmware was built from - build and station must use
#   the same file, or the tags join with a key TTN does not have. The import
#   file therefore holds the AppKey: it is git-ignored too and must not be
#   shared beyond the TTN upload. Pilot fleet only - see
#   lorawan_keys_template.h for the move to per-device keys.
#   Without a keys file the DevEUI is still logged, and the row is skipped
#   with a note.
#
# Requirements
#   - STM32CubeProgrammer (STM32_Programmer_CLI.exe).
#   - Firmware built with FRKERNEL_INTERFACE_UART (build_config.h; on by
#     default) - the station talks to the tag through it.
#   - Read-out protection at level 0 (SWD must be able to read UID and OTP).
#   - For power tests: the Otii 3 desktop app running on this PC with its TCP
#     server on (127.0.0.1:1905 unless -OtiiHost / -OtiiPort say otherwise),
#     the Arc connected to it, and an Otii Automation licence on the account
#     logged in to the app (see the "Otii" section further down). Otii 2's
#     otiicli is not used and cannot run beside Otii 3.
#
# Limits
#   The current limits are parameters because they belong to the board, not to
#   this script. Set them from a known-good unit before relying on them: run a
#   few golden boards, read AllOn/SleepEnd from the test log, and
#   put the limits a sensible margin outside what they measured.
#
# Examples
#   .\provision_tag.ps1 -Role secondary
#   .\provision_tag.ps1 -Role primary -NoOtii
#   .\provision_tag.ps1 -Role secondary -DryRun          (read and check only)
#   .\provision_tag.ps1 -Role secondary -Serial 31000123 -Fix
#   .\provision_tag.ps1 -Role primary -Fix               (primary holding a tag serial: next 31Fnnnnn)
#   .\provision_tag.ps1 -Role secondary -HwRevision 2    (first RevB unit: 32000001)
#
# Exit code 0 when every check passed, 1 otherwise.

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('secondary', 'primary')]
    [string] $Role,

    [string] $ComPort = '',
    [string] $FlashHex = '',
    [switch] $NoFlash,

    [string] $Serial = '',          # 8 hex digits; empty = keep / next free
    [ValidateRange(1, 15)]
    [int]    $HwRevision = 1,       # revision digit for newly allocated serials
    [switch] $Fix,

    [string] $Database  = '',     # default provisioned_units.csv beside this script
    [string] $TestLog   = '',     # default production_tests.csv beside this script
    [string] $RunLogDir = '',     # default runs\ beside this script
    [string] $UnitDir   = '',     # default units\ beside this script

    [switch] $NoLabel,
    [string] $LabelPrinter = '',    # printer queue; empty = the one saved in the role's layout
    [ValidateSet('', 'secondary', 'primary')]
    [string] $LabelLayout = '',     # label layout; empty = the role's (print_label.ps1 -Layout)
    [string] $LabelSheet = '',      # sheet of that layout, e.g. 6; empty = the layout's own (print_label.ps1 -Sheet)
    [ValidateRange(1, 20)]
    [int]    $LabelCopies = 1,

    [string] $TtnImportDir = '',  # default: this script's folder
    [string] $KeysFile     = '',  # default ..\fr_app\Worker\LoRaWan\lorawan_keys.h
    [string] $TtnIdPrefix  = 'frtag',   # TTN device id = <prefix>-<serial>, e.g. frtag-31000001

    [switch] $NoOtii,
    [double] $SupplyV = 3.8,        # Otii output, both roles (same battery)
    [int]    $HoldS = 10,
    [double] $SleepMaxUA = 0,       # 0 = by role: secondary 25 uA, primary 5 uA
    [double] $AllOnMinMA = 5,       # placeholder - set from golden units
    [double] $AllOnMaxMA = 80,      # placeholder - set from golden units
    [int]    $BatToleranceMV = 150,

    [switch] $DryRun,
    [int]    $Baud = 115200,
    [string] $Operator = $env:USERNAME,
    [string] $Programmer = '',
    [string] $OtiiHost = '127.0.0.1',   # the Otii 3 app's TCP server
    [int]    $OtiiPort = 1905,
    [switch] $KeepOtiiRecordings        # leave each measurement's recording in the Otii project
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'

# The station's own folder. Resolved here, not in the parameter defaults:
# Windows PowerShell 5.1 leaves $PSScriptRoot empty in the defaults of a
# [CmdletBinding()] script started with powershell.exe -File, which is how the
# double-click launchers (provision_secondary.cmd, provision_primary.cmd) start
# this one. Same fix as in print_label.ps1.
$Here = Split-Path -Parent $PSCommandPath

# Sleep-current limit by role, measured with the ST-LINK unplugged from the
# tag (see step 6): a secondary in production sleep 25 uA, a primary asleep
# between scheduled wakes 5 uA. -SleepMaxUA overrides both. It judges the
# floor between wakes (Measure-Sleep), not the average.
if ($SleepMaxUA -le 0) { $SleepMaxUA = $(if ($Role -eq 'primary') { 5 } else { 25 }) }
if ($Database     -eq '') { $Database     = Join-Path $Here 'provisioned_units.csv' }
if ($TestLog      -eq '') { $TestLog      = Join-Path $Here 'production_tests.csv' }
if ($RunLogDir    -eq '') { $RunLogDir    = Join-Path $Here 'runs' }
if ($UnitDir      -eq '') { $UnitDir      = Join-Path $Here 'units' }
if ($TtnImportDir -eq '') { $TtnImportDir = $Here }
if ($KeysFile     -eq '') { $KeysFile     = Join-Path $Here '..\fr_app\Worker\LoRaWan\lorawan_keys.h' }

# ---- Constants shared with the firmware ----------------------------------
# Change these only together with the firmware files named beside them.
$UID_ADDR          = 0x1FFF7590   # UID_BASE, stm32wle5xx.h
$OTP_ID_ADDR       = 0x1FFF7000   # IDENTITY_OTP_BASE_ADDR, Identity_Config.h
$OTP_ID_SLOTS      = 32           # IDENTITY_OTP_SLOTS
$ID_MAGIC          = 0x4E53       # IDENTITY_MAGIC
$ID_FORMAT         = 1            # IDENTITY_FORMAT
$LORA_ID_CRC8_POLY = 0x07         # LORA_ID_CRC8_POLY, LoraRadio_Config.h
$LORA_ID_HI_SUBST  = 0xFF00       # LORA_ID_HI_ZERO_SUBST
$BOOT_WINDOW_S     = 30           # APP_BOOT_WINDOW_MS, DeviceDiscovery.h
$BOOT_GPS_TIMEOUT_S = 300         # DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S, DeviceDiscovery.h
$SN_HW_VERSION     = 3            # IDENTITY_SERIAL_HW_VERSION, Identity_Config.h
$SN_FAMILY_MASK    = 0xFF000000L  # version + revision digits
$SN_UNIT_MASK      = 0x00FFFFFFL  # IDENTITY_SERIAL_UNIT_MASK (secondary unit number, class digit included)
$SN_PRIMARY_UNIT_MASK = 0x000FFFFFL # IDENTITY_SERIAL_PRIMARY_UNIT_MASK
$SN_CLASS_SHIFT    = 20           # IDENTITY_SERIAL_CLASS_SHIFT
$SN_CLASS_PRIMARY  = 0xF          # IDENTITY_SERIAL_CLASS_PRIMARY
$SN_SECONDARY_LAST = 0x00EFFFFFL  # last secondary unit number: class E, unit FFFFF
# The Things Stack registration values for these tags. They must match what
# the firmware speaks: LoRaWAN 1.0.4 (LORAMAC_SPECIFICATION_VERSION,
# lorawan_conf.h), RP002 1.0.1 (REGION_VERSION 0x02010001, RegionVersion.h),
# EU868 with TTN's SF9 RX2 (lorawan_keys_template.h).
$TTN_FREQ_PLAN     = 'EU_863_870_TTN'
$TTN_MAC_VERSION   = 'MAC_V1_0_4'
$TTN_PHY_VERSION   = 'RP002_V1_0_1'
# Note for anyone editing: in Windows PowerShell a hex literal of 0x80000000
# or more is a NEGATIVE [int] (0xFFFFFFFF is -1). Every such constant below
# carries the L suffix to make it a positive [long].

# Station timing.
$BOOT_LINE_TIMEOUT_S  = 25    # power-up to the "Identity:" boot line
$SLEEP_SETTLE_S       = 4     # entering production sleep to a steady current
$SLEEP_MEASURE_MS     = 5000
# Slice length for the sleep floor (Measure-Sleep). A sleeping board wakes on
# the 1 Hz RTC heartbeat for a few ms each time, so at 0.1 s about one slice
# in ten holds a wake and the median slice sits on the floor.
$SLEEP_FLOOR_SLICE_S  = 0.1
# A slice averaging more than this holds a pulse, not a heartbeat wake, and
# is cut out of the sleep average and peak (Measure-Sleep). Heartbeat wakes
# differ by role: a primary's is ~7.5 uC, at most ~75 uA over one slice
# (31F00001: 9.83 uA average over a 2.4 uA floor), but a secondary in
# production sleep spends ~42 uC per wake (it does more on each wake),
# 440-461 uA over its slice (31000001, 2026-12-11). The pulse that prompted
# this (31F00001 run 5, 2026-12-11) lifted the 5 s average to 172 uA with a
# 24.5 mA peak, ~800 uC, several mA over its slices. The first threshold,
# 500 uA, sat just above the secondary's wakes; 2000 uA clears them by 4x
# and still catches that pulse.
$SLEEP_PULSE_SLICE_UA = 2000
# The shortest clean stretch the average is read over once a pulse is cut
# out. The sleep flash comes every 10 s, so a 5 s window holds at most one
# and keeps at least ~2.3 s on one side of it.
$SLEEP_MIN_CLEAN_S    = 2
$ALLON_SETTLE_S       = 2     # "PT hold" to a steady all-on current
$POWER_OFF_S          = 2     # off time for a power-cycle reset

# ---- Run state and logging ------------------------------------------------

$script:Fails  = New-Object System.Collections.Generic.List[string]
$script:Notes  = New-Object System.Collections.Generic.List[string]
$script:R      = [ordered]@{}   # the test-log row, filled as the run goes
$script:Otii   = $null
$script:Port   = $null
$script:Cli    = $null
# The serial the chip is known to hold in OTP (8 hex digits), $null while it
# holds none. Names the unit folder; only a verified one gets a label.
$script:ChipSerial = $null

# Test-log columns, in order. Also the field list of a unit's run report.
$LogColumns = 'Timestamp', 'Result', 'Serial', 'SerialOnTag', 'RadioId', 'Uid', 'DevEui', 'RunNumber', 'RoleWanted', 'Role',
              'Fw', 'Bl', 'Flashed', 'PT_flash', 'PT_flashdetail', 'PT_acc', 'PT_gps', 'PT_radio', 'PT_nf',
              'PT_bat', 'PT_sol', 'GPS_result', 'GPS_ttff_s', 'GPS_t_s', 'GPS_sv', 'GPS_snr', 'Otii', 'SupplyV', 'SleepStart_uA', 'SleepStartMax_uA', 'AllOn_mA',
              'AllOnMax_mA', 'SleepEnd_uA', 'SleepEndAvg_uA', 'SleepEndMax_uA', 'Label', 'Failures', 'Notes', 'Station', 'Operator', 'RunLog'

if (-not (Test-Path $RunLogDir)) { New-Item -ItemType Directory -Path $RunLogDir | Out-Null }
$RunStamp = Get-Date
$RunLog   = Join-Path $RunLogDir ($RunStamp.ToString('yyyyMMdd_HHmmss') + '.log')

function Log([string] $msg, [string] $color = '') {
    $line = '{0} {1}' -f (Get-Date).ToString('HH:mm:ss.fff'), $msg
    Add-Content -Path $RunLog -Value $line
    if ($color) { Write-Host $msg -ForegroundColor $color } else { Write-Host $msg }
}
function Add-Fail([string] $msg) { $script:Fails.Add($msg); Log "FAIL: $msg" 'Red' }
function Add-Note([string] $msg) { $script:Notes.Add($msg); Log "note: $msg" 'Yellow' }
# Fatal: record, then unwind to the finally block that powers down and logs.
function Stop-Run([string] $msg) { Add-Fail $msg; throw 'run aborted' }

# ---- STM32CubeProgrammer --------------------------------------------------

function Find-Programmer {
    if ($Programmer -ne '') { return $Programmer }
    $cmd = Get-Command 'STM32_Programmer_CLI.exe' -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    $default = 'C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
    if (Test-Path $default) { return $default }
    return $null
}

function Invoke-Programmer([string[]] $cliArgs, [switch] $NoThrow) {
    $out = & $script:Cli @cliArgs 2>&1 | Out-String
    Add-Content -Path $RunLog -Value ("CLI> " + ($cliArgs -join ' ') + "`r`n" + $out)
    if ($LASTEXITCODE -ne 0) {
        if ($NoThrow) { return $null }
        Stop-Run "STM32_Programmer_CLI $($cliArgs -join ' ') exited with $LASTEXITCODE"
    }
    return $out
}

# Parse "-r32" dump lines ("0x1FFF7000 : 11111111 22222222 ...") into a
# hashtable address -> uint32. Keys are always [long]: a hashtable treats
# 4 as [int] and 4 as [uint32] as different keys.
function Read-Words([string] $dump) {
    $words = @{}
    foreach ($line in ($dump -split "`r?`n")) {
        if ($line -match '^\s*0x([0-9A-Fa-f]{8})\s*:\s*((?:[0-9A-Fa-f]{8}\s*)+)$') {
            [long] $addr = [Convert]::ToUInt32($Matches[1], 16)
            foreach ($w in ($Matches[2].Trim() -split '\s+')) {
                $words[$addr] = [Convert]::ToUInt32($w, 16)
                $addr += 4
            }
        }
    }
    return $words
}

function Get-LeBytes([uint32[]] $words) {
    $bytes = New-Object System.Collections.Generic.List[byte]
    foreach ($w in $words) { $bytes.AddRange([BitConverter]::GetBytes([uint32]$w)) }
    return ,$bytes.ToArray()
}

# CRC-32/ISO-HDLC, as crc32.h (zlib.crc32). Done in [uint64] so PowerShell's
# signed bitwise operators never see a negative number.
function Get-Crc32([byte[]] $data) {
    [uint64] $crc = 0xFFFFFFFFL
    foreach ($b in $data) {
        $crc = $crc -bxor [uint64]$b
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 1) -ne 0) { $crc = ($crc -shr 1) -bxor 0xEDB88320L }
            else                      { $crc = $crc -shr 1 }
        }
    }
    return [uint32](($crc -bxor 0xFFFFFFFFL) -band 0xFFFFFFFFL)
}

# CRC-8/SMBUS, as LORARADIO_u8IdCrc8 (LoraRadio.c).
function Get-Crc8([byte[]] $data) {
    [int] $crc = 0
    foreach ($b in $data) {
        $crc = $crc -bxor $b
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 0x80) -ne 0) { $crc = (($crc -shl 1) -bxor $LORA_ID_CRC8_POLY) -band 0xFF }
            else                         { $crc = ($crc -shl 1) -band 0xFF }
        }
    }
    return [byte]$crc
}

# The radio id, exactly as LORARADIO_u32GetUniqueId builds it.
function Get-RadioId([uint32[]] $uid) {
    [uint32] $w0 = $uid[0]; [uint32] $w1 = $uid[1]; [uint32] $w2 = $uid[2]
    [uint32] $lo = ((($w0 -shr 16) -band 0xFF) -shl 8) -bor ($w0 -band 0xFF)
    [byte[]] $lot = @(
        [byte](($w1 -shr 8) -band 0xFF), [byte](($w1 -shr 16) -band 0xFF), [byte](($w1 -shr 24) -band 0xFF),
        [byte]($w2 -band 0xFF), [byte](($w2 -shr 8) -band 0xFF), [byte](($w2 -shr 16) -band 0xFF),
        [byte](($w2 -shr 24) -band 0xFF))
    [uint32] $hi = (($w1 -band 0xFF) -shl 8) -bor (Get-Crc8 $lot)
    if ($hi -eq 0) { $hi = $LORA_ID_HI_SUBST }
    return [uint32](([uint64]$hi -shl 16) -bor $lo)
}

# ---- Serial numbers ---------------------------------------------------------
# Serials are [long] inside the script and 8 hex digits everywhere they are
# shown, logged or stored.

function Format-Serial($sn) { return '{0:X8}' -f [long]$sn }

# Text (8 hex digits, optional 0x) to [long]; $null when it is not that.
function ConvertFrom-SerialText([string] $text) {
    $t = $text.Trim()
    if ($t -match '^0[xX]') { $t = $t.Substring(2) }
    if ($t -notmatch '^[0-9A-Fa-f]{8}$') { return $null }
    return [long]::Parse($t, [Globalization.NumberStyles]::HexNumber)
}

# Same rule as IDENTITY_bSerialIsPrimary: class digit (the third) is F.
function Test-SerialIsPrimary([long] $sn) {
    return ((($sn -shr $SN_CLASS_SHIFT) -band 0xF) -eq $SN_CLASS_PRIMARY)
}

# 'primary' or 'secondary' - the role a serial belongs to, by its class digit.
function Get-SerialRole([long] $sn) {
    if (Test-SerialIsPrimary $sn) { return 'primary' }
    return 'secondary'
}

# The series each role draws from, for messages.
function Get-SeriesText([string] $role) {
    if ($role -eq 'primary') { return '3RFnnnnn' }
    return '3R000001-3REFFFFF'
}

# Same rule as IDENTITY_bSerialFormatOk: version 3, revision 1..F, and a
# non-zero unit number in its class (secondary 1..EFFFFF, primary 1..FFFFF).
function Test-SerialFormat([long] $sn) {
    $unit = $(if (Test-SerialIsPrimary $sn) { $sn -band $SN_PRIMARY_UNIT_MASK } else { $sn -band $SN_UNIT_MASK })
    return ((($sn -shr 28) -band 0xF) -eq $SN_HW_VERSION) -and
           ((($sn -shr 24) -band 0xF) -ne 0) -and
           ($unit -ne 0)
}

# Next free serial for $role in revision -HwRevision: the highest one issued
# in that series plus one, not the first gap - a gap may be a unit that failed
# after its serial was written but before it reached the database.
function New-Serial([long[]] $issuedAll, [string] $role) {
    $family = ([long]$SN_HW_VERSION -shl 28) -bor ([long]$HwRevision -shl 24)
    if ($role -eq 'primary') {
        $first = $family -bor ([long]$SN_CLASS_PRIMARY -shl $SN_CLASS_SHIFT) -bor 1
        $unitMask = $SN_PRIMARY_UNIT_MASK; $lastUnit = $SN_PRIMARY_UNIT_MASK
    } else {
        $first = $family + 1
        $unitMask = $SN_UNIT_MASK; $lastUnit = $SN_SECONDARY_LAST
    }
    $issued = @($issuedAll | Where-Object { ($_ -band $SN_FAMILY_MASK) -eq $family -and (Get-SerialRole $_) -eq $role })
    if ($issued.Count -eq 0) { return [long]$first }
    $top = [long]($issued | Measure-Object -Maximum).Maximum
    if (($top -band $unitMask) -ge $lastUnit) {
        Stop-Run ("revision {0:X} has used all {1} serials ({2}) - the next units need a new -HwRevision" -f $HwRevision, $role, (Get-SeriesText $role))
    }
    return [long]($top + 1)
}

# Every serial in the unit database, parsed. A row that is not 8 hex digits
# stops the run: allocating around a row we cannot read could reuse a number.
function Get-DbSerial($row) {
    $sn = ConvertFrom-SerialText $row.Serial
    if ($null -eq $sn) { Stop-Run ("unit database row for chip {0} has serial '{1}', not 8 hex digits - fix $Database" -f $row.Uid, $row.Serial) }
    return $sn
}

# Decode the OTP identity slots. Returns the current record (highest valid
# slot) or $null, plus how many slots are still free.
function Get-OtpIdentity($words, [uint32[]] $uid) {
    $current = $null
    $lastUsed = -1
    for ($s = 0; $s -lt $OTP_ID_SLOTS; $s++) {
        $base = $OTP_ID_ADDR + 16 * $s
        $w = @(0..3 | ForEach-Object { $words[[long]($base + 4 * $_)] })
        if ($w -contains $null) { Stop-Run "OTP dump is missing slot $s" }
        if (@($w | Where-Object { $_ -ne 0xFFFFFFFFL }).Count -eq 0) { continue }
        $lastUsed = $s
        $magic  = $w[0] -band 0xFFFF
        $format = ($w[0] -shr 16) -band 0xFF
        $crc    = Get-Crc32 (Get-LeBytes (@($w[0], $w[1], $w[2]) + $uid))
        if (($magic -eq $ID_MAGIC) -and ($format -eq $ID_FORMAT) -and ($crc -eq $w[3]) -and
            ($w[1] -ge 1) -and ($w[1] -le 0xFFFFFFFEL)) {
            $current = [pscustomobject]@{ Slot = $s; Serial = [uint32]$w[1]; RadioId = [uint32]$w[2] }
        }
    }
    return [pscustomobject]@{ Current = $current; Free = $OTP_ID_SLOTS - ($lastUsed + 1) }
}

# A few attempts: right after a reset the tag may still be in a STOP2 nap of
# its init sequence, where a hot-plug SWD connect can fail. The boot window
# keeps it awake shortly after.
function Read-Target {
    $dump = $null
    # HOTPLUG first: it leaves a running tag alone. A tag in STOP2 (production
    # sleep, or asleep between wakes) cannot be reached that way - its debug
    # port is off - so the later tries connect under reset, which wakes it.
    for ($try = 1; $try -le 4 -and $null -eq $dump; $try++) {
        $mode = $(if ($try -eq 1) { 'mode=HOTPLUG' } else { 'mode=UR' })
        $dump = Invoke-Programmer @('-c', 'port=SWD', $mode,
                                    '-r32', ('0x{0:X8}' -f $UID_ADDR), '12',
                                    '-r32', ('0x{0:X8}' -f $OTP_ID_ADDR), ($OTP_ID_SLOTS * 16).ToString()) -NoThrow
        if ($null -eq $dump) { Start-Sleep -Seconds 2 }
    }
    if ($null -eq $dump) { Stop-Run 'SWD read of UID/OTP failed - check the ST-LINK connection and that RDP is level 0' }
    $words = Read-Words $dump
    $uid = @(0..2 | ForEach-Object { $words[[long]($UID_ADDR + 4 * $_)] })
    if ($uid -contains $null) { Stop-Run 'could not parse the UID from the programmer output' }
    return [pscustomobject]@{ Uid = [uint32[]]$uid; Otp = (Get-OtpIdentity $words ([uint32[]]$uid)) }
}

function Format-Uid([uint32[]] $uid) { '{0:X8}{1:X8}{2:X8}' -f $uid[2], $uid[1], $uid[0] }

# ---- LoRaWAN / TTN import -------------------------------------------------

# JoinEUI and AppKey from lorawan_keys.h ("#define FRTAG_LORAWAN_APP_KEY 2B,7E,..."),
# as plain upper-case hex. $null when the file is missing or a value does not
# parse; an all-zero AppKey (the unedited template) also counts as missing.
function Get-LoRaWanKeys([string] $path) {
    if (-not (Test-Path $path)) { return $null }
    $text = Get-Content -Path $path -Raw
    $out = @{}
    foreach ($pair in @(@('JoinEui', 'FRTAG_LORAWAN_JOIN_EUI', 8), @('AppKey', 'FRTAG_LORAWAN_APP_KEY', 16))) {
        $m = [regex]::Match($text, '(?m)^\s*#define\s+' + $pair[1] + '\s+([0-9A-Fa-f]{2}(?:\s*,\s*[0-9A-Fa-f]{2})*)')
        if (-not $m.Success) { return $null }
        $bytes = @($m.Groups[1].Value -split '\s*,\s*')
        if ($bytes.Count -ne $pair[2]) { return $null }
        $out[$pair[0]] = ($bytes -join '').ToUpper()
    }
    if ($out.AppKey -match '^0+$') { return $null }
    return $out
}

# One row of The Things Stack's CSV import format (semicolon separated,
# header required). Skips a DevEUI the file already holds.
function Add-TtnImportRow([string] $devEui, [string] $serial) {
    $keys = Get-LoRaWanKeys $KeysFile
    if (-not $keys) {
        Add-Note "no usable LoRaWAN keys in $KeysFile - DevEUI $devEui not added to a TTN import file"
        return
    }
    if (-not (Test-Path $TtnImportDir)) { New-Item -ItemType Directory -Path $TtnImportDir | Out-Null }
    $file = Join-Path $TtnImportDir ('ttn_import_' + $RunStamp.ToString('yyyyMMdd') + '.csv')
    if (Test-Path $file) {
        if (Select-String -Path $file -Pattern (';' + $devEui + ';') -SimpleMatch -Quiet) {
            Log "DevEUI $devEui already in $file"
            return
        }
    } else {
        Set-Content -Path $file -Encoding ASCII -Value 'id;name;dev_eui;join_eui;app_key;frequency_plan_id;lorawan_version;lorawan_phy_version'
    }
    $id = ('{0}-{1}' -f $TtnIdPrefix, $serial).ToLower()
    Add-Content -Path $file -Encoding ASCII -Value (@($id, $serial, $devEui, $keys.JoinEui, $keys.AppKey,
        $TTN_FREQ_PLAN, $TTN_MAC_VERSION, $TTN_PHY_VERSION) -join ';')
    Log "TTN import: $id DevEUI $devEui added to $file" 'Green'
}

function Find-FlashHex {
    if ($FlashHex -ne '') { return $FlashHex }
    $dir = Join-Path $Here '..\Debug'
    # A primary gets the newest primary production image
    # (frtag3_<M>_<m>_<p>_bl_<b>_primary_prod.hex: no FR9_LINK_ON_DEBUG_UART,
    # so its fr9 link is the real USART1). A secondary gets the newest
    # combined image that is not one of those.
    $hex = Get-ChildItem -Path $dir -Filter 'frtag3_*_bl_*.hex' -ErrorAction SilentlyContinue |
           Where-Object { ($_.Name -like '*_primary_prod.hex') -eq ($Role -eq 'primary') } |
           Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($hex) { return $hex.FullName }
    return $null
}

# ---- ST-LINK virtual COM port --------------------------------------------

function Find-ComPort {
    if ($ComPort -ne '') { return $ComPort }
    $ports = @(Get-CimInstance Win32_PnPEntity -ErrorAction SilentlyContinue |
               Where-Object { $_.Name -match 'STLink Virtual COM Port \((COM\d+)\)' } |
               ForEach-Object { [regex]::Match($_.Name, '\((COM\d+)\)').Groups[1].Value })
    if ($ports.Count -eq 1) { return $ports[0] }
    if ($ports.Count -eq 0) { Stop-Run 'no ST-LINK virtual COM port found - connect the ST-LINK or pass -ComPort' }
    Stop-Run ("several ST-LINK COM ports ({0}) - pass -ComPort" -f ($ports -join ', '))
}

function Open-Uart([string] $name) {
    $p = New-Object System.IO.Ports.SerialPort $name, $Baud, 'None', 8, 'One'
    $p.NewLine     = "`n"
    $p.ReadTimeout = 250
    $p.Open()
    $p.DiscardInBuffer()
    return $p
}

# Read UART lines until one matches $pattern or $timeoutS runs out. Every line
# goes to the run log. Returns the matching line (trimmed) or $null.
#
# The match is case-sensitive (-cmatch). PowerShell's -match ignores case, and
# on the first real run (2026-12-09) 'gps: SESSION ' matched the tag's
# "gps: session armed" line at the start of the boot fix, so step 3 went on
# straight away and the kernel session of step 4 cancelled the fix.
function Wait-Line([string] $pattern, [double] $timeoutS) {
    $deadline = (Get-Date).AddSeconds($timeoutS)
    while ((Get-Date) -lt $deadline) {
        try { $line = $script:Port.ReadLine() } catch [TimeoutException] { continue }
        $line = $line.TrimEnd("`r", "`n")
        Add-Content -Path $RunLog -Value ("UART< " + $line)
        if ($line -cmatch $pattern) { return $line }
    }
    return $null
}

function Send-Line([string] $cmd) {
    Add-Content -Path $RunLog -Value ("UART> " + $cmd)
    $script:Port.Write("$cmd`r")
}

# ---- Otii (Otii 3 desktop app, TCP server) ---------------------------------
#
# The Otii 3 app serves its automation API on a TCP socket (in the app: TCP
# server on, default 127.0.0.1:1905, -OtiiHost / -OtiiPort). The app must be
# running with that server on, the Arc connected and an Otii Automation
# licence available to the account logged in to the app. The station talks to
# that server directly: Otii 2's otiicli, which used to run a Lua agent for
# the station, refuses to start while Otii 3 runs ("You can only have one
# Otii/Otiicli running at a time").
#
# Protocol: one JSON object per line, CRLF terminated.
#   request   {"type":"request","cmd":...,"trans_id":"<n>","data":{...}}
#   answer    {"type":"response","cmd":...,"trans_id":"<n>","data":{...}}
#   error     {"type":"error","errorcode":...,"trans_id":"<n>",...}
# The server also sends lines nobody asked for - {"type":"information",...}
# once on connect, "progress" lines during long commands - so answers are
# paired with requests by trans_id and everything else is skipped.
#
# Commands used, as named by Otii 3.5.5 (Otii 3 renamed Otii 2's
# project_start, project_stop and project_get_last_recording_id; the old
# names answer "Invalid command"): otii_has_license, otii_get_licenses,
# otii_reserve_license, otii_get_devices, otii_get_active_project,
# otii_create_project, arc_set_main, arc_set_supply_power_box,
# arc_enable_channel, arc_set_main_voltage, project_start_recording,
# project_stop_recording, project_get_last_recording,
# recording_get_channel_info, recording_get_channel_statistics,
# recording_delete.
#
# Hazard: on 2026-12-10 one recording_get_channel_statistics call whose "to"
# lay past the end of the recording hung the whole server - it answered
# "Not ready" to every command until the app was restarted. Measure-Current
# therefore takes the window only from recording_get_channel_info and stops
# one sample short of its end, and a "Not ready" answer while connecting
# means no Otii this run, with a note saying to restart the app.
#
# The Automation licence is reserved for this PC the first time the station
# finds it free, and kept: the next run then finds it with otii_has_license
# and needs no round trip to Qoitech's licence server. Return it in the Otii
# app to move it to another PC.
#
# Recordings land in the project open in the app; the server has no other.
# Each measurement's recording is deleted once its statistics are read, so a
# day of production does not pile hundreds of recordings into the operator's
# project. -KeepOtiiRecordings leaves them there, to look at a bad unit.

# A property of a parsed JSON object, $null when it is absent (StrictMode
# refuses to read a missing property).
function Get-JsonProp($obj, [string] $name) {
    if ($null -eq $obj) { return $null }
    $p = $obj.PSObject.Properties[$name]
    if ($p) { return $p.Value }
    return $null
}

# The next line from the server; $null when none arrived within $timeoutMs.
# A line still on its way stays pending for the next call. A closed or broken
# connection marks the Otii as gone ($o.Hung).
function Read-OtiiLine($o, [int] $timeoutMs) {
    if ($null -eq $o.Pending) { $o.Pending = $o.Reader.ReadLineAsync() }
    try {
        if (-not $o.Pending.Wait($timeoutMs)) { return $null }
        $line = $o.Pending.Result
    } catch {
        $o.Pending = $null
        $o.Hung = 'connection to the Otii app lost'
        return $null
    }
    $o.Pending = $null
    if ($null -eq $line) { $o.Hung = 'connection closed by the Otii app'; return $null }
    Add-Content -Path $RunLog -Value ("OTII< " + $line)
    return $line
}

# One request. Returns the answer's "data" object (an empty object when the
# answer carries none), or $null when the server answered with an error or
# not at all - $o.LastError says which. A server that let one request time out
# is taken as hung: every later call fails at once instead of each waiting out
# its own timeout while the run winds down.
function Invoke-Otii([string] $cmd, [hashtable] $data = @{}, [int] $timeoutMs = 5000, $o = $script:Otii) {
    if ($null -eq $o) { return $null }
    if ($o.Hung) { $o.LastError = $o.Hung; return $null }
    $o.TransId++
    $id  = [string]$o.TransId
    $req = [ordered]@{ type = 'request'; cmd = $cmd; trans_id = $id }
    if ($data.Count -gt 0) { $req.data = $data }
    $json = ConvertTo-Json -InputObject $req -Compress -Depth 5
    Add-Content -Path $RunLog -Value ("OTII> " + $json)
    try {
        $o.Writer.Write($json + "`r`n")
        $o.Writer.Flush()
    } catch {
        $o.Hung = 'connection to the Otii app lost'
        $o.LastError = $o.Hung
        return $null
    }
    $deadline = (Get-Date).AddMilliseconds($timeoutMs)
    while ((Get-Date) -lt $deadline) {
        $line = Read-OtiiLine $o 250
        if ($null -eq $line) {
            if ($o.Hung) { break }
            continue
        }
        try { $msg = ConvertFrom-Json $line } catch { continue }
        # Skip information lines, a late answer to an earlier request, and
        # "progress" lines, which carry this request's trans_id but are not
        # its answer.
        if ((Get-JsonProp $msg 'trans_id') -ne $id) { continue }
        $type = Get-JsonProp $msg 'type'
        if ($type -eq 'error') {
            $o.LastError = '{0}: {1}' -f $cmd, (Get-JsonProp $msg 'errorcode')
            return $null
        }
        if ($type -ne 'response') { continue }
        $d = Get-JsonProp $msg 'data'
        if ($null -eq $d) { $d = New-Object psobject }
        return $d
    }
    if (-not $o.Hung) { $o.Hung = "no answer to $cmd within $timeoutMs ms" }
    $o.LastError = $o.Hung
    return $null
}

# Give up on the Otii for this run: note why, close the connection, $null.
function Skip-Otii($o, [string] $why) {
    if ($o.LastError -match 'Not ready') { $why += " - the Otii 3 server is stuck, restart the Otii 3 app" }
    Add-Note "Otii not available ($why) - no power tests"
    try { $o.Client.Close() } catch { }
    return $null
}

# Connect to the Otii 3 app and make its Arc the station's supply: licence,
# first Arc, power-box mode with the output off, current channel on, and the
# project the recordings go to. $null (with a note) when any of it is
# missing, so the run carries on without power data.
function Start-Otii {
    if ($NoOtii) { Add-Note 'Otii disabled (-NoOtii) - no power tests'; return $null }

    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $client.BeginConnect($OtiiHost, $OtiiPort, $null, $null)
        if (-not $ar.AsyncWaitHandle.WaitOne(2000)) { throw 'connect timed out' }
        $client.EndConnect($ar)
    } catch {
        $client.Close()
        Add-Note ("Otii not available (nothing answers on {0}:{1} - Otii 3 app not running, or its TCP server off) - no power tests" -f $OtiiHost, $OtiiPort)
        return $null
    }
    $stream = $client.GetStream()
    $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
    $writer = New-Object System.IO.StreamWriter($stream, (New-Object System.Text.UTF8Encoding($false)))
    $o = @{
        Client = $client; Reader = $reader; Writer = $writer; Pending = $null
        TransId = 0; Hung = $null; LastError = ''
        DeviceId = $null; ProjectId = $null
    }

    # Licence: this PC holds one already, or reserve a free Automation licence.
    $has = Invoke-Otii 'otii_has_license' @{ license_type = 'Automation' } -o $o
    if ($null -eq $has) { return (Skip-Otii $o $o.LastError) }
    if (-not (Get-JsonProp $has 'has_license')) {
        $lic = Invoke-Otii 'otii_get_licenses' -o $o
        if ($null -eq $lic) { return (Skip-Otii $o "no Automation licence, and the licence list failed: $($o.LastError) - logged in to the Otii app?") }
        $free = @(Get-JsonProp $lic 'licenses') | Where-Object {
            (Get-JsonProp $_ 'type') -match 'Automation' -and (Get-JsonProp $_ 'available') -ne $false
        } | Select-Object -First 1
        if ($null -eq $free) { return (Skip-Otii $o 'no free Otii Automation licence on this account') }
        $licId = Get-JsonProp $free 'id'
        if ($null -eq (Invoke-Otii 'otii_reserve_license' @{ license_id = $licId } 15000 -o $o)) {
            return (Skip-Otii $o "Automation licence $licId could not be reserved: $($o.LastError)")
        }
        Log "Otii Automation licence $licId reserved for this PC"
    }

    # The first Arc (an Ace speaks the same arc_* commands).
    $dev = Invoke-Otii 'otii_get_devices' @{ timeout = 3 } 8000 -o $o
    if ($null -eq $dev) { return (Skip-Otii $o $o.LastError) }
    $arc = @(Get-JsonProp $dev 'devices') | Where-Object { (Get-JsonProp $_ 'type') -match '^(Arc|Ace)' } | Select-Object -First 1
    if ($null -eq $arc) { return (Skip-Otii $o 'no Otii Arc connected to the Otii app') }
    $o.DeviceId = Get-JsonProp $arc 'device_id'
    $dv = @{ device_id = $o.DeviceId }

    # Output off before anything else changes, then a plain supply (not the
    # battery emulator) with the main current channel recording.
    $steps = @(
        @('arc_set_main',             @{ device_id = $o.DeviceId; enable = $false }),
        @('arc_set_supply_power_box', $dv),
        @('arc_enable_channel',       @{ device_id = $o.DeviceId; channel = 'mc'; enable = $true })
    )
    foreach ($s in $steps) {
        if ($null -eq (Invoke-Otii $s[0] $s[1] -o $o)) { return (Skip-Otii $o $o.LastError) }
    }

    # Recordings go to the project open in the app; open one if there is none.
    $prj = Invoke-Otii 'otii_get_active_project' -o $o
    $o.ProjectId = Get-JsonProp $prj 'project_id'
    if ($null -eq $o.ProjectId -or $o.ProjectId -lt 0) {
        $prj = Invoke-Otii 'otii_create_project' -o $o
        $o.ProjectId = Get-JsonProp $prj 'project_id'
        if ($null -eq $o.ProjectId -or $o.ProjectId -lt 0) { return (Skip-Otii $o "no Otii project: $($o.LastError)") }
    }

    Log ("Otii {0} ({1}) connected, project {2}" -f (Get-JsonProp $arc 'name'), $o.DeviceId, $o.ProjectId)
    return $o
}

# Switch the output off and close the connection; end of run, errors ignored.
function Stop-Otii {
    $o = $script:Otii
    if ($null -eq $o) { return }
    if ($o.DeviceId) { [void](Invoke-Otii 'arc_set_main' @{ device_id = $o.DeviceId; enable = $false } 3000) }
    try { $o.Client.Close() } catch { }
    $script:Otii = $null
}

# A setting the run depends on. Once the Otii is in use its power and its
# measurements are part of the test, so a failure here fails the unit.
function Set-Otii([string] $what, [string] $cmd, [hashtable] $data) {
    if ($null -eq (Invoke-Otii $cmd $data)) { Add-Fail ("Otii {0} failed ({1})" -f $what, $script:Otii.LastError) }
}

function Set-OtiiMain([bool] $on) {
    Set-Otii $(if ($on) { 'power on' } else { 'power off' }) 'arc_set_main' @{ device_id = $script:Otii.DeviceId; enable = $on }
}

# Record the main current for $ms milliseconds. Returns Avg/Min/Max in
# amperes and the sample count N; $null (and a failure) if not measurable.
# With $floorSliceS > 0 it also returns Floor: the recording is cut into
# slices of that length, each slice's average is read, and Floor is their
# median - the level the board sits at between short wakes, which the
# overall average smears in (see Measure-Sleep). Slices also locate a pulse
# (any slice averaging over SLEEP_PULSE_SLICE_UA); when one is found, Avg and
# Max cover only the clean stretch after it (or before it) and RawAvg/RawMax
# keep the whole window's.
function Measure-Current([int] $ms, [double] $floorSliceS = 0) {
    $o = $script:Otii
    $p = @{ project_id = $o.ProjectId }
    if ($null -eq (Invoke-Otii 'project_start_recording' $p)) { Add-Fail "Otii could not start a recording ($($o.LastError))"; return $null }
    Start-Sleep -Milliseconds $ms
    if ($null -eq (Invoke-Otii 'project_stop_recording' $p 10000)) { Add-Fail "Otii could not stop its recording ($($o.LastError))"; return $null }
    $recId = Get-JsonProp (Invoke-Otii 'project_get_last_recording' $p) 'recording_id'
    if ($null -eq $recId -or $recId -lt 0) { Add-Fail "Otii recording not found ($($o.LastError))"; return $null }

    $result = $null
    $why    = $null
    $ch   = @{ recording_id = $recId; device_id = $o.DeviceId; channel = 'mc' }
    $info = Invoke-Otii 'recording_get_channel_info' $ch
    $from = Get-JsonProp $info 'from'
    $to   = Get-JsonProp $info 'to'
    $rate = Get-JsonProp $info 'sample_rate'
    if ($null -eq $info) { $why = $o.LastError }
    elseif ($null -eq $from -or $null -eq $to -or $null -eq $rate -or $rate -le 0 -or $to -le $from) { $why = 'no current samples recorded' }
    elseif (($to - $from) -lt ($ms / 2000.0)) { $why = ('recording covers {0} s of {1} s' -f ($to - $from), ($ms / 1000.0)) }
    else {
        # One sample short of the end the server itself reported: a "to"
        # past the end of the recording hangs the server (see above).
        $last = $to - (1 / $rate)
        $st = Invoke-Otii 'recording_get_channel_statistics' @{
            recording_id = $recId; device_id = $o.DeviceId; channel = 'mc'; from = $from; to = $last
        } 15000
        $avg = Get-JsonProp $st 'average'
        if ($null -eq $st) { $why = $o.LastError }
        elseif ($null -eq $avg) { $why = 'no average in the statistics' }
        else {
            $result = [pscustomobject]@{
                Avg   = [double]$avg
                Min   = [double](Get-JsonProp $st 'min')
                Max   = [double](Get-JsonProp $st 'max')
                N     = [int][math]::Round(($last - $from) * $rate)
                Floor = $null
                # Set only when the slices find a pulse: the whole window's
                # figures, where the pulse began (s into the window), and the
                # clean stretch Avg/Max were then read over.
                RawAvg    = $null
                RawMax    = $null
                PulseAt   = $null
                CleanFrom = $null
                CleanTo   = $null
            }
        }
    }
    if ($null -ne $result -and $floorSliceS -gt 0) {
        # Every slice lies inside [from, last], the window already read in
        # one piece above, so none can reach past the end of the recording.
        # The last slice takes the remainder rather than leaving a stub.
        $nSlices = [math]::Max(1, [int][math]::Floor(($last - $from) / $floorSliceS))
        $avgs = New-Object System.Collections.Generic.List[double]
        for ($i = 0; $i -lt $nSlices; $i++) {
            $s0 = $from + $i * $floorSliceS
            $s1 = $(if ($i -eq $nSlices - 1) { $last } else { $s0 + $floorSliceS })
            $sst = Invoke-Otii 'recording_get_channel_statistics' @{
                recording_id = $recId; device_id = $o.DeviceId; channel = 'mc'; from = $s0; to = $s1
            } 15000
            $savg = Get-JsonProp $sst 'average'
            if ($null -eq $savg) { $why = "slice statistics failed ($($o.LastError))"; $result = $null; break }
            $avgs.Add([double]$savg)
        }
        if ($null -ne $result) {
            $sorted = @($avgs | Sort-Object)
            $mid = [int][math]::Floor($sorted.Count / 2)
            $result.Floor = $(if ($sorted.Count % 2) { $sorted[$mid] } else { ($sorted[$mid - 1] + $sorted[$mid]) / 2 })
            # Every slice into the run log (not the console), to tune
            # SLEEP_PULSE_SLICE_UA from real boards.
            Add-Content -Path $RunLog -Value ('{0} slice averages, uA per {1} s: {2}' -f (Get-Date).ToString('HH:mm:ss.fff'),
                $floorSliceS, ((@($avgs) | ForEach-Object { [math]::Round($_ * 1e6, 1) }) -join ' '))

            # A pulse (see Measure-Sleep): slices far above a heartbeat wake.
            # The stretch from one slice before the first to one slice after
            # the last such slice is cut out, as the edges of a pulse spill
            # into their neighbours, and the average and peak are read again
            # over the clean stretch after it - or before it, when too little
            # of the window is left afterwards.
            $hot = @(for ($i = 0; $i -lt $avgs.Count; $i++) { if ($avgs[$i] -gt $SLEEP_PULSE_SLICE_UA * 1e-6) { $i } })
            if ($hot.Count -gt 0) {
                $result.RawAvg  = $result.Avg
                $result.RawMax  = $result.Max
                $result.PulseAt = $hot[0] * $floorSliceS
                $x0 = $from + [math]::Max(0, $hot[0] - 1) * $floorSliceS
                $x1 = [math]::Min($last, $from + ($hot[-1] + 2) * $floorSliceS)
                $c0 = $null
                if (($last - $x1) -ge $SLEEP_MIN_CLEAN_S)    { $c0 = $x1;   $c1 = $last }
                elseif (($x0 - $from) -ge $SLEEP_MIN_CLEAN_S) { $c0 = $from; $c1 = $x0 }
                if ($null -ne $c0) {
                    $cst = Invoke-Otii 'recording_get_channel_statistics' @{
                        recording_id = $recId; device_id = $o.DeviceId; channel = 'mc'; from = $c0; to = $c1
                    } 15000
                    $cavg = Get-JsonProp $cst 'average'
                    if ($null -eq $cavg) { $why = "clean-stretch statistics failed ($($o.LastError))"; $result = $null }
                    else {
                        $result.Avg       = [double]$cavg
                        $result.Max       = [double](Get-JsonProp $cst 'max')
                        $result.CleanFrom = $c0 - $from
                        $result.CleanTo   = $c1 - $from
                    }
                }
            }
        }
    }
    if (-not $KeepOtiiRecordings) { [void](Invoke-Otii 'recording_delete' @{ recording_id = $recId }) }
    if ($null -eq $result) { Add-Fail "Otii measurement failed ($why)" }
    return $result
}

# ---- Target control --------------------------------------------------------

# Reset the tag. With an Otii it is a real power cycle, which also clears any
# debug-in-low-power bits an SWD session left set (those survive a system
# reset and would inflate the sleep current). Without one, NRST via ST-LINK.
function Reset-Target {
    if ($script:Otii) {
        Set-OtiiMain $false
        Start-Sleep -Seconds $POWER_OFF_S
        Set-OtiiMain $true
    } else {
        # Connect under reset: a HOTPLUG connect cannot reach a tag in STOP2
        # (production sleep), which is where a secondary spends most of a run.
        Invoke-Programmer @('-c', 'port=SWD', 'mode=UR', '-hardRst') | Out-Null
    }
}

# Open a kernel session: inside the boot window the tag answers any line, so
# send 'i' until its status line comes back. Returns the parsed status.
function Connect-Kernel {
    $deadline = (Get-Date).AddSeconds($BOOT_WINDOW_S - 2)
    while ((Get-Date) -lt $deadline) {
        Send-Line 'i'
        # 3 s: on a secondary the firmware holds the line up to 1.5 s after
        # boot for the first battery and solar samples
        # (FRKERNEL_STATUS_SAMPLE_WAIT_MS), and a shorter wait here would
        # send 'i' again while the first answer is still coming.
        $l = Wait-Line '^[0-9A-F]{8} sn=[0-9A-F]{8} (PRIMARY|secondary) fw=v' 3
        if ($l) {
            if ($l -notmatch '^([0-9A-F]{8}) sn=([0-9A-F]{8}) (PRIMARY|secondary) fw=v(\S+) bl=v(\S+) bat=(\d+mV|na|none) sol=(\d+mV|na|none) state=(\S+)') {
                Stop-Run "unrecognised status line: $l"
            }
            return [pscustomobject]@{
                RadioId = $Matches[1]; Serial = $Matches[2]
                Role = $Matches[3].ToLower(); Fw = $Matches[4]; Bl = $Matches[5]
                Bat = ($Matches[6] -replace 'mV$', ' mV' -replace '^na$', 'n/a')
                Sol = ($Matches[7] -replace 'mV$', ' mV' -replace '^na$', 'n/a')
                State = $Matches[8]
            }
        }
    }
    Stop-Run 'the tag does not answer kernel commands on the debug UART - is the firmware built with FRKERNEL_INTERFACE_UART, and is the VCP wired?'
}

function Wait-Boot {
    if (-not (Wait-Line 'Identity: ' $BOOT_LINE_TIMEOUT_S)) {
        Stop-Run "no boot output on $($script:Port.PortName) within $BOOT_LINE_TIMEOUT_S s"
    }
}

# Let the board settle into sleep, then measure. $label is the test-log
# column prefix: <label>_uA is the floor, the judged value; <label>Avg_uA
# and <label>Max_uA are the whole window's average and peak.
#
# The limit judges the floor, not the average. A sleeping board still wakes
# from STOP2 on the 1 Hz RTC heartbeat (hal_rtc.c), a few ms at a few mA
# each, and the average of a 5 s window carries those wakes: the first
# Otii-measured V3 RevA primary (31F00001, 2026-12-11) averaged 9.83 uA with
# a 5.8 mA peak over a floor of about 2.4 uA seen on the bench, and failed
# the 5 uA limit that was written for the floor. The floor is what proves
# the point of this measurement - a peripheral the test left on (GPS LDO,
# radio, flash out of deep power-down) lifts it for the whole window - and
# it does not depend on how many heartbeats happen to land in the window.
# The median of short slices (SLEEP_FLOOR_SLICE_S) finds it as long as the
# board sleeps most of each second. The average stays in the log, as the
# number that sets battery life.
#
# A pulse - the sleep-indicator LED flash every 10 s, or any other burst far
# above a heartbeat wake (SLEEP_PULSE_SLICE_UA) - that lands in the window
# would dominate the average and peak: 31F00001 run 5 (2026-12-11) read 172
# uA and 24.5 mA over a 2.39 uA floor. When the slices show one, the average
# and peak are read again over the clean stretch after it (before it if less
# than SLEEP_MIN_CLEAN_S is left), and the whole window's figures go to the
# console and run log beside them. The floor is not affected either way.
function Measure-Sleep([string] $label) {
    Start-Sleep -Seconds $SLEEP_SETTLE_S
    $m = Measure-Current $SLEEP_MEASURE_MS $SLEEP_FLOOR_SLICE_S
    if ($null -eq $m) { return }
    $ua    = [math]::Round($m.Floor * 1e6, 2)
    $avgUa = [math]::Round($m.Avg * 1e6, 2)
    $maxUa = [math]::Round($m.Max * 1e6, 1)
    $script:R["${label}_uA"]    = $ua
    $script:R["${label}Avg_uA"] = $avgUa
    $script:R["${label}Max_uA"] = $maxUa
    $detail = 'average {0} uA, peak {1} uA' -f $avgUa, $maxUa
    if ($null -ne $m.PulseAt) {
        $raw = 'whole window {0} uA, peak {1} uA' -f [math]::Round($m.RawAvg * 1e6, 2), [math]::Round($m.RawMax * 1e6, 1)
        if ($null -ne $m.CleanFrom) {
            $detail += ' (over {0:F1}-{1:F1} s, skipping a pulse at {2:F1} s; {3})' -f $m.CleanFrom, $m.CleanTo, $m.PulseAt, $raw
        } else {
            $detail += ' (pulse at {0:F1} s left no {1} s clean stretch - average includes it)' -f $m.PulseAt, $SLEEP_MIN_CLEAN_S
        }
    }
    if ($ua -gt $SleepMaxUA) { Add-Fail ("{0} sleep floor {1} uA > {2} uA ({3})" -f $label, $ua, $SleepMaxUA, $detail) }
    else { Log ("{0} sleep floor {1} uA (limit {2}), {3}" -f $label, $ua, $SleepMaxUA, $detail) 'Green' }
}

# Stop for the operator: show what to do at the board, beep, and wait for a
# key. Keys pressed earlier are thrown away first, so a stray key cannot skip
# the step. The prompt and the moment it was answered go to the run log.
function Wait-Operator([string] $msg) {
    Add-Content -Path $RunLog -Value ('{0} OPERATOR: {1}' -f (Get-Date).ToString('HH:mm:ss.fff'), $msg)
    Write-Host ''
    Write-Host ("  >>> {0}" -f $msg) -ForegroundColor Cyan
    Write-Host '  >>> Then press any key to continue.' -ForegroundColor Cyan
    try { [Console]::Beep(880, 200) } catch { }
    try {
        $Host.UI.RawUI.FlushInputBuffer()
        [void]$Host.UI.RawUI.ReadKey('NoEcho,IncludeKeyDown')
    } catch {
        [void](Read-Host '  >>> (press Enter)')
    }
    Add-Content -Path $RunLog -Value ('{0} operator continued' -f (Get-Date).ToString('HH:mm:ss.fff'))
    # Echo the key so the operator sees it was taken: the read itself shows
    # nothing (NoEcho), and the next step can be silent for several seconds.
    Write-Host '  >>> Key pressed - continuing.' -ForegroundColor Green
    Write-Host ''
}

# ---- Unit folder and label --------------------------------------------------

# The unit's folder: its serial once the chip holds one, else its UID. $null
# before the chip was identified.
function Get-UnitFolder {
    if ($script:ChipSerial) { return (Join-Path $UnitDir $script:ChipSerial) }
    if ($R.Contains('Uid')) { return (Join-Path $UnitDir ('unserialised_' + $R.Uid)) }
    return $null
}

# A column of an Import-Csv row, '' when the file predates that column
# (StrictMode refuses a missing property).
function Get-Col($row, [string] $name) {
    $p = $row.PSObject.Properties[$name]
    if ($p) { return [string]$p.Value } else { return '' }
}

# Print the label of a unit that passed. Never fails the run: the unit is good
# whether or not the tape came out, and print_label.cmd reprints it.
function Invoke-LabelPrint([string] $sn) {
    $dir = Get-UnitFolder
    if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir -Force | Out-Null }
    $reprint = Join-Path $dir 'print_label.cmd'
    if ($NoLabel) {
        $R.Label = 'skipped'
        Add-Note "label not printed (-NoLabel) - print it with $reprint"
        return
    }
    $cliArgs = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', (Join-Path $Here 'print_label.ps1'),
                 $sn, '-Role', $Role, '-Copies', $LabelCopies.ToString(), '-PreviewFile', (Join-Path $dir 'label.bmp'))
    if ($LabelPrinter -ne '') { $cliArgs += @('-Printer', $LabelPrinter) }
    if ($LabelLayout -ne '')  { $cliArgs += @('-Layout', $LabelLayout) }
    if ($LabelSheet -ne '')   { $cliArgs += @('-Sheet', $LabelSheet) }
    Log "Printing label for $sn ..."
    $code = 1
    $out  = ''
    try {
        # Continue, not Stop: an error line from the child must come back as
        # text for the note, not end this run.
        $ErrorActionPreference = 'Continue'
        $out  = & (Join-Path $PSHOME 'powershell.exe') @cliArgs 2>&1 | Out-String
        $code = $LASTEXITCODE
    } catch {
        $out = $_.Exception.Message
    }
    Add-Content -Path $RunLog -Value ("LABEL> print_label.ps1 $sn`r`n" + $out)
    if ($code -eq 0) {
        $R.Label = 'printed'
        Log "Label printed for $sn" 'Green'
    } else {
        $R.Label = 'FAILED'
        $why = @($out -split "`r?`n" | Where-Object { $_ -match '^label: ' } | Select-Object -Last 1)
        $why = $(if ($why.Count -gt 0) { $why[0] -replace '^label: ', '' } else { ($out.Trim() -replace '\s+', ' ') })
        Add-Note "label not printed ($why) - reprint with $reprint"
    }
}

# The per-unit record: this run's report and transcript, plus info.txt,
# notes.txt and print_label.cmd. Runs in the finally block, after the test-log
# row is written, so the history in info.txt includes this run.
function Write-UnitFolder {
    if ($DryRun) { return }   # a dry run leaves no record, even when it stops early
    $dir = Get-UnitFolder
    if (-not $dir) { return }   # aborted before the chip was identified
    if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir -Force | Out-Null }
    $stamp = $RunStamp.ToString('yyyyMMdd_HHmmss')

    # notes.txt is the operator's and is never overwritten.
    $notes = Join-Path $dir 'notes.txt'
    if (-not (Test-Path $notes)) {
        Set-Content -Path $notes -Encoding UTF8 -Value @(
            ('# Operator notes for frtag3 unit {0}.' -f (Split-Path $dir -Leaf)),
            '# Free text - rework, repairs, where it went. The production station never',
            '# overwrites this file.', '')
    }

    # Runs from before the chip held a serial were filed under its UID. Fold
    # them into the serial folder so the unit has one record.
    if ($script:ChipSerial) {
        $old = Join-Path $UnitDir ('unserialised_' + $R.Uid)
        if (Test-Path $old) {
            foreach ($f in @(Get-ChildItem -Path $old -File)) {
                if ($f.Name -eq 'notes.txt') {
                    $text = @(Get-Content -Path $f.FullName | Where-Object { $_ -notmatch '^#' -and $_.Trim() -ne '' })
                    if ($text.Count -gt 0) { Add-Content -Path $notes -Encoding UTF8 -Value (@("# From $(Split-Path $old -Leaf):") + $text) }
                } elseif ($f.Name -notin @('info.txt', 'print_label.cmd', 'label.bmp')) {
                    Move-Item -Path $f.FullName -Destination $dir -Force
                }
            }
            Remove-Item -Path $old -Recurse -Force
            Log "Folded $old into $dir"
        }
    }

    # This run's report.
    $rep = New-Object System.Collections.Generic.List[string]
    $rep.Add('frtag3 production run report')
    $rep.Add('')
    foreach ($c in $LogColumns) {
        if ($c -in @('Failures', 'Notes', 'RunLog')) { continue }
        if ($R.Contains($c) -and [string]$R[$c] -ne '') { $rep.Add(('{0,-17} {1}' -f $c, $R[$c])) }
    }
    $rep.Add(('{0,-17} sleep floor <= {1} uA, all-on {2}..{3} mA, battery +-{4} mV' -f 'Limits', $SleepMaxUA, $AllOnMinMA, $AllOnMaxMA, $BatToleranceMV))
    $rep.Add('')
    $rep.Add('Failures')
    if ($script:Fails.Count -eq 0) { $rep.Add('  none') } else { foreach ($m in $script:Fails) { $rep.Add("  - $m") } }
    $rep.Add('Notes')
    if ($script:Notes.Count -eq 0) { $rep.Add('  none') } else { foreach ($m in $script:Notes) { $rep.Add("  - $m") } }
    $rep.Add('')
    $rep.Add("Transcript: ${stamp}_run.log")
    Set-Content -Path (Join-Path $dir ('{0}_{1}_report.txt' -f $stamp, $R.Result)) -Encoding UTF8 -Value $rep

    # info.txt: identity and the whole history, rebuilt from the test log.
    $hist = @(); if (Test-Path $TestLog) { $hist = @(Import-Csv $TestLog | Where-Object { $_.Uid -eq $R.Uid }) }
    $unit = $null
    if (Test-Path $Database) { $unit = @(Import-Csv $Database | Where-Object { $_.Uid -eq $R.Uid }) | Select-Object -Last 1 }
    $inf = New-Object System.Collections.Generic.List[string]
    $inf.Add(('frtag3 unit {0}' -f $(if ($script:ChipSerial) { $script:ChipSerial } else { '(no serial yet)' })))
    $inf.Add('Written by provision_tag.ps1 and rebuilt on every run - put your own notes in notes.txt.')
    $inf.Add('')
    $id = [ordered]@{
        'Serial (OTP)' = $(if ($script:ChipSerial) { $script:ChipSerial } else { 'none' })
        'Radio id'     = $(if ($R.Contains('RadioId')) { $R.RadioId } else { '' })
        'UID'          = $R.Uid
        'DevEUI'       = $(if ($R.Contains('DevEui')) { $R.DevEui } elseif ($unit) { Get-Col $unit 'DevEui' } else { '' })
        'Role'         = $(if ($R.Contains('Role')) { $R.Role } else { $R.RoleWanted })
        'OTP slot'     = $(if ($unit) { Get-Col $unit 'OtpSlot' } else { '' })
        'In database'  = $(if ($unit) { 'since ' + (Get-Col $unit 'Timestamp') } else { 'no' })
        'Latest run'   = ('{0} {1}' -f $R.Result, $R.Timestamp)
        'Firmware'     = $(if ($R.Contains('Fw')) { 'fw ' + $R.Fw + ' bl ' + $R.Bl } else { '' })
        'Label'        = $(if ($script:ChipSerial) { 'print_label.cmd reprints it (optional argument: copies)' } else { 'none until the unit has a serial' })
    }
    foreach ($k in $id.Keys) { if ([string]$id[$k] -ne '') { $inf.Add(('{0,-14} {1}' -f $k, $id[$k])) } }
    $inf.Add('')
    $inf.Add(('Production history ({0} run{1}, from {2})' -f $hist.Count, $(if ($hist.Count -eq 1) { '' } else { 's' }), (Split-Path $TestLog -Leaf)))
    foreach ($h in $hist) {
        $inf.Add(('  {0}  {1,-6} run {2,-3} {3,-9} fw {4} bl {5}  {6}/{7}' -f (Get-Col $h 'Timestamp'), (Get-Col $h 'Result'),
                  (Get-Col $h 'RunNumber'), (Get-Col $h 'Role'), (Get-Col $h 'Fw'), (Get-Col $h 'Bl'), (Get-Col $h 'Station'), (Get-Col $h 'Operator')))
        foreach ($c in 'Failures', 'Notes') {
            $v = Get-Col $h $c
            if ($v -ne '') { $inf.Add(('      {0}: {1}' -f $c.ToLower(), $v)) }
        }
    }
    Set-Content -Path (Join-Path $dir 'info.txt') -Encoding UTF8 -Value $inf

    # print_label.cmd: double-click to reprint. Absolute path to this station's
    # print_label.ps1, with the repo-relative one as a fallback for a units
    # folder that was copied along with the repo. The role picks the layout.
    if ($script:ChipSerial) {
        Set-Content -Path (Join-Path $dir 'print_label.cmd') -Encoding ASCII -Value @(
            '@echo off',
            "rem Reprints the label of frtag3 unit $($script:ChipSerial). Written by provision_tag.ps1.",
            'rem Usage: print_label.cmd [copies]   (double-click prints one)',
            'setlocal',
            'set "COPIES=%~1"',
            'if "%COPIES%"=="" set "COPIES=1"',
            ('set "SCRIPT={0}"' -f (Join-Path $Here 'print_label.ps1')),
            'if not exist "%SCRIPT%" set "SCRIPT=%~dp0..\..\print_label.ps1"',
            ('powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%SCRIPT%" {0} -Role {1}{2} -Copies %COPIES%{3}' -f $script:ChipSerial, $Role,
                ($(if ($LabelLayout -ne '') { ' -Layout ' + $LabelLayout } else { '' }) + $(if ($LabelSheet -ne '') { ' -Sheet "' + $LabelSheet + '"' } else { '' })),
                $(if ($LabelPrinter -ne '') { ' -Printer "' + $LabelPrinter + '"' } else { '' })),
            'echo.',
            'pause')
    }

    Log "Unit folder $dir"
    Copy-Item -Path $RunLog -Destination (Join-Path $dir ($stamp + '_run.log')) -Force
}

# ---- Run --------------------------------------------------------------------

$exitCode = 1
try {
    Log ("frtag3 production run - role {0}, station {1}, operator {2}" -f $Role, $env:COMPUTERNAME, $Operator)

    $script:Cli = Find-Programmer
    if (-not $script:Cli) { Stop-Run 'STM32_Programmer_CLI.exe not found - install STM32CubeProgrammer or pass -Programmer' }

    $R.Timestamp  = $RunStamp.ToString('yyyy-MM-ddTHH:mm:ssK')
    $R.Station    = $env:COMPUTERNAME
    $R.Operator   = $Operator
    $R.RoleWanted = $Role

    # -- Power up --
    if (-not $DryRun) {
        $script:Otii = Start-Otii
        if ($script:Otii) {
            Set-Otii ('supply voltage {0} V' -f $SupplyV) 'arc_set_main_voltage' @{ device_id = $script:Otii.DeviceId; value = $SupplyV }
            Set-OtiiMain $true
            Start-Sleep -Seconds 1
            $R.SupplyV = $SupplyV
        }
    }
    $R.Otii = [bool]$script:Otii

    # -- 1. Program --
    if ($NoFlash -or $DryRun) {
        $R.Flashed = ''
    } else {
        $hex = Find-FlashHex
        if (-not $hex -or -not (Test-Path $hex)) { Stop-Run 'no firmware image - build first or pass -FlashHex' }
        Log "Programming $hex ..."
        Invoke-Programmer @('-c', 'port=SWD', 'mode=UR', '-w', $hex, '-v') | Out-Null
        $R.Flashed = Split-Path $hex -Leaf
    }

    # -- 2. Identify --
    $target  = Read-Target
    $uid     = $target.Uid
    $uidText = Format-Uid $uid
    $radioId = Get-RadioId $uid
    $idText  = '{0:X8}' -f $radioId
    $R.Uid = $uidText; $R.RadioId = $idText
    Log "UID      $uidText"
    Log "Radio id $idText  (legacy 16-bit id $('{0:X4}' -f ($radioId -band 0xFFFF)))"

    # UID word 0 holds the die's X (bits 31:16) and Y (bits 15:0) position on
    # its wafer, and the radio id keeps only the low byte of each. That names
    # one die only while X and Y both fit in a byte, so a nonzero high byte
    # means the radio id layout in LoraRadio.c does not hold for this chip.
    # This used to demand BCD digits, as RM0461 suggests; on 2026-12-17 a good
    # secondary (word 0 = 001E003D) failed that, and the console board
    # (000D0028) would have too: on these parts X and Y are plain binary.
    if (($uid[0] -band 0xFF00FF00) -ne 0) {
        Stop-Run ("UID word 0 ({0:X8}): die X or Y above 255 - the radio id layout in LoraRadio.c does not hold for this chip" -f $uid[0])
    }

    $otpCur = $target.Otp.Current
    if ($otpCur) { $script:ChipSerial = Format-Serial $otpCur.Serial }
    if ($otpCur) { Log ("OTP      serial {0} in slot {1}, {2} slots free" -f (Format-Serial $otpCur.Serial), $otpCur.Slot, $target.Otp.Free) }
    else         { Log ("OTP      no serial, {0} slots free" -f $target.Otp.Free) }

    $db = @(); if (Test-Path $Database) { $db = @(Import-Csv $Database) }
    $runs = @(); if (Test-Path $TestLog) { $runs = @(Import-Csv $TestLog | Where-Object { $_.Uid -eq $uidText }) }
    $R.RunNumber = $runs.Count + 1
    if ($runs.Count -gt 0) { Log ("Unit seen before: this is production run {0}" -f $R.RunNumber) }

    $byChip = @($db | Where-Object { $_.Uid -eq $uidText })
    $byId   = @($db | Where-Object { $_.RadioId -eq $idText -and $_.Uid -ne $uidText })
    if ($byId.Count -gt 0) {
        Stop-Run (("radio id $idText already belongs to chip {0} (serial {1}). Two chips share an id: " +
                   "set this unit aside and report it - the id derivation needs attention.") -f $byId[0].Uid, $byId[0].Serial)
    }

    $dbSerials = @($db | ForEach-Object { Get-DbSerial $_ })
    if ($Serial -ne '') {
        $sn = ConvertFrom-SerialText $Serial
        if ($null -eq $sn) { Stop-Run "-Serial '$Serial' is not 8 hex digits (e.g. 31000001)" }
        if ((Get-SerialRole $sn) -ne $Role) {
            Stop-Run ("-Serial {0} is a {1} serial; a {2} takes {3}" -f (Format-Serial $sn), (Get-SerialRole $sn), $Role, (Get-SeriesText $Role))
        }
    } else {
        # Keep the serial this chip already has - unless it is from the other
        # role's series. A radio add-on must not go out with a tag number (nor
        # a tag with an add-on number), and the firmware would refuse to write
        # it anyway, so that needs -Fix and gets the next number of its own.
        $sn = $null
        if ($byChip.Count -gt 0) { $sn = Get-DbSerial $byChip[-1] }
        elseif ($otpCur)         { $sn = [long]$otpCur.Serial }
        if ($null -ne $sn -and (Get-SerialRole $sn) -ne $Role) {
            if (-not $Fix) {
                Stop-Run (("this chip has {0} serial {1}, but the station is set up for a {2} ({3}). " +
                           "If the board really is a {2}, re-run with -Fix to give it the next {2} serial " +
                           "(uses one OTP slot); otherwise use the {1} launcher.") -f
                          (Get-SerialRole $sn), (Format-Serial $sn), $Role, (Get-SeriesText $Role))
            }
            Log ("Chip has {0} serial {1}; -Fix: re-serialising from the {2} series" -f (Get-SerialRole $sn), (Format-Serial $sn), $Role) 'Yellow'
            $sn = $null
        }
        if ($null -eq $sn) { $sn = New-Serial $dbSerials $Role }
    }
    $snText = Format-Serial $sn

    $bySerial = @($db | Where-Object { (Get-DbSerial $_) -eq $sn -and $_.Uid -ne $uidText })
    if ($bySerial.Count -gt 0) { Stop-Run ("serial $snText already belongs to chip {0} (radio id {1})" -f $bySerial[0].Uid, $bySerial[0].RadioId) }

    $needFix = $false
    if ($otpCur -and [long]$otpCur.Serial -ne $sn) {
        if (-not $Fix) { Stop-Run ("chip already holds serial {0}; to replace it with {1} re-run with -Fix (uses one of the {2} free OTP slots)" -f (Format-Serial $otpCur.Serial), $snText, $target.Otp.Free) }
        $needFix = $true
    }
    if ($byChip.Count -gt 0 -and (Get-DbSerial $byChip[-1]) -ne $sn -and -not $Fix) {
        Stop-Run ("database has this chip as serial {0}; pass -Fix to re-serialise it as {1}" -f $byChip[-1].Serial, $snText)
    }
    $needWrite = (-not $otpCur) -or $needFix
    if (-not (Test-SerialFormat $sn)) {
        # The firmware refuses to write such a serial, so stop before testing.
        # A unit that already holds one keeps it; it is only flagged.
        if ($needWrite) { Stop-Run "serial $snText is not in the 3Rnnnnnn format (version 3, revision 1-F, unit 000001-EFFFFF for a secondary, F00001-FFFFFF for a primary)" }
        Add-Note "serial $snText predates the 3Rnnnnnn format - re-serialise with -Serial <new> -Fix"
    }
    if ($needWrite -and $target.Otp.Free -eq 0) { Stop-Run 'no free OTP identity slot left on this chip' }
    $R.Serial = $snText
    Log "Serial   $snText  ($Role series)$(if ($needFix) { '  (correction)' } elseif (-not $needWrite) { '  (already in OTP)' })"

    if ($DryRun) {
        Log 'DryRun: identity and database checks passed; nothing programmed, tested or written.' 'Yellow'
        $R.Result = 'DRYRUN'
        $exitCode = 0
        throw 'run done'
    }

    $script:Port = Open-Uart (Find-ComPort)
    Log "Debug UART on $($script:Port.PortName)"

    # -- 3. Boot GPS fix (secondary) --
    # Every secondary boot runs a GNSS session before the tag enters its mode
    # (DEVICE_DISCOVERY_BOOT_GPS_TIMEOUT_S). The station lets it run - no
    # kernel session, which would cancel it - and records the tag's one-line
    # summary: the TTFF, the peak satellites tracked / in view and the peak
    # C/N0 are this unit's antenna figure. They are recorded, not judged: there
    # is no limit until golden units under the station's own sky have set one,
    # so a session without a fix is a note, not a failure.
    if ($Role -eq 'secondary') {
        Reset-Target
        Wait-Boot
        Log "Boot GPS fix: waiting up to $BOOT_GPS_TIMEOUT_S s for the tag's GNSS session ..."
        $g = Wait-Line 'gps: SESSION |boot GPS fix skipped' ($BOOT_GPS_TIMEOUT_S + 30)
        if (-not $g) {
            Add-Note 'no boot GPS session summary from the tag - firmware without the boot fix?'
        } elseif ($g -match 'boot GPS fix skipped') {
            Add-Note 'tag skipped its boot GPS fix (power class not NORMAL - supply too low?)'
        } elseif ($g -match 'result=(\S+) ttff=(\S+) t=(\d+) sv=(\d+)/(\d+) snr=(\d+)') {
            $R.GPS_result = $Matches[1]
            $R.GPS_ttff_s = $(if ($Matches[2] -eq 'none') { '' } else { $Matches[2] })
            $R.GPS_t_s    = $Matches[3]
            $R.GPS_sv     = '{0}/{1}' -f $Matches[4], $Matches[5]
            $R.GPS_snr    = $Matches[6]
            $summary = 'sv {0} tracked / {1} in view, peak C/N0 {2} dB-Hz' -f $Matches[4], $Matches[5], $Matches[6]
            if ($Matches[1] -eq 'fix') { Log ("GPS fix in {0} s, {1}" -f $Matches[2], $summary) 'Green' }
            else { Add-Note ("no GPS fix in the boot session ({0} after {1} s), {2}" -f $Matches[1], $Matches[3], $summary) }
        } else {
            Add-Note "unrecognised GPS session line: $g"
        }
    }

    # -- 4. Session + production test --
    Reset-Target
    Wait-Boot
    $st = Connect-Kernel
    Log ("Tag      {0} {1} fw {2} bl {3} bat {4} sol {5}" -f $st.RadioId, $st.Role, $st.Fw, $st.Bl, $st.Bat, $st.Sol)
    $R.Role = $st.Role; $R.Fw = $st.Fw; $R.Bl = $st.Bl
    if ($st.Role -ne $Role) { Stop-Run "tag reports role '$($st.Role)' but the station is set up for '$Role' - check the board and -Role" }
    if ($st.RadioId -ne $idText) { Stop-Run "tag reports radio id $($st.RadioId), SWD derived $idText" }

    Send-Line ("u {0}" -f $HoldS)
    $pt = Wait-Line '^PT v1 ' 30
    if (-not $pt) { Stop-Run 'no production test result (kernel u) - firmware too old?' }
    $kv = @{}
    foreach ($m in [regex]::Matches($pt, '(\w+)=(\S+)')) { $kv[$m.Groups[1].Value] = $m.Groups[2].Value }
    foreach ($k in 'flash', 'acc', 'gps', 'radio', 'nf', 'bat', 'sol', 'flashdetail') {
        if ($kv.ContainsKey($k)) { $R["PT_$k"] = $kv[$k] }
    }
    foreach ($k in 'flash', 'acc', 'gps', 'radio') {
        if ($kv.ContainsKey($k) -and $kv[$k] -eq 'FAIL') {
            Add-Fail ("production test: {0} FAIL{1}" -f $k, $(if ($k -eq 'flash') { " ($($kv['flashdetail']))" } else { '' }))
        }
    }
    $ptPass = ($kv['result'] -eq 'PASS')
    if ($ptPass) { Log 'Production test checks PASS' 'Green' }

    if ($script:Otii -and $Role -eq 'secondary' -and $kv['bat'] -match '^\d+$') {
        $diff = [math]::Abs([int]$kv['bat'] - [int]($SupplyV * 1000))
        if ($diff -gt $BatToleranceMV) { Add-Fail ("battery reads {0} mV, Otii supplies {1} mV (tolerance {2})" -f $kv['bat'], [int]($SupplyV * 1000), $BatToleranceMV) }
    }

    if ($HoldS -gt 0) {
        if (-not (Wait-Line '^PT hold ' 10)) { Add-Fail 'production test did not enter its all-on hold' }
        elseif ($script:Otii) {
            Start-Sleep -Seconds $ALLON_SETTLE_S
            $ms = [math]::Max(1000, ($HoldS - $ALLON_SETTLE_S - 1) * 1000)
            $m = Measure-Current $ms
            if ($m) {
                $ma = [math]::Round($m.Avg * 1e3, 3)
                $R.AllOn_mA = $ma; $R.AllOnMax_mA = [math]::Round($m.Max * 1e3, 2)
                if ($ma -lt $AllOnMinMA -or $ma -gt $AllOnMaxMA) { Add-Fail ("all-on current {0} mA outside {1}..{2} mA" -f $ma, $AllOnMinMA, $AllOnMaxMA) }
                else { Log ("All-on current {0} mA (limits {1}..{2})" -f $ma, $AllOnMinMA, $AllOnMaxMA) 'Green' }
            }
        }
    }
    if (-not (Wait-Line '^PT done' ($HoldS + 15))) { Add-Fail 'production test did not finish' }

    # -- 5. Serial --
    if ($needWrite) {
        if (-not $ptPass) {
            Add-Fail 'serial not written: the production test failed'
        } else {
            $cmd = "N $snText $idText$(if ($needFix) { ' fix' })"
            Log "Writing serial: $cmd"
            Send-Line $cmd
            $reply = Wait-Line ('^N {0} {1}: ' -f $snText, $idText) 10
            if (-not $reply) { Add-Fail 'no reply to the N command' }
            elseif ($reply -notmatch ': (written|already set to this serial) ') { Add-Fail "the tag refused the serial: $reply" }
            else { Log $reply }
        }
    }
    Send-Line 'n'
    $nLine = Wait-Line '^serial: ' 5
    if (-not $nLine) { Add-Fail "no reply to 'n'" }
    elseif ($nLine -match '^serial: ([0-9A-F]{8}) ') { $R.SerialOnTag = $Matches[1]; $script:ChipSerial = $Matches[1] }
    else { $R.SerialOnTag = 'none' }

    # -- 5b. LoRaWAN DevEUI (secondary) --
    # Read from the tag rather than derived here: the firmware's own answer is
    # by definition what it will join with. Its absence is a note, not a fail -
    # firmware before kernel 'l' still provisions.
    if ($Role -eq 'secondary') {
        Send-Line 'l'
        $lLine = Wait-Line '^lorawan: DevEUI=' 5
        if ($lLine -and $lLine -match '^lorawan: DevEUI=([0-9A-F]{16}) ') {
            $R.DevEui = $Matches[1]
            Log "DevEUI   $($R.DevEui)"
        } else {
            Add-Note "no DevEUI from the tag (kernel 'l') - firmware too old?"
        }
    }

    # -- 6. Sleep current, both roles --
    # Measured only here, after every peripheral has been through the
    # production test, so it proves that everything the test switched on was
    # switched off and de-initialised again. (Until 2026-12-11 a secondary was
    # also measured once before the test, as SleepStart; that pass is gone and
    # its columns stay empty.)
    #
    # The ST-LINK must be off the tag while it is measured: its SWD and VCP
    # lines feed current into the sleeping MCU's pins (0.26 mA on the first
    # V3 RevA primary with it attached, against a 5 uA limit). So the station
    # closes the UART, asks the operator to unplug the ST-LINK cable at the
    # tag and waits for a key, measures, then asks for it to be plugged back
    # in - step 7 needs SWD again. Unplug it at the tag, not at the PC: an
    # ST-LINK without USB power still hangs on the tag's pins.
    if ($Role -eq 'secondary') {
        Send-Line 'P'
        if (-not (Wait-Line 'production sleep - wakes' 5)) { Add-Fail "tag did not acknowledge 'P'" }
    } else {
        # A primary has no production sleep. After 'x' it stays awake until
        # its boot window ends (APP_BOOT_WINDOW_MS after boot; an open kernel
        # session holds the window, so it ends on the first heartbeat after
        # 'x' if the session outlasted it), puts its radio to sleep and drops
        # into STOP2 between scheduled wakes - on the first V3 RevA primary,
        # 3.7 mA awake to 0.26 mA within a second of the line below
        # (2026-12-11, bench image, ST-LINK attached). Its next scheduled wake
        # is minutes away, well clear of the measurement. The firmware skips
        # the line when an AppTask pass happens to be running at that moment
        # (the pass sleeps the radio at its own tail), so a missing line is a
        # note and the current is measured anyway: the limit judges it.
        Send-Line 'x'
        [void](Wait-Line '^bye' 5)
    }
    # Both roles: the MCU stays awake (~2.2 mA on a secondary) until the boot
    # window ends, and only then sleeps. Until 2026-12-17 only a primary
    # waited for this line; 31000003 then failed at 2199 uA because the
    # operator unplugged and pressed a key 10 s after 'P' while the tag stayed
    # awake ~15 s, and dropped to 19 uA only in the last 0.3 s of the window.
    if ($script:Otii) {
        Log "Waiting for the $Role to end its boot window and sleep ..."
        if (-not (Wait-Line 'boot window over - radio asleep' ($BOOT_WINDOW_S + 10))) {
            Add-Note "no 'boot window over' line from the $Role - sleep current measured regardless"
        }
    }
    if ($script:Otii) {
        $script:Port.Close()
        Wait-Operator 'Unplug the ST-LINK cable from the tag now (at the tag, not the USB end).'
        Measure-Sleep 'SleepEnd'
        Wait-Operator 'Plug the ST-LINK cable back into the tag now.'
    }

    # -- 7. Independent OTP check over SWD (inside the next boot window) --
    if ($R.Contains('SerialOnTag') -and $R.SerialOnTag -ne 'none') {
        Reset-Target
        Start-Sleep -Seconds 3
        $after = Read-Target
        $cur = $after.Otp.Current
        $script:ChipSerial = $(if ($cur) { Format-Serial $cur.Serial } else { $null })
        if (-not $cur)                    { Add-Fail 'OTP holds no valid identity record' }
        elseif ([long]$cur.Serial -ne $sn) { Add-Fail ("OTP holds serial {0}, expected {1}" -f (Format-Serial $cur.Serial), $snText) }
        elseif ($cur.RadioId -ne $radioId) { Add-Fail ("OTP record names radio id {0:X8}, expected {1}" -f $cur.RadioId, $idText) }
        else { Log ("OTP verified: slot {0}, serial {1}, {2} slots free" -f $cur.Slot, (Format-Serial $cur.Serial), $after.Otp.Free) 'Green' }

        $known = @($db | Where-Object { $_.Uid -eq $uidText -and (Get-DbSerial $_) -eq $sn }).Count -gt 0
        if ($cur -and [long]$cur.Serial -eq $sn -and -not $known) {
            [pscustomobject]@{
                Timestamp = $R.Timestamp; Serial = $snText; RadioId = $idText; Uid = $uidText
                OtpSlot = $cur.Slot; Role = $Role; Firmware = $R.Fw; Operator = $Operator
                DevEui = $(if ($R.Contains('DevEui')) { $R.DevEui } else { '' })
            } | Export-Csv -Path $Database -Append -NoTypeInformation -Force
            Log "Unit recorded in $Database"
        }
    }

    # Only a unit that passed everything goes to TTN: a failed one must not
    # be able to join the network as if it were in the fleet.
    if ($script:Fails.Count -eq 0 -and $R.Contains('DevEui')) { Add-TtnImportRow $R.DevEui $snText }

    # -- 7b. Label: only for a unit that passed, with the serial it carries
    # verified in OTP, so a label can never name a serial the chip lacks.
    if ($script:Fails.Count -eq 0 -and $script:ChipSerial -eq $snText) { Invoke-LabelPrint $snText }

    if ($script:Fails.Count -eq 0) { $exitCode = 0 }
}
catch {
    if ($_.Exception.Message -notin @('run aborted', 'run done')) { Add-Fail ("script error: " + $_.Exception.Message) }
}
finally {
    if ($script:Port -and $script:Port.IsOpen) { $script:Port.Close() }
    Stop-Otii

    if (-not $R.Contains('Result')) { $R.Result = $(if ($script:Fails.Count -eq 0) { 'PASS' } else { 'FAIL' }) }
    $R.Failures = ($script:Fails -join '; ')
    $R.Notes    = ($script:Notes -join '; ')
    $R.RunLog   = Split-Path $RunLog -Leaf

    if (-not $DryRun) {   # a dry run leaves no row, even when it stops early
        # Fixed column set so rows from different runs line up whatever a run
        # managed to fill in.
        # -Force on append: a log started before a column was added keeps its
        # own header, and the new column is dropped from its rows rather than
        # failing the run at its very end.
        # A log whose header lacks a column this script now writes
        # (SleepEndAvg_uA, 2026-12-11) is rewritten once with the current
        # column set, old rows empty in the new columns, so the new column is
        # kept from then on. Written to a temporary file first, so a failure
        # leaves the old log as it was.
        if (Test-Path $TestLog) {
            $have = @((Get-Content -Path $TestLog -TotalCount 1) -split ',' | ForEach-Object { $_.Trim('"') })
            if (@($LogColumns | Where-Object { $_ -notin $have }).Count -gt 0) {
                try {
                    $tmp = "$TestLog.upgrade"
                    @(Import-Csv $TestLog) | Select-Object -Property $LogColumns |
                        Export-Csv -Path $tmp -NoTypeInformation
                    Move-Item -Path $tmp -Destination $TestLog -Force
                    Log "Test log header upgraded to the current column set"
                } catch {
                    Log "test log header not upgraded ($($_.Exception.Message)) - new columns dropped from this row" 'Yellow'
                }
            }
        }
        $row = [ordered]@{}
        foreach ($c in $LogColumns) { $row[$c] = $(if ($R.Contains($c)) { $R[$c] } else { '' }) }
        [pscustomobject]$row | Export-Csv -Path $TestLog -Append -NoTypeInformation -Force
    }

    Log ''
    if ($R.Result -eq 'PASS') {
        Log ("PASS   SN {0}    ID {1}" -f $R.Serial, $R.RadioId) 'Green'
    } elseif ($R.Result -eq 'FAIL') {
        Log ("FAIL   {0}" -f $R.Failures) 'Red'
    }

    # Last, so the transcript copied into the unit folder is complete. A
    # problem here is logged but cannot change a result already recorded.
    try { Write-UnitFolder } catch { Log ("could not update the unit folder: " + $_.Exception.Message) 'Red' }
}
exit $exitCode
