# print_label.ps1
#
# Prints the frtag3 unit label on the Brother PT-P750W: the Farmranger logo, a
# QR code and the serial number in plain text, from the P-touch Editor layout
# frtag3_label.lbx beside this script.
#
# provision_tag.ps1 calls this for every unit that passes, and writes a
# print_label.cmd into each unit's folder that calls it again for a reprint.
# It can also be run by hand:
#   .\print_label.ps1 31000001
#   .\print_label.ps1 31000001 -Copies 2
#   .\print_label.ps1 31000001 -NoPrint -PreviewFile .\label.bmp   (no tape used)
#
# What goes on the label
#   The QR code and the text are filled from the same string, so they cannot
#   disagree: <Prefix><serial>, e.g. T31000001. The QR code carries a CR LF
#   after it, as the original layout had (P-touch "\D\A"), so a keyboard-wedge
#   scanner presses Enter after reading a label into a form or spreadsheet.
#   After filling, the script reads both objects back from the layout and
#   refuses to print if they differ.
#
# The layout
#   frtag3_label.lbx is the "Sheet 4" layout from the Tagskaap LayoutV3.lbx
#   (P-touch Editor 6.13), cut down to that one sheet, with its two variable
#   objects named "QR" and "Serial" (Properties > Object name in P-touch
#   Editor). Edit it there; keep those two names, or this script cannot find
#   the fields. The sample data saved in the layout is overwritten on every
#   print. The printer saved in the layout (the Wi-Fi queue "Brother PT-P750W")
#   is used unless -Printer names another queue, e.g. "Brother PT-P750W USB".
#
# Requirements
#   Brother b-PAC Client Component (the COM interface P-touch layouts are
#   filled and printed through; P-touch Editor alone does not provide it).
#   Free from Brother's developer pages (b-PAC SDK download,
#   https://support.brother.com/g/s/es/dev/en/bpac/download/index.html).
#   Install the 64-bit Client Component for 64-bit Windows PowerShell; with
#   only the 32-bit one installed this script re-runs itself in the 32-bit
#   PowerShell, which also works.
#
# Exit code 0 when the label was printed (or, with -NoPrint, exported), 1
# otherwise. Errors go to the error stream with the reason.

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string] $Serial,               # 8 hex digits; a leading T or 0x is accepted

    [ValidateRange(1, 20)]
    [int]    $Copies = 1,
    [string] $Printer = '',         # Windows printer queue; empty = the one saved in the layout
    [string] $Template = '',        # empty = frtag3_label.lbx beside this script
    [string] $Prefix = 'T',         # printed in front of the serial, in the text and the QR code
    [string] $PreviewFile = '',     # also export the filled label as a .bmp here
    [switch] $NoPrint,              # export only (needs -PreviewFile)

    [switch] $InWow64               # internal: set when re-run in 32-bit PowerShell
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'

# b-PAC constants (bpac.tlb).
$BPO_DEFAULT  = 0      # PrintOptionConstants.bpoDefault: cut and quality as set in the driver
$BEXP_BMP     = 4      # ExportType.bexpBmp
$EXPORT_DPI   = 180    # PT-P750W head resolution
$QR_SUFFIX    = "`r`n" # see "What goes on the label"
$OBJ_QR       = 'QR'
$OBJ_TEXT     = 'Serial'

function Fail([string] $msg) {
    Write-Host "label: $msg" -ForegroundColor Red
    exit 1
}

# ---- Serial -----------------------------------------------------------------

$t = $Serial.Trim()
if ($Prefix -ne '' -and $t.StartsWith($Prefix, [StringComparison]::OrdinalIgnoreCase)) { $t = $t.Substring($Prefix.Length) }
if ($t -match '^0[xX]') { $t = $t.Substring(2) }
if ($t -notmatch '^[0-9A-Fa-f]{8}$') { Fail "'$Serial' is not a serial number (8 hex digits, e.g. 31000001)" }
$labelText = $Prefix + $t.ToUpper()
$qrText    = $labelText + $QR_SUFFIX

if ($NoPrint -and $PreviewFile -eq '') { Fail '-NoPrint without -PreviewFile does nothing' }
# Resolved here, not as the parameter default: Windows PowerShell 5.1 leaves
# $PSScriptRoot empty in the defaults of a [CmdletBinding()] script started
# with powershell.exe -File, which is how print_label.cmd and
# provision_tag.ps1 start this one.
if ($Template -eq '') { $Template = Join-Path (Split-Path -Parent $PSCommandPath) 'frtag3_label.lbx' }
if (-not (Test-Path $Template)) { Fail "layout $Template not found" }
$Template = (Resolve-Path $Template).Path
if ($PreviewFile -ne '') { $PreviewFile = [IO.Path]::GetFullPath($PreviewFile) }

# ---- b-PAC --------------------------------------------------------------------

try {
    $doc = New-Object -ComObject 'bpac.Document'
} catch {
    # A 64-bit PowerShell cannot load the 32-bit Client Component. Try once
    # more in the 32-bit PowerShell before giving up.
    $wow = Join-Path $env:WINDIR 'SysWOW64\WindowsPowerShell\v1.0\powershell.exe'
    if ([Environment]::Is64BitProcess -and -not $InWow64 -and (Test-Path $wow)) {
        $argList = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $PSCommandPath)
        foreach ($k in $PSBoundParameters.Keys) {
            $v = $PSBoundParameters[$k]
            if ($v -is [System.Management.Automation.SwitchParameter]) { if ($v) { $argList += "-$k" } }
            # Windows PowerShell drops an empty argument on the way to a native
            # program, which would shift every argument after it.
            elseif ([string]$v -ne '') { $argList += "-$k"; $argList += [string]$v }
        }
        $argList += '-InWow64'
        & $wow @argList
        exit $LASTEXITCODE
    }
    $why = $(if ($_.Exception.Message -match '80040154') { 'bpac.Document is not registered' } else { $_.Exception.Message.Trim() })
    Fail ("Brother b-PAC is not installed ($why) - install the b-PAC Client Component, see the top of print_label.ps1")
}

# b-PAC's objects carry no type information PowerShell can use: methods on the
# document happen to resolve, but every property (Text, Name, ErrorCode,
# Printer) fails under StrictMode with "property cannot be found". Every call
# therefore goes through IDispatch by name.
function Get-Com($o, [string] $name) {
    return [System.__ComObject].InvokeMember($name, [Reflection.BindingFlags]::GetProperty, $null, $o, $null)
}
function Set-Com($o, [string] $name, $value) {
    [void][System.__ComObject].InvokeMember($name, [Reflection.BindingFlags]::SetProperty, $null, $o, [object[]]@($value))
}
function Invoke-Com($o, [string] $name, [object[]] $argv = @()) {
    return [System.__ComObject].InvokeMember($name, [Reflection.BindingFlags]::InvokeMethod, $null, $o, $argv)
}
function Get-BpacError { try { return (Get-Com $doc 'ErrorCode') } catch { return '?' } }

$ok = $false
try {
    if (-not (Invoke-Com $doc 'Open' @($Template))) { Fail "b-PAC could not open $Template (error $(Get-BpacError))" }

    $qr  = Invoke-Com $doc 'GetObject' @($OBJ_QR)
    $txt = Invoke-Com $doc 'GetObject' @($OBJ_TEXT)
    if ($null -eq $qr -or $null -eq $txt) {
        Fail ("layout has no object named '{0}' or '{1}' - name the QR code and the serial text that way in P-touch Editor (Properties > Object name)" -f $OBJ_QR, $OBJ_TEXT)
    }
    Set-Com $qr  'Text' $qrText
    Set-Com $txt 'Text' $labelText

    # Read back: the whole point of the label is that these two agree.
    $qrBack  = ([string](Get-Com $qr 'Text')).TrimEnd("`r", "`n")
    $txtBack = [string](Get-Com $txt 'Text')
    if ($qrBack -ne $labelText -or $txtBack -ne $labelText) {
        Fail "layout did not take the data (QR '$qrBack', text '$txtBack', wanted '$labelText')"
    }

    if ($Printer -ne '') {
        if (-not (Invoke-Com $doc 'SetPrinter' @($Printer, $true))) { Fail "printer '$Printer' not available to b-PAC (error $(Get-BpacError))" }
    }
    $bpPrinter = Get-Com $doc 'Printer'
    $queue = [string](Get-Com $bpPrinter 'Name')

    if ($PreviewFile -ne '') {
        $dir = Split-Path $PreviewFile -Parent
        if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
        if (Invoke-Com $doc 'Export' @($BEXP_BMP, $PreviewFile, $EXPORT_DPI)) { Write-Host "label: preview $PreviewFile" }
        elseif ($NoPrint) { Fail "export to $PreviewFile failed (error $(Get-BpacError))" }
        else { Write-Host "label: preview export failed (error $(Get-BpacError)), printing anyway" -ForegroundColor Yellow }
    }

    if (-not $NoPrint) {
        # An offline queue would otherwise take the job and report success.
        if (-not (Invoke-Com $bpPrinter 'IsPrinterOnline' @($queue))) {
            Fail "printer '$queue' is offline - switch it on and connect it, or pick the other queue with -Printer ('Brother PT-P750W' is Wi-Fi, 'Brother PT-P750W USB' is USB)"
        }
        if (-not (Invoke-Com $doc 'StartPrint' @("frtag3 $labelText", $BPO_DEFAULT))) { Fail "StartPrint failed (error $(Get-BpacError))" }
        if (-not (Invoke-Com $doc 'PrintOut' @($Copies, $BPO_DEFAULT))) { [void](Invoke-Com $doc 'EndPrint'); Fail "PrintOut failed (error $(Get-BpacError))" }
        if (-not (Invoke-Com $doc 'EndPrint')) { Fail "EndPrint failed (error $(Get-BpacError))" }
        Write-Host ("label: {0} x {1} sent to {2}" -f $Copies, $labelText, $queue) -ForegroundColor Green
    }
    $ok = $true
}
finally {
    try { [void](Invoke-Com $doc 'Close') } catch { }
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($doc)
}
if ($ok) { exit 0 } else { exit 1 }
