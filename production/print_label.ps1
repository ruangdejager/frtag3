# print_label.ps1
#
# Prints the frtag3 unit label on the Brother PT-P750W from a P-touch Editor
# layout beside this script. -Role picks the layout:
#   secondary (default)  frtag3_label.lbx - the Farmranger logo, a QR code and
#                        the serial number in plain text, for the collar tag.
#   primary              Label_Prim.lbx Sheet 2 - the serial number in plain
#                        text only, for the daughter board that plugs into the
#                        fr9.
#
# provision_tag.ps1 calls this for every unit that passes, and writes a
# print_label.cmd into each unit's folder that calls it again for a reprint.
# It can also be run by hand:
#   .\print_label.ps1 31000001
#   .\print_label.ps1 31000001 -Copies 2
#   .\print_label.ps1 31000001 -NoPrint -PreviewFile .\label.bmp   (no tape used)
#   .\print_label.ps1 31F00001 -Role primary
#   .\print_label.ps1 31000001 -Layout primary   (a tag with the primary's label)
#   .\print_label.ps1 31000001 -Layout primary -Sheet 6   (its Sheet 6)
#
# -Layout picks the layout on its own when it should differ from the role's,
# e.g. the text-only primary label on a secondary, and -Sheet picks a sheet
# of a multi-sheet layout other than the layout's own (see "The layouts").
# -Role still decides which serials are accepted.
#
# The serial must belong to the role (class digit F for a primary, any other
# for a secondary, see fr_app/settings/Identity.c), so a primary's serial can
# never come out on a tag's label or the other way round.
#
# What goes on the label
#   The QR code and the text are filled from the same string, so they cannot
#   disagree: <Prefix><serial>, e.g. T31000001. The QR code carries a CR LF
#   after it, as the original layout had (P-touch "\D\A"), so a keyboard-wedge
#   scanner presses Enter after reading a label into a form or spreadsheet.
#   After filling, the script reads the objects back from the layout and
#   refuses to print if they differ from what was written. The primary label
#   has no QR code, only the text.
#
# The layouts
#   frtag3_label.lbx is the "Sheet 4" layout from the Tagskaap LayoutV3.lbx
#   (P-touch Editor 6.13), cut down to that one sheet, with its two variable
#   objects named "QR" and "Serial" (Properties > Object name in P-touch
#   Editor). Edit it there; keep those two names, or this script cannot find
#   the fields. The sample data saved in the layout is overwritten on every
#   print. The printer saved in the layout (the Wi-Fi queue "Brother PT-P750W")
#   is used unless -Printer names another queue, e.g. "Brother PT-P750W USB".
#
#   Label_Prim.lbx is the whole multi-sheet Tagskaap layout as saved from
#   P-touch Editor. The primary label is "Sheet 2" (the serial as text,
#   object "Text3"); "Sheet 6" (also the serial as text in an object "Text3",
#   on a different tape format) is the label provision_secondary_primlabel.cmd
#   puts on secondaries. b-PAC opens and prints only the sheet that was
#   active when the file was saved, and it has no call to change it, so the
#   script never trusts the saved one: it copies the layout to %TEMP%, sets
#   the active sheet in that copy's label.xml (<pt:body currentSheet=...>) to
#   the sheet it wants, prints the copy and deletes it. The file itself can
#   be saved on any sheet. Because Sheets 2 and 6 both call their object
#   Text3, a found object would not prove the right sheet; this does.
#   Renaming a sheet or that object in P-touch Editor means changing $Layouts
#   below. Keep "Auto line feed" off on the serial text (Properties > Text
#   control) and the frame as long as the label: P-touch's sample text
#   T2108B4F1 is narrower than many real serials, and with auto line feed on
#   T3100003A came out on 2026-12-22 with its last digit on a second line.
#   With it off and "shrink" on, a serial that does not fit is shrunk instead.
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
    [ValidateSet('secondary', 'primary')]
    [string] $Role = 'secondary',   # which serials are accepted; picks the layout unless -Layout does
    [ValidateSet('', 'secondary', 'primary')]
    [string] $Layout = '',          # empty = the role's layout, see "The layouts"
    [string] $Template = '',        # empty = the role's layout beside this script
    [string] $Sheet = '',           # sheet of a multi-sheet layout, e.g. 6 or 'Sheet 6'; empty = the layout's own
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

# Per layout: the file, the sheet to print ('' = a single-sheet file, used as
# saved) and its variable objects. Qr '' = no QR code.
$Layouts = @{
    'secondary' = @{ File = 'frtag3_label.lbx'; Sheet = '';        Qr = 'QR'; Text = 'Serial' }
    'primary'   = @{ File = 'Label_Prim.lbx';   Sheet = 'Sheet 2'; Qr = '';   Text = 'Text3'  }
}
if ($Layout -eq '') { $Layout = $Role }
$OBJ_QR   = $Layouts[$Layout].Qr
$OBJ_TEXT = $Layouts[$Layout].Text

function Fail([string] $msg) {
    Write-Host "label: $msg" -ForegroundColor Red
    exit 1
}

# ---- Serial -----------------------------------------------------------------

$t = $Serial.Trim()
if ($Prefix -ne '' -and $t.StartsWith($Prefix, [StringComparison]::OrdinalIgnoreCase)) { $t = $t.Substring($Prefix.Length) }
if ($t -match '^0[xX]') { $t = $t.Substring(2) }
if ($t -notmatch '^[0-9A-Fa-f]{8}$') { Fail "'$Serial' is not a serial number (8 hex digits, e.g. 31000001)" }
# Class digit (0xVRCNNNNN): F is a primary, anything else a secondary.
$isPrimarySerial = ($t.Substring(2, 1) -eq 'F' -or $t.Substring(2, 1) -eq 'f')
if ($isPrimarySerial -ne ($Role -eq 'primary')) { Fail "serial $t is not a $Role serial (class F is a primary, any other class a secondary) - wrong -Role?" }
$labelText = $Prefix + $t.ToUpper()
$qrText    = $labelText + $QR_SUFFIX

if ($NoPrint -and $PreviewFile -eq '') { Fail '-NoPrint without -PreviewFile does nothing' }
# Resolved here, not as the parameter default: Windows PowerShell 5.1 leaves
# $PSScriptRoot empty in the defaults of a [CmdletBinding()] script started
# with powershell.exe -File, which is how print_label.cmd and
# provision_tag.ps1 start this one.
if ($Template -eq '') { $Template = Join-Path (Split-Path -Parent $PSCommandPath) $Layouts[$Layout].File }
if (-not (Test-Path $Template)) { Fail "layout $Template not found" }
$Template = (Resolve-Path $Template).Path
if ($Sheet -eq '') { $Sheet = $Layouts[$Layout].Sheet }
elseif ($Sheet -match '^\d+$') { $Sheet = 'Sheet ' + $Sheet }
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

# A copy of the layout with $Sheet as its active sheet (see "The layouts").
$sheetCopy = $null
if ($Sheet -ne '') {
    try {
        Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
        $sheetCopy = Join-Path $env:TEMP ('frtag3_label_{0}.lbx' -f [guid]::NewGuid().ToString('N'))
        Copy-Item -LiteralPath $Template -Destination $sheetCopy
        $zip = [IO.Compression.ZipFile]::Open($sheetCopy, [IO.Compression.ZipArchiveMode]::Update)
        try {
            $entry = $zip.GetEntry('label.xml')
            if ($null -eq $entry) { throw 'no label.xml in the layout' }
            $rd = New-Object IO.StreamReader($entry.Open(), (New-Object Text.UTF8Encoding($false)))
            $xml = $rd.ReadToEnd(); $rd.Close()
            if ($xml -notmatch ('<\w+:sheet name="' + [regex]::Escape($Sheet) + '"')) {
                $have = ([regex]::Matches($xml, '<\w+:sheet name="([^"]*)"') | ForEach-Object { $_.Groups[1].Value }) -join ', '
                throw "layout has no sheet '$Sheet' (it has: $have)"
            }
            $re = [regex]'(<pt:body\b[^>]*\bcurrentSheet=")[^"]*(")'
            if (-not $re.IsMatch($xml)) { throw 'no currentSheet in label.xml' }
            $xml = $re.Replace($xml, '${1}' + $Sheet + '${2}', 1)
            $entry.Delete()
            $wr = New-Object IO.StreamWriter($zip.CreateEntry('label.xml').Open(), (New-Object Text.UTF8Encoding($false)))
            $wr.Write($xml); $wr.Close()
        } finally { $zip.Dispose() }
    } catch {
        if ($sheetCopy) { Remove-Item -LiteralPath $sheetCopy -Force -ErrorAction SilentlyContinue }
        [void][Runtime.InteropServices.Marshal]::ReleaseComObject($doc)
        Fail ("could not select {0} of {1}: {2}" -f $Sheet, $Template, $_.Exception.Message)
    }
}
# [string]: a Join-Path result reaches COM wrapped and fails with a type mismatch.
[string] $openPath = $(if ($sheetCopy) { [string]$sheetCopy } else { $Template })

$ok = $false
try {
    if (-not (Invoke-Com $doc 'Open' @($openPath))) { Fail "b-PAC could not open $Template (error $(Get-BpacError))" }

    $txt = Invoke-Com $doc 'GetObject' @($OBJ_TEXT)
    if ($null -eq $txt) {
        Fail ("layout has no object named '{0}' on its active sheet - name the serial text that way in P-touch Editor (Properties > Object name), and save the file on the label's sheet" -f $OBJ_TEXT)
    }
    $qr = $null
    if ($OBJ_QR -ne '') {
        $qr = Invoke-Com $doc 'GetObject' @($OBJ_QR)
        if ($null -eq $qr) { Fail ("layout has no object named '{0}' - name the QR code that way in P-touch Editor (Properties > Object name)" -f $OBJ_QR) }
        Set-Com $qr 'Text' $qrText
    }
    Set-Com $txt 'Text' $labelText

    # Read back: the whole point of the label is that these agree.
    $qrBack  = $(if ($qr) { ([string](Get-Com $qr 'Text')).TrimEnd("`r", "`n") } else { $labelText })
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
        Write-Host ("label: {0} x {1} sent to {2}{3}" -f $Copies, $labelText, $queue, $(if ($Sheet -ne '') { " ($(Split-Path $Template -Leaf) $Sheet)" } else { '' })) -ForegroundColor Green
    }
    $ok = $true
}
finally {
    try { [void](Invoke-Com $doc 'Close') } catch { }
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($doc)
    if ($sheetCopy) { Remove-Item -LiteralPath $sheetCopy -Force -ErrorAction SilentlyContinue }
}
if ($ok) { exit 0 } else { exit 1 }
