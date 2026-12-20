# Formats the pandoc output in Microsoft Word: called by buildReport.py.
#   formatReport.ps1 <in.docx> <out.docx> <out.pdf>
param([string]$in, [string]$out, [string]$pdf)
$ErrorActionPreference = "Stop"

function Rgb([int]$r, [int]$g, [int]$b) { return $r + 256 * $g + 65536 * $b }
$navy = Rgb 31 56 100
$teal = Rgb 0 112 140
$grey = Rgb 89 89 89
$light = Rgb 217 226 243
$rule = Rgb 191 191 191

function Style($doc, [string]$name) { try { return $doc.Styles.Item($name) } catch { return $null } }
function Set-Para($doc, [string]$name, [scriptblock]$f) { $s = Style $doc $name; if ($s) { & $f $s } }

$word = New-Object -ComObject Word.Application
$d = $null
$word.Visible = $false
$word.DisplayAlerts = 0
try {
    $d = $word.Documents.Open($in)

    # page: A4, 2.5 cm margins, page numbers in the footer except on the cover
    $cm = 28.3465
    foreach ($sec in $d.Sections) {
        $ps = $sec.PageSetup
        $ps.PaperSize = 7          # A4
        $ps.TopMargin = 2.5 * $cm; $ps.BottomMargin = 2.5 * $cm
        $ps.LeftMargin = 2.5 * $cm; $ps.RightMargin = 2.5 * $cm
        $ps.DifferentFirstPageHeaderFooter = -1
        $null = $sec.Footers.Item(1).PageNumbers.Add(1, $false)
        $sec.Footers.Item(1).Range.Font.Size = 9
        $sec.Footers.Item(1).Range.Font.Color = $grey
    }
    $textWidth = $d.Sections.Item(1).PageSetup.PageWidth - 5 * $cm

    # body text: Calibri 11, justified, even spacing
    Set-Para $d "Normal" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 11
        $s.ParagraphFormat.SpaceAfter = 6; $s.ParagraphFormat.LineSpacingRule = 5; $s.ParagraphFormat.LineSpacing = 13.8 }
    foreach ($n in "Body Text", "First Paragraph") {
        Set-Para $d $n { param($s) $s.ParagraphFormat.Alignment = 3; $s.ParagraphFormat.SpaceBefore = 0; $s.ParagraphFormat.SpaceAfter = 6
            $s.Font.Name = "Calibri"; $s.Font.Size = 11 }
    }
    Set-Para $d "Compact" { param($s) $s.ParagraphFormat.Alignment = 0; $s.ParagraphFormat.SpaceBefore = 0; $s.ParagraphFormat.SpaceAfter = 2
        $s.Font.Name = "Calibri"; $s.Font.Size = 11 }

    # headings: each main section starts on a new page
    Set-Para $d "Heading 2" { param($s) $s.Font.Name = "Calibri Light"; $s.Font.Size = 20; $s.Font.Bold = 0; $s.Font.Color = $navy
        $s.ParagraphFormat.PageBreakBefore = -1; $s.ParagraphFormat.SpaceBefore = 0; $s.ParagraphFormat.SpaceAfter = 12
        $s.ParagraphFormat.KeepWithNext = -1
        $b = $s.ParagraphFormat.Borders.Item(-3); $b.LineStyle = 1; $b.LineWidth = 8; $b.Color = $navy }
    Set-Para $d "Heading 3" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 13.5; $s.Font.Bold = -1; $s.Font.Color = $teal
        $s.ParagraphFormat.SpaceBefore = 14; $s.ParagraphFormat.SpaceAfter = 6; $s.ParagraphFormat.KeepWithNext = -1 }
    Set-Para $d "Heading 4" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 11.5; $s.Font.Bold = -1; $s.Font.Italic = 0; $s.Font.Color = $navy
        $s.ParagraphFormat.SpaceBefore = 10; $s.ParagraphFormat.SpaceAfter = 4; $s.ParagraphFormat.KeepWithNext = -1 }

    # figures and captions: centred, the figure kept with its caption
    foreach ($n in "Figure", "Captioned Figure") {
        Set-Para $d $n { param($s) $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.KeepWithNext = -1
            $s.ParagraphFormat.SpaceBefore = 8; $s.ParagraphFormat.SpaceAfter = 2 }
    }
    foreach ($n in "Image Caption", "Table Caption") {
        Set-Para $d $n { param($s) $s.ParagraphFormat.Alignment = 1; $s.Font.Italic = -1; $s.Font.Size = 9.5; $s.Font.Color = $grey
            $s.ParagraphFormat.SpaceAfter = 10 }
    }
    Set-Para $d "Source Code" { param($s) $s.Font.Name = "Consolas"; $s.Font.Size = 9.5; $s.ParagraphFormat.Alignment = 0
        $s.ParagraphFormat.Shading.BackgroundPatternColor = (Rgb 242 242 242); $s.ParagraphFormat.SpaceAfter = 0 }
    Set-Para $d "Block Text" { param($s) $s.ParagraphFormat.Alignment = 3; $s.Font.Italic = 0; $s.Font.Color = $grey }

    # cover
    Set-Para $d "Cover University" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 14; $s.Font.Bold = -1; $s.Font.Color = $navy
        $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceBefore = 0; $s.ParagraphFormat.SpaceAfter = 4 }
    Set-Para $d "Cover Courses" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 10.5; $s.Font.Color = $grey
        $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceAfter = 30 }
    Set-Para $d "Cover Title" { param($s) $s.Font.Name = "Calibri Light"; $s.Font.Size = 38; $s.Font.Bold = -1; $s.Font.Color = $navy
        $s.Font.Spacing = 2; $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceAfter = 2 }
    Set-Para $d "Cover Subtitle" { param($s) $s.Font.Name = "Calibri Light"; $s.Font.Size = 17; $s.Font.Color = $teal
        $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceAfter = 8 }
    Set-Para $d "Cover Kind" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 11; $s.Font.Bold = -1; $s.Font.Color = $grey
        $s.Font.Spacing = 3; $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceAfter = 10 }
    Set-Para $d "Cover Image" { param($s) $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceAfter = 12 }
    Set-Para $d "Cover Link" { param($s) $s.Font.Name = "Calibri"; $s.Font.Size = 10; $s.Font.Color = $grey
        $s.ParagraphFormat.Alignment = 1; $s.ParagraphFormat.SpaceBefore = 14 }
    Set-Para $d "Contents Title" { param($s) $s.Font.Name = "Calibri Light"; $s.Font.Size = 20; $s.Font.Color = $navy
        $s.ParagraphFormat.SpaceAfter = 12 }

    # tables: a ruled grid with a shaded header row; the cover's team table plain and centred
    $k = 0
    foreach ($t in $d.Tables) {
        $k++
        $t.Rows.AllowBreakAcrossPages = 0
        $t.Range.Font.Size = 9.5
        $t.Range.ParagraphFormat.Alignment = 0
        $t.Range.ParagraphFormat.SpaceAfter = 1
        $t.TopPadding = 2; $t.BottomPadding = 2; $t.LeftPadding = 5; $t.RightPadding = 5
        if ($k -eq 1) {
            $t.Borders.Enable = 0
            $t.AllowAutoFit = 0
            $t.Columns.Item(1).Width = 9.5 * $cm
            $t.Columns.Item(2).Width = 3.0 * $cm
            $t.Rows.Alignment = 1
            $t.Columns.Item(2).Select(); $word.Selection.ParagraphFormat.Alignment = 1
            $t.Range.Font.Size = 11
            $t.Rows.Item(1).Range.Font.Bold = -1
            $t.Rows.Item(1).Range.Font.Color = $navy
            $hb = $t.Rows.Item(1).Borders.Item(-3); $hb.LineStyle = 1; $hb.Color = $navy
            continue
        }
        $t.Borders.Enable = -1
        $t.Borders.InsideColor = $rule; $t.Borders.OutsideColor = $rule
        $t.PreferredWidthType = 2; $t.PreferredWidth = 100
        $t.AllowAutoFit = -1
        $t.AutoFitBehavior(1)   # fit the contents...
        $t.AutoFitBehavior(2)   # ...then the page width
        $h = $t.Rows.Item(1)
        $h.HeadingFormat = -1
        $h.Shading.BackgroundPatternColor = $navy
        $h.Range.Font.Color = Rgb 255 255 255
        $h.Range.Font.Bold = -1
        for ($r = 2; $r -le $t.Rows.Count; $r += 2) {
            try { $t.Rows.Item($r).Shading.BackgroundPatternColor = (Rgb 242 246 252) } catch {}
        }
    }

    # figures: never wider than the text, never taller than 9 cm; the cover picture 8 cm
    $i = 0
    foreach ($s in $d.InlineShapes) {
        $i++
        $maxH = if ($i -eq 1) { 8.0 * $cm } else { 9.0 * $cm }
        $maxW = if ($i -eq 1) { $textWidth } else { 0.92 * $textWidth }
        $w0 = $s.Width; $h0 = $s.Height
        if ($w0 -le 0 -or $h0 -le 0) { continue }
        $f = [Math]::Min(1.0, [Math]::Min($maxW / $w0, $maxH / $h0))
        if ($i -eq 1) { $f = $maxH / $h0 }
        $s.Width = $w0 * $f
        $s.Height = $h0 * $f
        $s.Range.ParagraphFormat.Alignment = 1
        $s.Range.ParagraphFormat.KeepWithNext = -1
    }

    # a lead-in line ("Friction:", "How it behaves:") stays on the page of what it introduces
    foreach ($p in $d.Paragraphs) {
        $txt = $p.Range.Text.TrimEnd()
        if ($txt.EndsWith(":") -and $p.Range.Information(12) -eq $false) { $p.KeepWithNext = -1 }
    }

    foreach ($toc in $d.TablesOfContents) { $toc.Update() }
    $d.SaveAs2($out, 16)
    if (Test-Path $pdf) { Remove-Item $pdf -Force }
    $d.ExportAsFixedFormat($pdf, 17)
}
finally {
    # always close without saving and quit, so a failure never leaves a hidden Word waiting on a prompt
    if ($d) { try { $d.Close(0) } catch {} }
    $word.Quit()
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($word)
}
