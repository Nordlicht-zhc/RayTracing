param([string]$Directory = $PSScriptRoot)
$ErrorActionPreference = "Stop"
$rows = @(Import-Csv (Join-Path $Directory "results.csv")) + @(Import-Csv (Join-Path $Directory "results_focused.csv"))
$rows = @($rows | Where-Object { $_.objects -eq '10000' })
$groups = @(
    @{w='camera'; s='Uniform'; label='Uniform'},
    @{w='camera'; s='Clustered'; label='Clustered'},
    @{w='camera'; s='Grid'; label='Grid'},
    @{w='camera'; s='Overlapping'; label='Overlap (wide)'},
    @{w='focused'; s='Overlapping'; label='Overlap (focused)'}
)
function X([double]$v) { 198 + ([Math]::Log10($v) - [Math]::Log10(0.5)) / ([Math]::Log10(1000) - [Math]::Log10(0.5)) * 630 }
$c = [System.Collections.Generic.List[string]]::new()
$c.Add('<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="560" viewBox="0 0 1000 560">')
$c.Add('<rect width="1000" height="560" fill="white"/><g font-family="Arial, sans-serif" fill="#172638">')
$c.Add('<text x="35" y="42" font-size="25" font-weight="bold">Acceleration depends on scene structure and ray distribution</text>')
$c.Add('<text x="35" y="69" font-size="14" fill="#526474">10,000 objects, 4,096 identical rays, median of 5 runs; logarithmic speedup relative to brute force</text>')
$c.Add('<rect x="35" y="90" width="16" height="12" fill="#2563eb"/><text x="58" y="101" font-size="13">BVH</text><rect x="125" y="90" width="16" height="12" fill="#0f8c70"/><text x="148" y="101" font-size="13">KD-Tree</text>')
foreach($v in @(0.5,1,10,100,1000)) {
    $x=X $v; $dash=if($v -eq 1){'stroke-dasharray="5 4" stroke="#64748b"'}else{'stroke="#e2e8f0"'}
    $c.Add("<line x1='$x' y1='125' x2='$x' y2='484' $dash/><text x='$x' y='506' font-size='13' text-anchor='middle'>${v}x</text>")
}
for($i=0; $i -lt $groups.Count; $i++){
    $g=$groups[$i]; $y=139+70*$i
    $c.Add("<text x='35' y='$($y+21)' font-size='14' font-weight='bold'>$($g.label)</text>")
    foreach($algorithm in @('BVH','KDTree')){
        $row=$rows|Where-Object {$_.workload -eq $g.w -and $_.scene -eq $g.s -and $_.algorithm -eq $algorithm}|Select-Object -First 1
        if(!$row){throw "Missing row"}
        $value=[double]$row.speedup; $start=X 1; $end=X $value; $barX=[Math]::Min($start,$end); $width=[Math]::Abs($end-$start)
        $dy=if($algorithm -eq 'BVH'){0}else{25}; $fill=if($algorithm -eq 'BVH'){'#2563eb'}else{'#0f8c70'}
        $label='{0:0.00}x' -f $value; $ty=$y+$dy+14
        $lx=if($value -lt 1){$end-6}else{$end+6}; $anchor=if($value -lt 1){'end'}else{'start'}
        $c.Add("<rect x='$barX' y='$($y+$dy)' width='$width' height='17' rx='3' fill='$fill'/><text x='$lx' y='$ty' font-size='13' text-anchor='$anchor'>$label</text>")
    }
}
$c.Add('<text x="198" y="532" font-size="12" fill="#526474">1x = no acceleration. Wide overlap: 5 hits / 4,096 rays; focused overlap: 4,096 hits.</text></g></svg>')
$c | Set-Content (Join-Path $Directory "speedup.svg") -Encoding utf8
