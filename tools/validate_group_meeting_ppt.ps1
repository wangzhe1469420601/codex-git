$ppt=New-Object -ComObject PowerPoint.Application
$ppt.Visible=$true
$path='D:\codex\机械臂2\docs\ppt\机械臂组会汇报_补偿与搬运_第一版.pptx'
$p=$ppt.Presentations.Open($path,$false,$true,$false)
$n=$p.Slides.Count
$imgDir='D:\codex\机械臂2\docs\ppt\rendered'
New-Item -ItemType Directory -Force -Path $imgDir | Out-Null
for($i=1;$i -le $n;$i++){ $p.Slides.Item($i).Export((Join-Path $imgDir ("slide-{0:D2}.png" -f $i)),'PNG',1600,900) }
$p.Close();$ppt.Quit();[gc]::Collect();[gc]::WaitForPendingFinalizers()
Get-Item $path | Select-Object FullName,Length
Write-Output "slides=$n"
