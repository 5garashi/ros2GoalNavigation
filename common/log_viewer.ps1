# ファイル名 / File: common/log_viewer.ps1
# 概要 / Description: ロボットのルールのログを、走っている間にその場で表示する窓 (Windows PowerShell)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# scripts/goal_demo.sh と missions/*/run.sh・verify.sh が、走らせる前に common/log_viewer.sh で開く。
# 手で開くとき (PowerShell):
#   powershell -NoProfile -ExecutionPolicy Bypass -File C:\5garashi.com.programs\ros2GoalNavigation\common\log_viewer.ps1 -Path <ログのファイル>
#   -NoStatus  2 秒ごとの [状態] の行を出さない
#   -AutoClose 終わったら 15 秒後に窓を閉じる (試験用)
# ログのファイルは UTF-8。種類ごとに色を変えるが、行の頭の [種類] でも分かる。
param(
    [Parameter(Mandatory = $true)][string]$Path,
    [switch]$NoStatus,
    [switch]$AutoClose
)
[Console]::OutputEncoding = [Text.Encoding]::UTF8
$Host.UI.RawUI.WindowTitle = 'ロボットのログ - ' + (Split-Path $Path -Leaf)
Write-Host ('ロボットのログ: ' + $Path) -ForegroundColor White
Write-Host '走っている間、ここに出来事が流れます。この窓を閉じても、ロボットは止まりません。' -ForegroundColor Gray
Write-Host ''
while (-not (Test-Path -LiteralPath $Path)) { Start-Sleep -Milliseconds 300 }

$colors = [ordered]@{
    '\[発見\]'   = 'Green'
    '\[見直し\]' = 'Yellow'
    '\[取り消し\]' = 'Yellow'
    '\[タッチ\]' = 'Cyan'
    '\[審判\]'   = 'Magenta'
    '\[欠落\]'   = 'Yellow'
    '\[注意\]'   = 'Red'
    '\[完了\]'   = 'Green'
    '\[停止\]'   = 'Red'
    '\[結果\]'   = 'White'
    '\[状態\]'   = 'DarkGray'
    '\[到着\]'   = 'Green'
    '\[計画\]'   = 'Cyan'
    '\[道なし\]' = 'Yellow'
    '\[後退\]'   = 'Yellow'
    '\[地図\]'   = 'Yellow'
    '\[回避\]'   = 'Cyan'
    '\[行き詰まり\]' = 'Yellow'
    '\[境目\]'   = 'Cyan'
    '\[あきらめ\]' = 'Yellow'
    '\[見回し\]' = 'Yellow'
    '\[候補\]'   = 'Gray'
    '\[時間切れ\]' = 'Red'
    '\[終了\]'   = 'White'
}
$script:seenResult = $false
do {
    Get-Content -LiteralPath $Path -Wait -Encoding UTF8 | ForEach-Object {
        $line = $_
        if ($NoStatus -and $line -match '\[状態\]') { return }
        $c = 'Gray'
        foreach ($k in $colors.Keys) {
            if ($line -match $k) { $c = $colors[$k]; break }
        }
        Write-Host $line -ForegroundColor $c
        if ($line -match '結果（審判）') { $script:seenResult = $true }
        if ($script:seenResult -and $line -match '\[記録\] このログ') { break }
        if ($line -match '\[終了\]') { break }
    }
} while ($false)

Write-Host ''
if ($AutoClose) {
    Write-Host '終わりました。15 秒後にこの窓を閉じます。' -ForegroundColor White
    Start-Sleep -Seconds 15
} else {
    Write-Host '終わりました。Enter を押すと、この窓を閉じます。' -ForegroundColor White
    [void](Read-Host)
}
