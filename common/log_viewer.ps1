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
    [switch]$AutoClose,
    # 表示の言語 / display language: en (default) or ja
    [ValidateSet('en', 'ja')][string]$Lang = 'en'
)
$en = $Lang -eq 'en'
function T([string]$ja, [string]$enText) { if ($en) { $enText } else { $ja } }
[Console]::OutputEncoding = [Text.Encoding]::UTF8
$Host.UI.RawUI.WindowTitle = (T 'ロボットのログ - ' 'Robot log - ') + (Split-Path $Path -Leaf)
Write-Host ((T 'ロボットのログ: ' 'Robot log: ') + $Path) -ForegroundColor White
Write-Host (T '走っている間、ここに出来事が流れます。この窓を閉じても、ロボットは止まりません。' 'Events appear here while the robot runs. Closing this window does not stop the robot.') -ForegroundColor Gray
Write-Host ''
while (-not (Test-Path -LiteralPath $Path)) { Start-Sleep -Milliseconds 300 }

$colors = [ordered]@{
    '\[(発見|found)\]'   = 'Green'
    '\[(繰り上げ|promote)\]' = 'Green'
    '\[(見直し|recheck)\]' = 'Yellow'
    '\[(取り消し|cancel)\]' = 'Yellow'
    '\[(タッチ|touch)\]' = 'Cyan'
    '\[(審判|referee)\]'   = 'Magenta'
    '\[(欠落|missing)\]'   = 'Yellow'
    '\[(注意|warning)\]'   = 'Red'
    '\[(完了|done)\]'   = 'Green'
    '\[(停止|stop)\]'   = 'Red'
    '\[(結果|result)\]'   = 'White'
    '\[(状態|status)\]'   = 'DarkGray'
    '\[(到着|arrived)\]'   = 'Green'
    '\[(計画|plan)\]'   = 'Cyan'
    '\[(道なし|no-path)\]' = 'Yellow'
    '\[(後退|back-off)\]'   = 'Yellow'
    '\[(地図|map)\]'   = 'Yellow'
    '\[(回避|avoid)\]'   = 'Cyan'
    '\[(行き詰まり|stuck)\]' = 'Yellow'
    '\[(境目|frontier)\]'   = 'Cyan'
    '\[(あきらめ|give-up)\]' = 'Yellow'
    '\[(見回し|look-around)\]' = 'Yellow'
    '\[(候補|candidate)\]'   = 'Gray'
    '\[(時間切れ|timeout)\]' = 'Red'
    '\[(終了|end)\]'   = 'White'
}
$script:seenResult = $false
do {
    Get-Content -LiteralPath $Path -Wait -Encoding UTF8 | ForEach-Object {
        $line = $_
        if ($NoStatus -and $line -match '\[(状態|status)\]') { return }
        $c = 'Gray'
        foreach ($k in $colors.Keys) {
            if ($line -match $k) { $c = $colors[$k]; break }
        }
        Write-Host $line -ForegroundColor $c
        if ($line -match '(結果（審判）|Result \(referee\))') { $script:seenResult = $true }
        if ($script:seenResult -and $line -match '\[(記録\] このログ|record\] This log)') { break }
        if ($line -match '\[(終了|end)\]') { break }
    }
} while ($false)

Write-Host ''
if ($AutoClose) {
    Write-Host (T '終わりました。15 秒後にこの窓を閉じます。' 'Finished. This window closes in 15 seconds.') -ForegroundColor White
    Start-Sleep -Seconds 15
} else {
    Write-Host (T '終わりました。Enter を押すと、この窓を閉じます。' 'Finished. Press Enter to close this window.') -ForegroundColor White
    [void](Read-Host)
}
