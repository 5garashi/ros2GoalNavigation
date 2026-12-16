# ファイル名 / File: common/log_viewer.sh
# 概要 / Description: ログを見る窓 (common/log_viewer.ps1) を Windows 側に開く関数。bash で source して使う
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage:
#   source "$ROOT/common/log_viewer.sh"
#   open_viewer <ログのファイル> [1]      # 1 なら、終わって 15 秒後に窓を閉じる (試験用)
# VIEWER=0 のときは何もしない (--no-viewer)。ファイルは空にしてから開く。

LOG_VIEWER_PS1="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/log_viewer.ps1"

open_viewer() {
  [ "${VIEWER:-1}" = 1 ] || return 0
  command -v cmd.exe >/dev/null 2>&1 || { if [ "${GOALNAV_LANG:-en}" = ja ]; then echo "  (ログの窓は開けません: Windows の cmd.exe が見つかりません)"; else echo "  (Cannot open the log window: Windows cmd.exe was not found)"; fi; return 0; }
  local f="$1" opt=""
  [ "${2:-0}" = 1 ] && opt="-AutoClose"
  mkdir -p "$(dirname "$f")"
  : > "$f"
  # cmd.exe の start は、開いた窓が閉じるまで戻らないことがあるので、待たずに裏で動かす
  (cd /mnt/c && setsid cmd.exe /c start "" powershell.exe -NoProfile -ExecutionPolicy Bypass \
     -File "$(wslpath -w "$LOG_VIEWER_PS1")" -Path "$(wslpath -w "$f")" -Lang "${GOALNAV_LANG:-en}" $opt </dev/null >/dev/null 2>&1 &)
}
