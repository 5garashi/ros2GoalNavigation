# ファイル名 / File: common/runlog.py
# 概要 / Description: ロボットのルールの出来事を、時刻とともにログのファイルと画面に書く部品
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-15
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Event log for the navigators: one line per event, to a UTF-8 file and the terminal.

Line format (common/log_viewer.ps1 colours by the [kind]):
    HH:MM:SS  経過  12.3 秒  [kind] text
The last line of a run is "[終了] ...": the log window stops reading there.
"""
import os
import threading
import time


class RunLog:
    def __init__(self, path=None):
        """path: the log file (its folder is created), or None to write to the terminal only."""
        self.path = path
        self.f = None
        if path:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            self.f = open(path, 'w', encoding='utf-8')
        self.lock = threading.Lock()
        self.clock = lambda: None          # 経過秒 (シミュレーション時間) を返す関数。始まる前は None

    def __call__(self, tag, text, echo=True):
        el = self.clock()
        head = time.strftime('%H:%M:%S') + ('  経過 {:6.1f} 秒'.format(el) if el is not None else '  経過     -    ')
        line = f'{head}  [{tag}] {text}'
        if self.f:
            with self.lock:
                self.f.write(line + '\n')
                self.f.flush()
        if echo:
            print('  ' + line, flush=True)

    def close(self):
        if self.f:
            self.f.close()
            self.f = None
