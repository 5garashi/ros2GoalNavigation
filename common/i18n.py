# ファイル名 / File: common/i18n.py
# 概要 / Description: 表示の言語（英語・日本語）を選び、文を切り替える / Chooses the display language (English or Japanese) and switches messages
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-16
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
"""Display language for the navigators, missions and tools.

The language is chosen once, when this module is first imported:
  1. --lang en|ja on the command line (removed from sys.argv here, so the
     rule's own argument parser never sees it),
  2. else the environment variable GOALNAV_LANG,
  3. else English.

Use tr('日本語の文', 'English text') at each message. Log tags are written in
Japanese in the code and translated by tag() (runlog.py calls it).
"""
import os
import sys

LANGS = ('en', 'ja')
DEFAULT = 'en'


def _select():
    lang = (os.environ.get('GOALNAV_LANG') or DEFAULT).lower()
    argv = sys.argv
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == '--lang' and i + 1 < len(argv):
            lang = argv[i + 1].lower()
            del argv[i:i + 2]
            continue
        if a.startswith('--lang='):
            lang = a.split('=', 1)[1].lower()
            del argv[i]
            continue
        i += 1
    if lang not in LANGS:
        sys.stderr.write(f'Unknown language "{lang}". Choose from: {", ".join(LANGS)}\n')
        sys.exit(2)
    os.environ['GOALNAV_LANG'] = lang
    return lang


LANG = _select()
EN = LANG == 'en'


def tr(ja, en):
    """Return the message in the chosen language."""
    return en if EN else ja


# ログの印 / log tags (Japanese in the code -> English)
TAGS = {
    '発見': 'found', '確認': 'check', '見直し': 'recheck', '取り消し': 'cancel',
    'タッチ': 'touch', '審判': 'referee', '欠落': 'missing', '到達不能': 'unreachable',
    '注意': 'warning', '完了': 'done', '停止': 'stop', '結果': 'result',
    '状態': 'status', '到着': 'arrived', '計画': 'plan', '道なし': 'no-path',
    '後退': 'back-off', '地図': 'map', '回避': 'avoid', '行き詰まり': 'stuck',
    '境目': 'frontier', 'あきらめ': 'give-up', '見回し': 'look-around',
    '候補': 'candidate', '時間切れ': 'timeout', '終了': 'end', '配置': 'setup',
    '記録': 'record', '探索': 'explore', '歩き回り': 'wander',
    '開始': 'start', '中断': 'abort', '棒': 'pole', '目標': 'goal', '繰り上げ': 'promote',
    'ふさがり': 'blocked',
    '確度表': 'CONFIDENCE',
    'まとめ': 'SUMMARY', 'エラー': 'ERROR',
}


def tag(t):
    """Translate a log tag; unknown tags are kept as they are."""
    return TAGS.get(t, t) if EN else t
