#!/usr/bin/env python3
# ファイル名 / File: worlds/pentagon/make_world.py
# 概要 / Description: このフォルダーの world.yaml から world.sdf を作る (作り方は common/make_polygon_world.py)
# 作成者 / Author: 5garashi.com設計事務所 / 5garashi.com Design Office
# 作成日 / Created: 2026-12-14
# ライセンス / License: MIT
# SPDX-License-Identifier: MIT
#
# 使い方 / Usage (Ubuntu 内 / in Ubuntu):  python3 worlds/pentagon/make_world.py
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'common'))
import make_polygon_world  # noqa: E402

make_polygon_world.main(os.path.basename(HERE))
