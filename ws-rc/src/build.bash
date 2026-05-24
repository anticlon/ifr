#!/bin/bash
GAME_YEAR=24 # 比赛年份, 每次改动这个值
python3 $(dirname $0)/../../tools/builder.py $0 --pSelectRe "^rc($GAME_YEAR|)_" "$@"