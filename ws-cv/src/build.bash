#!/bin/bash
python3 $(dirname $0)/../../tools/builder.py $0 --pskip tester,time_watcher,ifr_web_api,example,haikang_camera "$@"