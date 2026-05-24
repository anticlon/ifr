#!/bin/bash
# 合并启动时间设置和持续写入功能

TIME_FILE="$1"
TMP_FILE="${TIME_FILE}.tmp"
WRITE_INTERVAL=${WRITE_INTERVAL:-1}

echo "[INFO] Starting timekeeper daemon"
echo "[INFO] Time file: $TIME_FILE"
echo "[INFO] Temp file: $TMP_FILE"
echo "[INFO] Write interval: $WRITE_INTERVAL seconds"

# 第一部分：启动时设置时间
if [[ -f "$TIME_FILE" ]]; then
    last_time=$(cat "$TIME_FILE" 2>/dev/null)
    if [[ "$last_time" =~ ^[0-9]+$ ]]; then
        new_time=$((last_time + $WRITE_INTERVAL))
        echo "[INFO] Setting system time to $(date -d @$new_time)"
        date -s "@$new_time" >/dev/null 2>&1 || echo "[ERROR] Time set failed"
    else
        echo "[WARN] Invalid timestamp in $TIME_FILE"
    fi
fi

# 第二部分：后台持续写入时间（频率可调）
echo "[INFO] Now time is $(date) ($(date +%s))"
echo "[INFO] Starting time writing loop"
while true; do
    current_time=$(date +%s)
    # 原子化写入（避免数据损坏）
    echo "$current_time" >"$TMP_FILE"
    mv -f "$TMP_FILE" "$TIME_FILE"
    sleep $WRITE_INTERVAL
done
