#!/usr/bin/env bash
# 下载机器人采集数据。参数依次为本地 data 目录、机器人 SSH 主机和下载范围。
# 下载范围支持 all、遥操试次编号或历史 experiments 下的任务/会话相对路径。
# 第四个参数可用 --dry-run 预览传输内容。
set -eu

destination="$1"
robot_host="$2"
trial="${3:-all}"
mode="${4:-}"
remote="/home/agi/aimdk-fsc/data"
session_id='[0-9]{8}_[0-9]{6}(_[0-9]+)?'

case "$mode" in
    ''|--dry-run) ;;
    *) echo '第四个参数仅支持 --dry-run。' >&2; exit 2 ;;
esac

if [[ "$trial" != all ]]; then
    if [[ "$trial" =~ ^${session_id}$ ]]; then
        relative="teleop/$trial"
    elif [[ "$trial" =~ ^[a-zA-Z0-9_-]+/${session_id}$ ]]; then
        relative="experiments/$trial"
    else
        echo '请填 all、YYYYMMDD_HHMMSS[_序号] 或历史任务/YYYYMMDD_HHMMSS[_序号]。' >&2
        exit 2
    fi
    remote="$remote/$relative"
    destination="$destination/$relative"
fi

status=0
ssh -n -- "$robot_host" "if [ -d '$remote' ]; then exit 0; elif [ ! -e '$remote' ]; then exit 3; else exit 1; fi" || status=$?
if [[ "$status" -eq 3 ]]; then
    if [[ "$trial" == all ]]; then
        echo '无数据可下载，机器人 data 目录不存在。'
        exit 0
    fi
    echo "机器人会话目录不存在：$trial" >&2
    exit 3
elif [[ "$status" -ne 0 ]]; then
    echo "无法检查机器人数据目录：$robot_host:$remote" >&2
    exit "$status"
fi

if [[ "$trial" != all ]]; then
    ssh -- "$robot_host" "python3 - '$remote'" <<'PY'
import json
from pathlib import Path
import sys

try:
    directory = Path(sys.argv[1])
    path = directory / 'manifest.json'
    legacy_path = directory / 'experiment.json'
    if not path.exists() and legacy_path.exists():
        path = legacy_path
    with path.open(encoding='utf-8') as stream:
        manifest = json.load(stream)
    if manifest['capture']['state'] != 'finished':
        raise ValueError('会话的采集收尾尚未确认')
except (OSError, ValueError, KeyError, TypeError) as error:
    raise SystemExit(f'无法下载会话：{error}')
PY
fi

rsync_options=(-az --checksum --itemize-changes --human-readable)
printf '%s:%s/ → %s/\n' "$robot_host" "$remote" "$destination"
if [[ "$mode" == --dry-run ]]; then
    rsync_options+=(--dry-run)
else
    mkdir -p -- "$destination"
    rsync_options+=(--info=progress2)
fi
exec rsync "${rsync_options[@]}" -- \
    "$robot_host:$remote/" "$destination/"
