#!/usr/bin/env bash
# 下载机器人采集数据。用法：本地 data 目录 SSH 主机 [试次编号或 all] [--folder 相对路径] [--dry-run]。
# 省略 --folder 时仍支持按遥操编号或历史任务/试次编号下载。
set -eu

destination="$1"
robot_host="$2"
trial="${3:-all}"
shift "$(( $# >= 3 ? 3 : 2 ))"
folder=""
remote="/home/agi/aimdk-fsc/data"
session_id='[0-9]{8}_[0-9]{6}(_[0-9]+)?'

if [[ "${1:-}" == --folder ]]; then
    folder="${2:-}"
    if [[ ! "$folder" =~ ^[a-zA-Z0-9_-]+(/[a-zA-Z0-9_-]+)*$ ]]; then
        echo '请输入 data 下的相对文件夹路径，每级名称可用英文字母、数字、下划线和连字符。' >&2
        exit 2
    fi
    shift 2
fi

mode="${1:-}"
if [[ "$#" -gt 1 || ( -n "$mode" && "$mode" != --dry-run ) ]]; then
    echo '请在试次编号或 all 后填写 [--folder 相对路径] [--dry-run]。' >&2
    exit 2
fi

if [[ -z "$folder" && "$trial" != all ]]; then
    if [[ "$trial" =~ ^[a-zA-Z0-9_-]+/${session_id}$ ]]; then
        folder="experiments/${trial%/*}"
        trial="${trial##*/}"
    else
        folder="teleop"
    fi
fi

relative="$folder"
if [[ "$trial" != all ]]; then
    if [[ ! "$trial" =~ ^${session_id}$ ]]; then
        echo '请输入试次编号 YYYYMMDD_HHMMSS[_序号] 或 all。' >&2
        exit 2
    fi
    relative="$folder/$trial"
fi
if [[ -n "$relative" ]]; then
    remote="$remote/$relative"
    destination="$destination/$relative"
fi

ssh_options=()
rsync_options=(-az --checksum --itemize-changes --human-readable)
# 文件管理入口通过控制套接字复用已认证的 SSH 连接。
if [[ -n "${AIMDK_SSH_CONTROL_PATH:-}" ]]; then
    ssh_options=(-S "$AIMDK_SSH_CONTROL_PATH" -o ControlMaster=no -o BatchMode=yes)
    rsync_options+=(-e "ssh -S '$AIMDK_SSH_CONTROL_PATH' -o ControlMaster=no -o BatchMode=yes")
fi

status=0
ssh "${ssh_options[@]}" -n -- "$robot_host" "if [ -d '$remote' ]; then exit 0; elif [ ! -e '$remote' ]; then exit 3; else exit 1; fi" || status=$?
if [[ "$status" -eq 3 ]]; then
    if [[ -z "$relative" ]]; then
        echo '无数据可下载，机器人 data 目录不存在。'
        exit 0
    fi
    echo "机器人数据目录不存在：$remote" >&2
    exit 3
elif [[ "$status" -ne 0 ]]; then
    echo "无法检查机器人数据目录：$robot_host:$remote" >&2
    exit "$status"
fi

completion_notice=""
if [[ "$trial" != all ]]; then
    completion_notice=$(ssh "${ssh_options[@]}" -- "$robot_host" "python3 - '$remote'" <<'PY'
import json
from pathlib import Path
import sys

try:
    directory = Path(sys.argv[1])
    path = directory / 'manifest.json'
    legacy_path = directory / 'experiment.json'
    if not path.exists() and legacy_path.exists():
        path = legacy_path
    if path.exists():
        with path.open(encoding='utf-8') as stream:
            finished = json.load(stream)['capture']['state'] == 'finished'
    else:
        try:
            stream = (directory / 'session.json').open(encoding='utf-8')
        except FileNotFoundError:
            print('下载完成。远端试次缺少 session.json，已跳过采集收尾检查。')
            sys.exit(0)
        with stream:
            finished = json.load(stream)['closed'] is True
    if not finished:
        raise ValueError('会话的采集收尾尚未确认')
except (OSError, ValueError, KeyError, TypeError) as error:
    raise SystemExit(f'无法下载会话：{error}')
PY
    )
fi

printf '%s:%s/ → %s/\n' "$robot_host" "$remote" "$destination"
if [[ "$mode" == --dry-run ]]; then
    rsync_options+=(--dry-run)
else
    mkdir -p -- "$destination"
    rsync_options+=(--info=progress2)
fi
rsync "${rsync_options[@]}" -- \
    "$robot_host:$remote/" "$destination/"
if [[ "$mode" != --dry-run && -n "$completion_notice" ]]; then
    printf '\n%s\n' "$completion_notice"
fi
