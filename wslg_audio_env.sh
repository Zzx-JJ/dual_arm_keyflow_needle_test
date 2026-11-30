#!/usr/bin/env bash
# Source this file in the WSL shell that will run the voice tools/controller.
# Changes only this shell's environment; does not restart WSL or touch USB.
if [[ ! -S /mnt/wslg/PulseServer ]]; then
    printf '%s\n' '未找到 /mnt/wslg/PulseServer；先检查 WSLg 音频是否启用。' >&2
    return 1 2>/dev/null || exit 1
fi
task_audio_dir="$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")"
export PULSE_SERVER="${PULSE_SERVER:-unix:/mnt/wslg/PulseServer}"
export ALSA_CONFIG_PATH="$task_audio_dir/wslg_asound.conf"
unset task_audio_dir
printf '%s\n' '当前终端已设置 WSLg 音频路由；Windows 默认输入负责收音，默认输出负责播报。'
