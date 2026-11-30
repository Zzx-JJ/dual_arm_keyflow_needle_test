#!/usr/bin/env python3
"""Audio checks only. This utility never imports robot devices or sends motion."""
import argparse
import ctypes.util
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import time

from speech_io import (VoiceStart, Speaker, FixedDialogueStart, DEFAULT_MODEL,
                       START_PHRASE, FIXED_QUESTION, microphone_device, apply_command_grammar)
from windows_tts import WindowsSpeech, choose_backend


def doctor():
    results = {}
    for package in ('vosk', 'sounddevice', 'pyttsx3', 'libarchive-c'):
        try:
            results[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            results[package] = 'MISSING'
    results['model'] = str(DEFAULT_MODEL)
    results['model_present'] = (DEFAULT_MODEL / 'am/final.mdl').is_file()
    results['native_libraries'] = {name: ctypes.util.find_library(name)
                                  for name in ('portaudio', 'espeak-ng', 'espeak')}
    results['aplay'] = shutil.which('aplay')
    results['paplay'] = shutil.which('paplay')
    results['tts_backend'] = choose_backend()
    results['wslg'] = {'distro': os.environ.get('WSL_DISTRO_NAME'),
                      'pulse_server': os.environ.get('PULSE_SERVER'),
                      'pulse_socket_present': Path('/mnt/wslg/PulseServer').is_socket(),
                      'alsa_config': os.environ.get('ALSA_CONFIG_PATH')}
    if shutil.which('pactl'):
        try:
            for kind in ('sources', 'sinks'):
                results['pulse_' + kind] = subprocess.run(
                    ['pactl', 'list', 'short', kind], check=True, capture_output=True,
                    text=True, timeout=3).stdout.strip()
        except Exception as exc:
            results['pulse_error'] = str(exc)
    try:
        import sounddevice as sd
        results['audio_devices'] = [dict(d) for d in sd.query_devices()]
        results['default_device'] = list(sd.default.device)
    except Exception as exc:
        results['audio_error'] = str(exc)
    print(json.dumps(results, ensure_ascii=False, indent=2))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('doctor', 'devices', 'listen', 'speak', 'voices', 'dialogue'))
    parser.add_argument('--voice-model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--mic-device', type=microphone_device)
    parser.add_argument('--timeout', type=float, default=60)
    parser.add_argument('--tts-voice', help='语音名称；WSL 默认 Windows 中文女声')
    parser.add_argument('--tts-backend', choices=('auto', 'windows', 'espeak'), default='auto')
    parser.add_argument('--text', default='右手到鹤顶穴，请开始扎针。')
    parser.add_argument('--phrase', choices=(START_PHRASE, FIXED_QUESTION), default=START_PHRASE)
    parser.add_argument('--command-grammar', action='store_true',
                        help='仅 listen/dialogue 音频测试：定向词表，非通用听写，需测试误触发')
    args = parser.parse_args(argv)
    if args.command_grammar and args.command not in ('listen', 'dialogue'):
        parser.error('--command-grammar 仅用于 listen/dialogue 音频测试')
    if args.command == 'doctor':
        doctor()
    elif args.command == 'devices':
        import sounddevice as sd
        print(sd.query_devices())
    elif args.command == 'voices':
        if choose_backend(args.tts_backend, args.tts_voice) == 'windows':
            speech = WindowsSpeech(args.tts_voice)
            try:
                print(json.dumps(speech.voices, ensure_ascii=False, indent=2))
            finally:
                speech.close()
        else:
            import pyttsx3
            engine = pyttsx3.init()
            for voice in engine.getProperty('voices'):
                print(voice.id, voice.name, voice.languages)
            engine.stop()
    elif args.command == 'speak':
        speaker = Speaker(args.tts_voice, backend=args.tts_backend)
        try:
            speaker.say_and_wait(args.text, lambda **kwargs: time.sleep(.02))
        finally:
            speaker.close()
    elif args.command == 'dialogue':
        listener = VoiceStart(args.voice_model, args.mic_device, args.timeout, FIXED_QUESTION)
        if args.command_grammar:
            apply_command_grammar(listener, FIXED_QUESTION)
        speaker = Speaker(args.tts_voice, backend=args.tts_backend)
        try:
            FixedDialogueStart(listener, speaker).wait(
                lambda **kwargs: time.sleep(.02),
                lambda name, **data: print(name, data, flush=True))
            print('固定问答播放完成。本工具不连接机器人，不会启动实机。')
        finally:
            speaker.close()
    else:
        gate = VoiceStart(args.voice_model, args.mic_device, args.timeout, args.phrase)
        if args.command_grammar:
            apply_command_grammar(gate, args.phrase)
        gate.wait(lambda **kwargs: time.sleep(.02),
                  lambda name, **data: print(name, data, flush=True))
        print('已识别启动词；本工具不连接机器人，不会启动实机。')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        print(f'音频检查失败：{exc}')
        raise SystemExit(1)
