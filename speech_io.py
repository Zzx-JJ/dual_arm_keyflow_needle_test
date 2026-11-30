"""Optional laptop audio. No robot/socket/serial imports and no LLM inference."""
from contextlib import contextmanager
import json
import math
import multiprocessing
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unicodedata
import wave

from runtime import ROOT, Fault
from windows_tts import WindowsSpeech, choose_backend

DEFAULT_MODEL = ROOT / 'models' / 'vosk-model-small-cn-0.22'
START_PHRASE = '确认扎针'
FIXED_QUESTION = '膝骨关节炎'
FIXED_ANSWER = '可通过鹤顶、血海、梁丘等穴位来治疗，识别到鹤顶、血海穴'


def is_start_phrase(text):
    return matches_phrase(text, START_PHRASE)


def matches_phrase(text, expected):
    # Vosk Chinese output commonly inserts spaces between words. Do not use
    # substring matching: "不要确认扎针" and partial transcripts must not start.
    text = unicodedata.normalize('NFKC', text)
    normalized = ''.join(c for c in text if not c.isspace() and
                         not unicodedata.category(c).startswith('P'))
    return normalized == expected


def microphone_device(value):
    return int(value) if value is not None and value.isdecimal() else value


def apply_command_grammar(listener, phrase):
    """Use existing Chinese tokens, negative phrases and an unknown-word exit.

    Restricted decoding changes recognition preferences; it is not a guarantee
    that unrelated speech will be rejected. Enable explicitly after testing.
    """
    tokens = {FIXED_QUESTION: '膝 骨关节炎', START_PHRASE: '确认 扎针'}
    if phrase not in tokens:
        raise Fault('没有为该短语配置词表')
    target = tokens[phrase]
    grammar = [target, f'不是 {target}', f'不要 {target}',
               f'{target} 不要 开始', '不要 开始', '不要 启动',
               '停止', '取消', '[unk]']
    words = {word for sentence in grammar for word in sentence.split()}
    missing = sorted(word for word in words if listener.model.vosk_model_find_word(word) < 0)
    if missing:
        raise Fault(f'模型词表缺少所需词语：{missing}；未启用定向识别')
    listener.recognizer.SetGrammar(json.dumps(grammar, ensure_ascii=False))
    listener.command_grammar = grammar
    print('已启用固定词表识别，包含否定句和未知词出口；仍需检查误识别。', flush=True)
    return grammar


class VoiceStart:
    def __init__(self, model_path=DEFAULT_MODEL, device=None, timeout=300, phrase=START_PHRASE):
        if not math.isfinite(timeout) or timeout <= 0:
            raise Fault('语音等待超时必须为正数')
        self.timeout, self.device = timeout, device
        self.input_warmup_s = .3
        self.phrase = phrase
        self.used = False
        model_path = Path(model_path).resolve()
        if not (model_path / 'am' / 'final.mdl').is_file():
            raise Fault(f'未找到解压后的 Vosk 模型：{model_path}')
        try:
            import sounddevice as sd
            from vosk import Model, KaldiRecognizer
            # Load before connecting controllers, not inside a monitoring cycle.
            self.model = Model(str(model_path))
            self.recognizer = KaldiRecognizer(self.model, 16000)
            self.sd = sd
            sd.check_input_settings(device=device, channels=1, dtype='int16', samplerate=16000)
        except Exception as exc:
            raise Fault(f'麦克风/Vosk 初始化失败：{exc}。先运行 voice_tools.py doctor。') from exc

    def wait(self, pump, event):
        if self.used:
            raise Fault('本轮语音启动入口已经使用，不能再次启动')
        self.used = True
        audio = queue.Queue(maxsize=12)
        errors = queue.Queue(maxsize=1)
        results = queue.Queue(maxsize=12)
        stopped = threading.Event()
        stats = {'captured_chunks': 0, 'decoded_chunks': 0, 'peak_audio_queue': 0,
                 'warmup_chunks_discarded': 0}
        listening = False

        def report_error(message):
            try:
                errors.put_nowait(message)
            except queue.Full:
                pass

        def callback(indata, frames, timing, status):
            if status:
                report_error(str(status))
            if not listening:
                # Device startup may deliver buffered audio in a burst. None of
                # that pre-prompt audio may authorize a new robot sequence.
                stats['warmup_chunks_discarded'] += 1
                return
            try:
                # RawInputStream data must be copied while the callback owns it.
                audio.put_nowait(bytes(indata))
                stats['captured_chunks'] += 1
                stats['peak_audio_queue'] = max(stats['peak_audio_queue'], audio.qsize())
            except queue.Full:
                report_error('音频队列溢出')

        def decode_audio():
            # Vosk consumes audio independently of synchronous SDK state reads.
            # Only the main thread pumps controllers, logs results and decides
            # whether to start. All queues remain bounded; errors never start.
            try:
                while not stopped.is_set():
                    try:
                        data = audio.get(timeout=.05)
                    except queue.Empty:
                        continue
                    final = self.recognizer.AcceptWaveform(data)
                    stats['decoded_chunks'] += 1
                    if final:
                        text = json.loads(self.recognizer.Result()).get('text', '')
                        try:
                            results.put_nowait(text)
                        except queue.Full:
                            report_error('识别结果队列溢出')
                            return
            except BaseException as exc:
                report_error(f'语音解码失败：{exc}')

        phrase = getattr(self, 'phrase', START_PHRASE)
        print('麦克风准备中，请稍候。', flush=True)
        self.recognizer.Reset()
        matched = False
        worker = threading.Thread(target=decode_audio, name='keyflow-vosk', daemon=True)
        worker.start()
        # A new stream/queue is opened only at the initial gate. No audio from
        # earlier conversation or subsequent point-level waits is accepted.
        try:
            with self.sd.RawInputStream(device=self.device, samplerate=16000, channels=1,
                                        dtype='int16', blocksize=1600, callback=callback):
                warmup = getattr(self, 'input_warmup_s', .3)
                if warmup > 0:
                    ready_at = time.monotonic() + warmup
                    while time.monotonic() < ready_at:
                        pump(check_motor=False)
                        if not errors.empty():
                            raise Fault(f'录音异常，未确认启动：{errors.get_nowait()}')
                        stopped.wait(.01)
                listening = True
                deadline = time.monotonic() + self.timeout
                print(f'等待完整语音“{phrase}”；Enter 不会启动。Ctrl+C 中止。', flush=True)
                while time.monotonic() < deadline:
                    pump(check_motor=False)
                    if not errors.empty():
                        raise Fault(f'录音异常，未确认启动：{errors.get_nowait()}')
                    if time.monotonic() >= deadline:
                        break
                    try:
                        text = results.get(timeout=.01)
                    except queue.Empty:
                        continue
                    event('voice_final_result', text=text)
                    print(f'识别：{text}', flush=True)
                    if matches_phrase(text, phrase):
                        matched = True
                        break
        finally:
            # Microphone closes first, then the decoder stops. Motion/answer
            # cannot begin while a background recognition thread is still live.
            stopped.set()
            worker.join(timeout=.1)
            self.last_audio_stats = dict(stats)
            if worker.is_alive():
                raise Fault('语音解码线程未退出；未确认启动')
        if not errors.empty():
            raise Fault(f'录音异常，未确认启动：{errors.get_nowait()}')
        if not matched:
            raise Fault(f'等待“{phrase}”超时；未启动')


class FixedDialogueStart:
    confirmation_meaning = 'start_after_fixed_answer'

    def __init__(self, listener, speaker):
        self.listener, self.speaker = listener, speaker

    def wait(self, pump, event):
        # Listener closes its stream before the answer, preventing feedback from
        # the laptop speaker from being interpreted as another user request.
        self.listener.wait(pump, event)
        event('fixed_question_matched', question=FIXED_QUESTION)
        event('fixed_answer_playback_started', text=FIXED_ANSWER)
        self.speaker.say_and_wait(FIXED_ANSWER, pump, timeout=45)
        event('fixed_answer_playback_complete', text=FIXED_ANSWER)


def _play_text(engine, text):
    """Return only after checked playback. pyttsx3's Linux say() ignores the
    aplay exit code, so rendering then checking the player is needed here.
    """
    if sys.platform.startswith('linux'):
        pulse = bool(os.environ.get('PULSE_SERVER'))
        executable = 'paplay' if pulse else 'aplay'
        player = shutil.which(executable)
        if player is None:
            raise RuntimeError(f'缺少 {executable}，无法确认播报完成')
        with tempfile.TemporaryDirectory(prefix='keyflow_speech_') as directory:
            path = Path(directory) / 'speech.wav'
            engine.save_to_file(text, str(path))
            engine.runAndWait()
            with wave.open(str(path), 'rb') as audio:
                if audio.getnframes() <= 0:
                    raise RuntimeError('语音合成得到空音频')
            # Both paplay and aplay wait for the file playback/drain to finish.
            subprocess.run([player, str(path)], check=True, timeout=40,
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    else:
        finished, errors = [], []
        token = engine.connect('finished-utterance', lambda name, completed: finished.append(completed))
        error_token = engine.connect('error', lambda name, exception: errors.append(str(exception)))
        try:
            engine.say(text)
            engine.runAndWait()
            if errors or not finished or not all(finished):
                raise RuntimeError(f'播报未正常完成：{errors}')
        finally:
            engine.disconnect(token)
            engine.disconnect(error_token)


def _speaker_worker(messages, statuses, voice, rate, backend):
    """The speech engine lives in a separate spawned process."""
    native = None
    try:
        if choose_backend(backend, voice) == 'windows':
            native = WindowsSpeech(voice, rate)
            statuses.put(('ready', f'Windows / {native.voice}'))
            while True:
                message = messages.get()
                if message is None:
                    break
                message_id, text = message
                native.speak(text)
                statuses.put(('done', message_id))
            return
        import pyttsx3
        engine = pyttsx3.init()
        voices = engine.getProperty('voices')
        if voice is None:
            candidates = [v for v in voices if any(word in
                          (str(v.id) + str(v.name) + str(v.languages)).lower()
                          for word in ('zh', 'cmn', 'mandarin', 'chinese'))]
            if not candidates:
                raise RuntimeError('未发现中文语音，请安装 espeak-ng 或指定 --tts-voice')
            voice = candidates[0].id
            if sys.platform.startswith('linux'):
                # eSpeak's Mandarin base voice is male; f3 is an installed
                # female variant. An explicit --tts-voice still takes priority.
                voice = voice.split('+', 1)[0] + '+f3'
        engine.setProperty('voice', voice)
        engine.setProperty('rate', rate)
        statuses.put(('ready', voice))
        while True:
            message = messages.get()
            if message is None:
                break
            message_id, text = message
            _play_text(engine, text)
            statuses.put(('done', message_id))
        engine.stop()
    except Exception as exc:
        statuses.put(('error', str(exc)))
    finally:
        if native is not None:
            native.close()


class Speaker:
    def __init__(self, voice=None, rate=175, backend='auto'):
        ctx = multiprocessing.get_context('spawn')
        self.messages, self.statuses = ctx.Queue(32), ctx.Queue()
        self.process = ctx.Process(target=_speaker_worker,
                                   args=(self.messages, self.statuses, voice, rate, backend), daemon=True)
        self.failed = False
        self.last_error = ''
        self.counter, self.completed = 0, set()
        self.process.start()
        try:
            status, detail = self.statuses.get(timeout=15)
            if status != 'ready':
                raise Fault(detail)
            print(f'中文播报引擎已准备：{detail}', flush=True)
        except BaseException as exc:
            self.close(drain=False)
            if isinstance(exc, KeyboardInterrupt):
                raise
            raise Fault(f'播报初始化失败：{exc}。Windows 语音需可用的 WSL 互操作；可用 --tts-backend espeak 切回本地合成。') from exc

    def poll_status(self):
        while True:
            try:
                status, detail = self.statuses.get_nowait()
            except queue.Empty:
                break
            if status == 'done':
                self.completed.add(detail)
            elif status == 'error':
                self.failed, self.last_error = True, detail
                print(f'播报失败：{detail}；请查看终端提示。', flush=True)

    def say(self, text):
        self.enqueue(text, required=False)

    def enqueue(self, text, required):
        # Never synthesize, wait for playback, or block on a full queue here.
        print(f'[播报文本] {text}', flush=True)
        self.poll_status()
        if not self.process.is_alive():
            self.failed = True
        if self.failed:
            if required:
                raise Fault(f'固定回答播报不可用，未启动：{self.last_error}')
            print('播报进程已退出，后续步骤请查看终端提示。', flush=True)
            return
        self.counter += 1
        try:
            self.messages.put_nowait((self.counter, text))
        except queue.Full:
            if required:
                raise Fault('固定回答无法入队，未启动')
            print('播报队列已满，本条仅显示文字。', flush=True)
            return
        return self.counter

    def say_and_wait(self, text, pump, timeout=45):
        if not math.isfinite(timeout) or timeout <= 0:
            raise Fault('播报等待超时必须为正数')
        message_id = self.enqueue(text, required=True)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            # This synchronous gate is used before motor initialization only.
            # Continue arm feedback checks while the audio child is playing.
            pump(check_motor=False)
            self.poll_status()
            if message_id in self.completed:
                self.completed.remove(message_id)
                return
            if self.failed or not self.process.is_alive():
                raise Fault(f'固定回答播报失败，未启动：{self.last_error}')
        raise Fault('固定回答播放超时，未启动')

    def close(self, drain=True):
        if self.process.is_alive() and drain:
            try:
                self.messages.put_nowait(None)
                self.process.join(timeout=15)
            except queue.Full:
                pass
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=1)
        # A wedged audio backend must not block interpreter shutdown either.
        for q in (self.messages, self.statuses):
            q.cancel_join_thread()
            q.close()


def add_speech_arguments(parser):
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--voice-start', action='store_true', help='仅用“确认扎针”替代整轮启动 Enter；每点仍需 Enter')
    modes.add_argument('--fixed-dialogue', action='store_true', help='听到“膝骨关节炎”后播报固定回答，播放结束自动启动；每点仍需 Enter')
    parser.add_argument('--speak', action='store_true', help='通过独立进程播报到位及阶段提示')
    parser.add_argument('--voice-model', type=Path, default=DEFAULT_MODEL)
    parser.add_argument('--mic-device', type=microphone_device, help='sounddevice 麦克风编号或名称')
    parser.add_argument('--voice-timeout', type=float, default=300)
    parser.add_argument('--tts-voice', help='语音名称；WSL 默认 Windows 中文女声，eSpeak 默认 +f3')
    parser.add_argument('--tts-backend', choices=('auto', 'windows', 'espeak'), default='auto',
                        help='auto 在 WSL 优先使用 Windows 中文女声')
    parser.add_argument('--command-grammar', action='store_true',
                        help='语音模式使用定向词表；使用前需测试目标句和非目标句')


def validate_speech_arguments(args):
    if args.command_grammar and not (args.voice_start or args.fixed_dialogue):
        raise Fault('--command-grammar 需要与 --voice-start 或 --fixed-dialogue 同用')


@contextmanager
def speech_session(args):
    # Initialize audio before connecting any robot. Startup failure never moves.
    validate_speech_arguments(args)
    gate, speaker = None, None
    try:
        if args.voice_start or args.fixed_dialogue:
            phrase = FIXED_QUESTION if args.fixed_dialogue else START_PHRASE
            gate = VoiceStart(args.voice_model, args.mic_device, args.voice_timeout, phrase)
            if args.command_grammar:
                apply_command_grammar(gate, phrase)
        if args.speak or args.fixed_dialogue:
            speaker = Speaker(args.tts_voice, backend=args.tts_backend)
        if args.fixed_dialogue:
            gate = FixedDialogueStart(gate, speaker)
        yield gate, speaker
    except BaseException:
        if speaker is not None:
            speaker.close(drain=False)
            speaker = None
        raise
    finally:
        if speaker is not None:
            speaker.close()
