"""Persistent Windows SAPI speech via WSL interop; no network or robot access."""
import base64
import json
import os
import select
import shutil
import subprocess
import time


# Text and voice names travel as JSON data over stdin, never as shell code.
SCRIPT = r'''
$ErrorActionPreference = 'Stop'
[Console]::InputEncoding = New-Object System.Text.UTF8Encoding($false)
[Console]::OutputEncoding = New-Object System.Text.UTF8Encoding($false)
$synth = $null
try {
    Add-Type -AssemblyName System.Speech
    $configLine = [Console]::ReadLine()
    if ($null -eq $configLine) { exit 1 }
    $config = $configLine | ConvertFrom-Json
    $synth = New-Object System.Speech.Synthesis.SpeechSynthesizer
    if ($config.voice) {
        $synth.SelectVoice([string]$config.voice)
    } else {
        $selected = $synth.GetInstalledVoices() | Where-Object {
            $_.Enabled -and $_.VoiceInfo.Culture.Name -eq 'zh-CN' -and
            $_.VoiceInfo.Gender -eq [System.Speech.Synthesis.VoiceGender]::Female
        } | Select-Object -First 1
        if ($null -eq $selected) { throw 'No enabled zh-CN female Windows voice' }
        $synth.SelectVoice($selected.VoiceInfo.Name)
    }
    $synth.Rate = [int]$config.rate
    $synth.SetOutputToDefaultAudioDevice()
    $voiceList = @($synth.GetInstalledVoices() | Where-Object { $_.Enabled } | ForEach-Object {
        @{name=$_.VoiceInfo.Name; language=$_.VoiceInfo.Culture.Name; gender=$_.VoiceInfo.Gender.ToString()}
    })
    [Console]::WriteLine((@{status='ready'; voice=$synth.Voice.Name; voices=$voiceList} | ConvertTo-Json -Compress -Depth 4))
    while ($null -ne ($line = [Console]::ReadLine())) {
        $request = $line | ConvertFrom-Json
        if ($request.command -eq 'close') { break }
        if ($request.command -ne 'speak') { throw 'Unknown speech command' }
        $synth.Speak([string]$request.text)
        [Console]::WriteLine((@{status='done'; id=$request.id} | ConvertTo-Json -Compress))
    }
} catch {
    [Console]::WriteLine((@{status='error'; error=$_.Exception.Message} | ConvertTo-Json -Compress))
    exit 1
} finally {
    if ($null -ne $synth) { $synth.Dispose() }
}
'''


def choose_backend(backend='auto', voice=None):
    if backend != 'auto':
        return backend
    # Preserve explicit eSpeak voice ids used by earlier commands.
    if voice and ('/' in voice or '+' in voice):
        return 'espeak'
    if os.environ.get('WSL_DISTRO_NAME') and shutil.which('powershell.exe'):
        return 'windows'
    return 'espeak'


class WindowsSpeech:
    def __init__(self, voice=None, rate=175):
        executable = shutil.which('powershell.exe')
        if not executable:
            raise RuntimeError('找不到 powershell.exe，Windows 语音需要 WSL 互操作')
        encoded = base64.b64encode(SCRIPT.encode('utf-16-le')).decode('ascii')
        self.process = subprocess.Popen(
            [executable, '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            bufsize=0)
        self.buffer, self.counter = b'', 0
        try:
            self.send({'voice': voice, 'rate': max(-10, min(10, round((rate - 175) / 30)))})
            response = self.receive(timeout=12)
            if response.get('status') != 'ready':
                raise RuntimeError('Windows 语音未就绪')
            self.voice = response['voice']
            self.voices = response.get('voices', [])
        except BaseException:
            self.close()
            raise

    def send(self, value):
        if self.process.poll() is not None:
            raise RuntimeError('Windows 语音进程已退出')
        self.process.stdin.write((json.dumps(value, ensure_ascii=False) + '\n').encode('utf-8'))
        self.process.stdin.flush()

    def receive(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if b'\n' in self.buffer:
                raw, self.buffer = self.buffer.split(b'\n', 1)
                message = json.loads(raw.decode('utf-8-sig'))
                if message.get('status') == 'error':
                    raise RuntimeError(message.get('error', 'Windows 语音错误'))
                return message
            if select.select([self.process.stdout], [], [], min(.1, max(0, deadline-time.monotonic())))[0]:
                chunk = os.read(self.process.stdout.fileno(), 4096)
                if not chunk:
                    raise RuntimeError('Windows 语音连接断开')
                self.buffer += chunk
                if len(self.buffer) > 65536:
                    raise RuntimeError('Windows 语音返回数据异常')
        raise RuntimeError('Windows 语音响应超时')

    def speak(self, text):
        self.counter += 1
        self.send({'command': 'speak', 'id': self.counter, 'text': text})
        response = self.receive(timeout=40)
        if response.get('status') != 'done' or response.get('id') != self.counter:
            raise RuntimeError('Windows 语音未确认本条播放完成')

    def close(self):
        try:
            if self.process.poll() is None:
                self.send({'command': 'close'})
                self.process.wait(timeout=2)
        except (OSError, RuntimeError, subprocess.TimeoutExpired):
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
        finally:
            for stream in (self.process.stdin, self.process.stdout):
                stream.close()
