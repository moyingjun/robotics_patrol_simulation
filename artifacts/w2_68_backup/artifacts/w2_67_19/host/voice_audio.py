"""Local-only W2.64-C WinRT speech, with bounded input and work."""
import base64
from functools import lru_cache
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
from threading import BoundedSemaphore
import wave

SLOTS = BoundedSemaphore(2)
SCRIPT = Path(__file__).with_name('local_voice.ps1')
WAV_ROUTE = '/api/voice/wav'


@lru_cache(maxsize=24)
def local_wave(text):
    if (not isinstance(text, str) or not text.strip() or len(text.encode('utf-16-le')) > 360
            or any(ord(char) < 32 for char in text)):
        raise ValueError('无效的本地语音文字')
    powershell = (shutil.which('powershell.exe') if sys.platform == 'win32'
                  else '/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe'
                  if os.environ.get('WSL_DISTRO_NAME') else None)
    if not powershell:
        raise OSError('Windows 中文语音不可用')
    command = base64.b64encode(SCRIPT.read_text(encoding='utf-8').encode('utf-16-le')).decode('ascii')
    if not SLOTS.acquire(blocking=False):
        raise OSError('本机语音正在处理其他请求')
    try:
        result = subprocess.run([powershell, '-NoProfile', '-NonInteractive', '-EncodedCommand', command],
                                input=(text + '\n').encode('utf-8'), capture_output=True, timeout=12,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    finally:
        SLOTS.release()
    if result.returncode:
        raise OSError('Windows 中文语音不可用')
    with wave.open(io.BytesIO(result.stdout), 'rb') as audio:
        if audio.getnframes() < audio.getframerate() // 5:
            raise OSError('Windows 返回的语音为空')
    return result.stdout


def write_voice(handler, payload):
    try:
        data = local_wave(payload.get('text'))
    except (AttributeError, TypeError, ValueError):
        return handler.write({'ok': False, 'error': '无效的本地语音请求'}, status=400)
    except (OSError, EOFError, wave.Error, subprocess.TimeoutExpired):
        return handler.write({'ok': False, 'error': '本机中文语音不可用'}, status=503)
    return handler.write(data, 'audio/wav')
