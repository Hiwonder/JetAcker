#!/usr/bin/env python3
# encoding: utf-8
# @Author: Aiden
# @Date: 2022/11/21
import os
import shutil
import subprocess
import warnings
from pathlib import Path

wav_path = '/home/ubuntu/ros2_ws/src/xf_mic_asr_offline/feedback_voice'

_SPEECH_BACKEND_OK = None  # None=unknown, True=usable, False=unusable

def get_path(f, language='Chinese'):
    if language == 'Chinese':
        return os.path.join(wav_path, f + '.wav')
    else:    
        return os.path.join(wav_path, 'english', f + '.wav')

def _try_play_with_speech(path: str, volume: int) -> bool:
    """
    Prefer the project's speech backend if it imports cleanly.
    Returns True if playback was attempted successfully.
    """
    global _SPEECH_BACKEND_OK
    if _SPEECH_BACKEND_OK is False:
        return False
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", category=UserWarning)
            from speech import speech  # type: ignore
        speech.set_volume(volume)
        speech.play_audio(path)
        _SPEECH_BACKEND_OK = True
        return True
    except Exception:
        _SPEECH_BACKEND_OK = False
        return False

def _try_set_volume(volume: int) -> None:
    # Best-effort: don't hard-fail if mixer is unavailable.
    if not shutil.which('amixer'):
        return
    for args in (
        ['amixer', '-q', '-D', 'pulse', 'sset', 'Master', f'{volume}%'],
        ['amixer', '-q', 'sset', 'Master', f'{volume}%'],
    ):
        try:
            subprocess.run(args, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except Exception:
            continue

def _try_play_with_aplay(path: str) -> bool:
    if not shutil.which('aplay'):
        return False
    for args in (
        ['aplay', '-q', '-D', 'pulse', path],
        ['aplay', '-q', path],
    ):
        try:
            subprocess.run(args, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
        except Exception:
            continue
    return False

def play(voice, volume=80, language='Chinese'):
    path = get_path(voice, language)
    if not Path(path).exists():
        print('error voice file not found:', path)
        return

    # 1) Try the original speech backend (may fail due to SciPy/NumPy mismatch).
    if _try_play_with_speech(path, int(volume)):
        return

    # 2) Fallback to system tools (robust on minimal systems/SSH).
    _try_set_volume(int(volume))
    if _try_play_with_aplay(path):
        return

    print('error: cannot play audio (speech backend import failed and aplay not available)')

if __name__ == '__main__':
    play('ok')
    play('running', language="English")
    play('running')

