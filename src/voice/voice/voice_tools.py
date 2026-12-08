import os
import subprocess
import wave
import pydub
import numpy as np
import sounddevice as sd
from pydub import AudioSegment
from ament_index_python.packages import get_package_share_directory

def resolve_path(path:str) -> str:
    if(os.path.isabs(path)):
        return path
    return os.path.join(get_package_share_directory("voice"), path)

def play_wav(path: str, device: str = "") -> None:
    """Toca wav via ALSA (bloqueia até terminar)"""
    cmd = ["aplay", "-q"]
    if device:
        cmd.extend(["-D", device])
    cmd.append(path)
    subprocess.run(cmd, check=True)

def load_mp3(path: str):
    """Retorna (array float32 normalizado, frame_rate)."""
    audio = AudioSegment.from_mp3(path)
    data_audio = np.array(audio.get_array_of_samples(), dtype=np.float32)
    #Normalização de audio
    if audio.sample_width == 2:
        data_audio /= 32768.0
    elif audio.sample_width == 1:
        data_audio = (data_audio - 128.0) / 128.0
    if audio.channels == 2:
        data_audio = data_audio.reshape((-1,2))
    return data_audio, audio.frame_rate
