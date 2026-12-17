"""Unitree-Originalbeispiel für Lautsprecher und Lichtband (G1).

Quelle: unitree_sdk2_python/example/g1/audio/g1_audio_client_example.py
Für die Academy angepasst:
  * sport_client.WaveHand() entfernt - an Tag 1 bewegt sich der Roboter nicht.
  * Die Sprachausgabe der Unitree-TTS (TtsMaker) ist Chinesisch; der Text
    lautet sinngemäß: "Hallo zusammen! Ich bin der humanoide Roboter von Unitree.
    Das Sprach-Beispiel läuft. Schön, euch kennenzulernen!"

Aufruf im Terminal:   python3 g1_audio_beispiel.py eth0
"""
import sys
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(f"Aufruf: python3 {sys.argv[0]} <Netzwerkschnittstelle, hier: eth0>")
        sys.exit(-1)

    ChannelFactoryInitialize(0, sys.argv[1])

    audio_client = AudioClient()
    audio_client.SetTimeout(10.0)
    audio_client.Init()

    print("Lautstärke vorher:", audio_client.GetVolume())
    audio_client.SetVolume(85)
    print("Lautstärke nachher:", audio_client.GetVolume())

    audio_client.TtsMaker("大家好!我是宇树科技人形机器人。语音开发测试例程运行成功！ 很高兴认识你！", 0)
    time.sleep(8)
    audio_client.TtsMaker("接下来测试灯带开发例程！", 0)  # "Jetzt testen wir das Lichtband!"
    time.sleep(1)
    for r, g, b in ((255, 0, 0), (0, 255, 0), (0, 0, 255)):
        audio_client.LedControl(r, g, b)
        time.sleep(1)
    time.sleep(2)
    audio_client.TtsMaker("测试完毕，谢谢大家！", 0)  # "Test beendet, vielen Dank!"
    print("Beispiel beendet.")
