# Sidearhitektuuride võrdlus kantavate inertsiaalandurite andmete edastamisel roboti digitaalse kaksiku kaugjuhtimiseks

Bakalaureusetöö lähtekood. Kirill Zahharov, Tallinna Tehnikaülikool, Virumaa kolledž, 2026.

Katsestend: kaks käele kinnitatud andurimoodulit (XIAO ESP32-S3 + BNO086) saadavad käe
orientatsiooni arvutisse viie sidearhitektuuri kaudu (ESP-NOW, UDP, TCP, MQTT QoS 0 ja QoS 1).
Arvutis töötav sild arvutab küünarliigese nurga ja randme asendi ning NVIDIA Isaac Simis
liigutab Unitree G1 robotimudeli paremat kätt samamoodi. Iga paketi koopia saadetakse ka USB
kaudu (USB-võrdluskanal), mille järgi mõõdetakse sidearhitektuuri lisaviivitust.

```
andur 1, andur 2 --(ESP-NOW / UDP / TCP / MQTT)--> sild --> live_state.json --> Isaac Sim
        \---------------(USB-võrdluskanal)---------> sild --> logi (Parquet)
```

## Hoidla sisu

| Kaust / fail | Sisu | Lõputöös |
|---|---|---|
| `firmware/sensor_pio/` | Andurimooduli püsivara (PlatformIO): BNO086 lugemine, paketi koostamine, saatmine valitud sidearhitektuuri kaudu, USB-koopia, käsud `ch <N>` ja `replay on/off`, taasesitus failist | 3.2 |
| `firmware/sensor_pio/data/` | Taasesituse failid kummalegi andurile (laaditakse käsuga `pio run -t uploadfs`) | 3.2 |
| `firmware/receiver/` | ESP-NOW vastuvõtja püsivara: edastab paketid muutmata kujul USB kaudu arvutisse | 3.3 |
| `firmware/*/include/bomsh_packet.h` | 36-baidise andmepaketi kirjeldus ja kontrollsumma (CRC-8) | tabel 3.1 |
| `shared/bomsh_packet.py` | Sama pakett Pythonis: paketi lugemine ja kontroll, pakettide eraldamine baidivoost | tabel 3.1 |
| `bridge/main.py` | Sild: vastuvõtumoodulite käivitamine, logi, kalibreerimine (Enter), olekufaili kirjutamine | 3.4 |
| `bridge/transport/` | Vastuvõtumoodulid: jadaport (ESP-NOW vastuvõtja ja USB), UDP, TCP, MQTT | 3.4.1 |
| `bridge/processing/elbow.py` | Küünarliigese nurk kahe anduri kvaternioonist | 3.4.2 |
| `bridge/processing/arm_position.py` | Randme asend õla suhtes (otsekinemaatika) | 3.4.2 |
| `bridge/processing/filters.py` | Robotile saadetavate väärtuste filtrid: kiiruspiirang ja libisev mediaan | 3.4.3 |
| `bridge/storage/logger.py` | Katse logi (Parquet + JSON) | 3.4.4 |
| `isaac_sim_control.py` | Isaac Simi skript: sihtnurgad, eksponentsiaalne silumine, ohutuskiht (andmevoo valvur 0,5 s), logi | 3.5, 3.6 |
| `tools/parquet_to_replayfile.py` | Salvestatud liigutusest taasesituse failide koostamine (20 ms samm) | 3.2 |
| `tools/replay_both.py` | Sama käsu saatmine mõlemale andurile (nt `replay on`, `ch 2`) | 4.2 |
| `andmed/proov_1.parquet` | Taasesituseks salvestatud südamekujuline liigutus | 3.2 |
| `andmed/side_tasand/` | Side tasandi katsed: 5 sidearhitektuuri × 5 kordust, puhas ja koormatud tingimus | 5.1, lisa 3 |
| `andmed/viivituse_jaotus/` | Viivituse jaotuse katsed: silla logid ja Isaac Simi logid | 5.2, lisa 4 |
| `andmed/tugev_koormus/` | Katsed umbes 40 Mbit/s taustakoormusega | 5.3, lisa 3 |
| `andmed/katkestused/` | Side katkemise katsed ja ohutuskihi sündmuste logi | 5.3, lisa 5 |
| `analuus/` | Tulemuste analüüs: tabelid ja joonised | 5, lisad 3-5 |
| `mosquitto_bomsh.conf` | Mosquitto vahendusserveri seadistus (port 1883) | 2.4 |

## Kasutamine

### Püsivara

Vajalik on PlatformIO (VS Code).

1. Kopeeri `firmware/sensor_pio/include/secrets_example.h` nimega `secrets.h` ja kirjuta sinna Wi-Fi võrgu nimi ja parool.
2. Kontrolli `main.cpp` alguses vastuvõtja MAC-aadressi ja silla arvuti IP-aadressi.
3. Andurid:
   ```
   cd firmware/sensor_pio
   pio run -e sensor1 -t upload
   pio run -e sensor1 -t uploadfs
   ```
   ja sama `sensor2` jaoks.
4. Vastuvõtja: `cd firmware/receiver` ja `pio run -t upload`.

Ruuteri Wi-Fi kanal peab olema fikseeritud (töös kanal 6), sest ESP-NOW kasutab sama kanalit.

### Sild

Python 3.10 või uuem, käivitada hoidla juurkaustast.

```
pip install -r requirements.txt
python -m bridge.main --radio-port COM5 --usb-port COM3                  # ESP-NOW
python -m bridge.main --udp-port 5005 --usb-port COM3                    # UDP
python -m bridge.main --tcp-port 5006 --usb-port COM3                    # TCP
python -m bridge.main --mqtt-broker 127.0.0.1 --mqtt-qos 1 --usb-port COM3   # MQTT QoS 1
```

Sidearhitektuur valitakse anduril käsuga, nt `python tools/replay_both.py COM3 COM7 "ch 2"`
(0 USB, 1 ESP-NOW, 2 UDP, 3 TCP, 4 MQTT QoS 0, 5 MQTT QoS 1). Taasesitus:
`python tools/replay_both.py COM3 COM7 "replay on"`.

Roboti juhtimiseks lisada `--elbow --arm-position --arm-l1 0.255 --arm-l2 0.285`. Seejärel
hoia käsi sirgelt alla ja vajuta Enter (kalibreerimine). Ctrl+C lõpetab katse ja logi
salvestatakse kausta `logs/`.

### Isaac Sim

Ava stseen Unitree G1 mudeliga (`/World/g1`), vajuta Play ja käivita `isaac_sim_control.py`
Script Editoris. Faili alguses tuleb `BOMSH_DIR` seada kaustale, kuhu sild kirjutab `live_state.json`.

### Analüüs

```
pip install -r analuus/requirements.txt
python analuus/kaivita_koik.py
```

Skriptid loevad katsete logisid kaustast `andmed/` ja koostavad lõputöö tabelid 5.1-5.5,
lisade tabelid ning joonised 5.1 ja 5.2 kausta `analuus/valjund/`.
