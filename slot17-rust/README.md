# Slot17-Rust

Extreem CPU- en geheugenzuinige, **100% standalone** Rust-herschrijving van **Slot17**: een *receive-only* TETRA uplink burst-detector op basis van de publieke **ETSI EN 300 392-2** trainingspatronen (`CUB`, `NUB1`, `NUB2`).

Ontworpen om moeiteloos real-time te draaien op lichte ARM64 SBC's in de auto (**Raspberry Pi Zero 2 W**, **Orange Pi 3** en **Raspberry Pi 4**) zonder enige cloud- of externe server-afhankelijkheid.

## Kernpunten

- **Strikt Receive-Only & Eerlijk:** Herkent uitsluitend publieke ETSI fysieke-laag trainingssequenties. Decodeert **geen** verkeersdata, doet **geen** decryptie, en claimt geen identiteit, afstand of richting.
- **100% Standalone & Lokaal:** Geen externe VPS-relay, geen Pushover, nul uitgaand verkeer. Gebruik hem volledig zelfstandig met **fysieke LEDs + piezo-piepjes**, verbind je telefoon rechtstreeks via **Bluetooth Low Energy (BLE)**, of open de lokale configuratie- en diagnostiekpagina.
- **Real-time `f32` Zero-Alloc DSP:**
  - Strikt `f32` DSP-pipeline (`0` heap-allocaties in de hot loop, geverifieerd via een `#[global_allocator]` unit-test).
  - Wait-free `rtrb` SPSC ringbuffers tussen dedicated OS-threads voor SDR en DSP (losgekoppeld van de 1-thread `axum` webserver).
  - ~`700 MS/s` channelizer-doorvoer op desktop (~`3–7%` van één Cortex-A53 core op Pi Zero 2 W / Orange Pi 3).
  - Behoudt alle false-match barrières uit `Slot17-main`, inclusief modulatie-coherentie (`C_mod >= 0.15`), takloze differentiële correlatie, de verplichte **3-symbool `NUB_TAIL` check** (`< 1 : 113.000` false-match ratio), `384.0 MHz` klok-spur onderdrukking en `4.6 kHz` bezettingsgraad-gate.
- **Standby-radio's (Slot17 1.10.2–1.13.0):** Zoekt de 2 ms toon in de smalle FFT-bin, ook terwijl de ontvangerfrequentie wordt geleerd. Na een eerste puls volgt de detector het 4,08 s-ritme, houdt radio's op hetzelfde kanaal apart en rapporteert aantal, duur en trend. Gewone pulsen vanaf 10 dB tonen 13 s lang een violette **STANDBY**-rij; onder 25 dB zonder geluid en onder alle andere signalen. Zwakkere en voorspelde volgpulsen verplaatsen de meter niet. De optionele zachte tik is alleen voor een sterke nieuwe radio, met drempels en tussenpozen die het aantal tikken beperken; vanaf 50 dB klinkt een dubbele tik (app 1.13.0, Android 1.14.0). Een verloren verbinding laat een nieuwe tik niet ongemerkt verdwijnen.
- **Modulair SDR-ontwerp (`File`, `Nooelec RTL-SDR v5`, `Airspy Mini`):**
  - Wissel via `config.toml` of `--driver file|rtlsdr|airspy` zonder codewijzigingen.
  - **1× Nooelec RTL-SDR v5 (`2.56 MS/s`):** bewaakt 100 TETRA-kanalen (`2.5 MHz`, bijv. `380.0–382.5 MHz` op center `381.25 MHz`) incl. automatische DC-spike verwijdering.
  - **Airspy Mini (`6.0 MS/s`):** bewaakt alle **200 TETRA uplink-kanalen (`380.0–385.0 MHz`)** tegelijk op center `382.5 MHz`, inclusief Airspy USB-sessiebeveiliging (`Restart=no`, één sessie per boot, veilige stream-exit).

---

## Wisselen tussen RTL-SDR v5 (nu) en Airspy Mini (straks)

Pas in `/etc/slot17-rust/config.toml` (zie `config.example.toml`) alleen het `[sdr]` blok aan:

### Huidige setup: Nooelec RTL-SDR v5
```toml
[sdr]
driver = "rtlsdr"
center_freq_hz = 381_250_000   # Kanalen 0..99 (380.0 - 382.5 MHz); of 383_750_000 voor 100..199
sample_rate_hz = 2_560_000
rtlsdr_gain_db = 29.7
ppm = 0.0
bias_tee = false               # Laat op false bij passieve / DC-gegronde antennes!
```

### Overstap naar Airspy Mini
```toml
[sdr]
driver = "airspy"
center_freq_hz = 382_500_000   # Volledige 5 MHz TETRA uplink-band: alle 200 kanalen (380.0 - 385.0 MHz)
sample_rate_hz = 6_000_000
airspy_lna_gain = 12
airspy_mixer_gain = 12
airspy_vga_gain = 12
bias_tee = false
```

---

## Alles controleren in een drukke omgeving

Elk venster van 250 ms worden alle kandidaat-kanalen en al hun bursts gecontroleerd, de sterkste burst per kanaal eerst. Alleen de tijd is begrensd:

```toml
[dsp]
max_candidates_per_window = 200   # hele band
max_bursts_per_candidate = 16
confirm_budget_s = 0.18           # maximale rekentijd per venster; 0 = geen limiet (alleen voor bestanden)
```

> **Bestaande installatie?** Een oude `/etc/slot17-rust/config.toml` bevat nog `8` en `6`. Pas die twee waarden aan, anders blijft de oude grens gelden.

De lokale webpagina toont bij **Skipped / partly checked** hoeveel kandidaat-kanalen door tijdgebrek niet of maar deels zijn bekeken. Dat hoort in rustig gebied op `0 / 0` te blijven. De samplebuffers gebruiken bij 6 MS/s ongeveer 70 MB RAM.

---

## GPIO Aansluiting (Raspberry Pi & Orange Pi)

`slot17-rust` gebruikt de standaard Linux character-device v2 interface (`/dev/gpiochip*` via `gpiocdev`) en werkt daarmee zowel op **Raspberry Pi (4 / Zero 2 W)** als op **Orange Pi 3**.

- **Status-LED (`status_led_line`, bijv. BCM `17`):**
  - *Uit:* Detector gestopt.
  - *Rustige 0.5 Hz puls (150 ms aan elke 2 s):* Ontvanger luistert gezond.
  - *Snelle dubbele flits:* USB sample-drops of ADC-clipping (`>= 0.1%`).
- **Burst-LED (`burst_led_line`, bijv. BCM `27`):**
  - *Zwak (`< 20 dB` SNR):* 2.5 Hz knipperen.
  - *Matig (`20–35 dB` SNR):* 6.25 Hz snel knipperen.
  - *Sterk (`>= 35 dB` SNR):* 12.5 Hz felle strobe.
- **Optionele Piezo-Buzzer (`buzzer_line`, bijv. BCM `22` via NPN/MOSFET transistor):**
  - Korte enkele piep (`75 ms`) vanaf `buzzer_min_snr_db` (`18 dB` default) met `4 s` cooldown; dubbele urgente piep bij sterke signalen (`>= 35 dB`). Live te dempen via de lokale Web-UI.

> **Tip voor Orange Pi 3:** Gebruik `gpioinfo` (uit het `gpiod` apt-pakket) om het exacte `/dev/gpiochip0` of `/dev/gpiochip1` lijnnummer van jouw header-pin af te lezen.

---

## Direct Verbinden via Bluetooth (Zonder Wi-Fi Hotspot!)

`slot17-rust` bevat een volledige **BlueZ BLE GATT-server** (`src/ble/`) die 100% byte- en cryptografisch compatibel is met het originele Slot17 v1.6 Bluetooth-protocol (`HMAC-SHA256` ondertekende frames + raw `DEFLATE` status/ops):

1. **27-teken koppelcode opvragen op de Pi:**
   ```bash
   slot17-rust --config /etc/slot17-rust/config.toml --show-ble-code
   # of lees direct:
   sudo cat /var/lib/slot17-rust/bluetooth_code.txt
   ```
2. **Verbinden in de Slot17-app op je telefoon (geen hotspot nodig):**
   - Zet Bluetooth aan op je telefoon (**niet** koppelen via het iOS/Android Bluetooth-systeemmenu, maar direct in de Slot17-app).
   - Kies in de Slot17-app voor **Bluetooth / Car Computer**, selecteer **`Slot17`** en vul eenmalig de **27-teken koppelcode** (`XXXX-XXXX-XXXX-XXXX-XXXX-XXXX-XXX`) in.
3. **BlueZ anti-popup instelling op de Pi (`/etc/bluetooth/main.conf`):**
   - Zet in `/etc/bluetooth/main.conf`:
     ```ini
     [Policy]
     AutoEnable=true

     [GATT]
     Client = false
     ```
     en voer `sudo rfkill unblock bluetooth && sudo systemctl restart bluetooth` uit. `Client = false` voorkomt dat BlueZ zelf de telefoon als GATT-client bevraagt (waardoor iOS/Android anders onnodige systeem-koppelpopups tonen).
4. **Ingebouwd Zwevend Waze LED-Balkje op Android (`android/`):**
   - De meegeleverde Android-app (`android/app/src/main/kotlin/nl/slot17/app/EdgeOverlay.kt`) tekent via `SYSTEM_ALERT_WINDOW` een slank, versleepbaar **10-segments verticaal LED-balkje + verbindingsstatus-LED** aan de linker- of rechterrand van je telefoonscherm — direct bovenop **Waze** zonder kaart-aanrakingen of het toetsenbord te blokkeren.
   - Gebruikt dezelfde directe Bluetooth-verbinding met de Pi (géén hotspot en géén tweede achtergrond-app nodig) en verdwijnt automatisch wanneer de auto/Pi uitstaat (*"Only while car computer is live"*).
   - Daarnaast biedt dezelfde BLE GATT-service ook characteristic `f9cb0005-aa93-4349-a576-0e70a736266f` (`Read + Notify`) met compacte UTF-8 JSON voor eventuele externe BLE-clients.
   - Wil je in de auto **uitsluitend** Bluetooth + GPIO gebruiken zonder open Wi-Fi/TCP-poort? Zet `web.enabled = false` (of `--no-web`); BLE blijft volledig zelfstandig draaien.

---

## Lokale configuratie- en diagnostiekpagina (optioneel)

Slot17-Rust heeft geen cloud/VPS-koppeling en stuurt geen gebeurtenissen naar een externe server. Wanneer `web.enabled = true` (standaard poort `5732`) start de Pi alleen een lokale webpagina voor configuratie en controles:

1. Open `http://<pi-ip>:5732/` om detectorstatus, SDR-instellingen, ruisvloer, USB-fouten, CPU, temperatuur, Bluetooth en RAM-logstatus te controleren.
2. De pagina kan de DSP-drempel en buzzer-mute voor de huidige run aanpassen en een fysieke testmelding starten.
3. `viewer_key` beschermt de lokale pagina en bediening. De telefoon-app gebruikt de rechtstreekse Bluetooth-verbinding; de HTTP/SSE-app-feed, HTTP-opdrachten en Waze WebSocket zijn niet beschikbaar.

Zet `web.enabled = false` voor gebruik zonder lokale webpagina. BLE en GPIO blijven zelfstandig werken.

---

## Bouwen, Testen & Cross-Compilen

### 1. Offline testen & benchmarks (Windows / macOS / Linux zonder SDR C-libs)
```bash
cargo test
cargo bench --bench dsp_bench
cargo run --release -- --input pad/naar/opname.iq
```

### 2. Direct bouwen op de Raspberry Pi 4 (64-bit Raspberry Pi OS / Armbian)
```bash
sudo apt update
sudo apt install -y build-essential pkg-config libclang-dev libdbus-1-dev rfkill \
    libsoapysdr-dev soapysdr-tools soapysdr-module-rtlsdr soapysdr-module-airspy gpiod

cargo build --release --features soapy,gpio,ble
```

### 3. Cross-compilen vanaf PC naar `aarch64-unknown-linux-gnu` (Pi Zero 2 W / Orange Pi 3 / Pi 4)
Met [cross](https://github.com/cross-rs/cross) (gebruikt de meegeleverde `Cross.toml` en `.cargo/config.toml` met `-C target-cpu=cortex-a53`):
```bash
cargo install cross --git https://github.com/cross-rs/cross
cross build --release --target aarch64-unknown-linux-gnu --features soapy,gpio,ble
```
De resulterende enkele statisch-ingesloten binary staat in:
`target/aarch64-unknown-linux-gnu/release/slot17-rust`

---

## Installatie als `systemd` Service op de Pi / Orange Pi

```bash
# 1. Runtime packages op doelboard (geen Rust compiler nodig op Pi Zero 2 W!)
sudo apt update
sudo apt install -y libsoapysdr0.8 soapysdr-module-rtlsdr soapysdr-module-airspy gpiod

# 2. Blacklist Linux DVB-T TV-driver (voor Nooelec RTL-SDR v5) + installeer udev rechten
sudo cp deploy/slot17-blacklist-dvb.conf /etc/modprobe.d/
sudo cp deploy/99-slot17-sdr-gpio.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo groupadd -f gpio && sudo groupadd -f plugdev
sudo usermod -aG plugdev,gpio $USER

# 3. Installeer binary, config en systemd service
sudo cp target/aarch64-unknown-linux-gnu/release/slot17-rust /usr/local/bin/slot17-rust
sudo chmod +x /usr/local/bin/slot17-rust
sudo mkdir -p /etc/slot17-rust
sudo cp config.example.toml /etc/slot17-rust/config.toml
sudo nano /etc/slot17-rust/config.toml   # Stel driver = "rtlsdr" of "airspy" en GPIO pinnen in

sudo cp deploy/slot17-rust.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now slot17-rust.service
sudo journalctl -u slot17-rust.service -f
```

---

## Herkomst en licentie

Dit is een bewerking (Rust-herschrijving) van [Slot17](https://github.com/efeorman/Slot17) van efeorman.

Required Notice: Copyright 2026 efeorman (https://github.com/efeorman)

Licentie: [PolyForm Noncommercial 1.0.0](https://polyformproject.org/licenses/noncommercial/1.0.0), zie [LICENSE](LICENSE). Alleen niet-commercieel gebruik.
