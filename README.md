# Slot17-Rust

Een zuinige Rust-versie van [Slot17](https://github.com/efeorman/Slot17), met een Android-app die de signaalsterkte als **smal balkje aan de rand van je scherm** toont.

Slot17-Rust luistert op een kleine computer in de auto (Raspberry Pi of Orange Pi) naar de TETRA-uplinkband van 380 tot 385 MHz. Het herkent radiobursts aan de openbare trainingspatronen uit **ETSI EN 300 392-2** en meldt ze via Bluetooth op je telefoon, en als je wilt ook met leds en een pieper.

> **Wat het wel en niet doet.** Het programma ontvangt alleen. Het zendt niet uit op de TETRA-band, ontsleutelt niets en luistert geen gesprekken af. Een melding betekent dat er een TETRA-patroon is herkend. Ze zegt niet wie er zendt, hoe ver weg of uit welke richting.

## Inhoud

- [Wat zit erin](#wat-zit-erin)
- [Benodigdheden](#benodigdheden)
- [Installeren op de Pi](#installeren-op-de-pi)
- [De app met het balkje](#de-app-met-het-balkje)
- [Instellen](#instellen)
- [Leds en pieper](#leds-en-pieper)
- [Lokale webpagina](#lokale-webpagina)
- [Opnames maken](#opnames-maken)
- [Bouwen en testen](#bouwen-en-testen)
- [Problemen oplossen](#problemen-oplossen)
- [Herkomst en licentie](#herkomst-en-licentie)

## Wat zit erin

| Pad | Inhoud |
|---|---|
| `src/` | De detector in Rust: ontvanger, signaalverwerking, Bluetooth, GPIO, webpagina en opnames |
| `android/` | Broncode van de Android-app met het balkje (Kotlin, versie 1.14.0) |
| [`Slot17-Balk-1.14.0.apk`](Slot17-Balk-1.14.0.apk) | Dezelfde app, klaar om te installeren |
| `shared/parity/` | Testgegevens voor de Android-app |
| `deploy/` | systemd-service, udev-regels en blacklist voor de tv-driver |
| `config.example.toml` | Voorbeeldconfiguratie met uitleg per instelling |
| `tests/`, `benches/` | Tests en snelheidsmetingen |
| `PLAN.md` | Het oorspronkelijke ontwerpplan; de code wijkt daar op punten van af |

**De detector in het kort**

- **Werkt zelfstandig.** De detector heeft geen server of internet nodig en stuurt niets naar de cloud.
- **Zuinig.** De signaalverwerking gebruikt `f32` en reserveert geen geheugen in de binnenste lus. Ontvanger en verwerking draaien op eigen threads.
- **Controles tegen valse meldingen.** Onder meer modulatiecoherentie, een verplichte controle van 3 extra symbolen bij `NUB`-patronen en onderdrukking van de storing op 384,0 MHz.
- **Standby-radio's.** Radio's die aanstaan maar niet praten, zenden korte pulsen in een ritme van 4,08 seconden. Die worden apart getoond, vanaf 10 dB.
- **Automatische kalibratie.** De frequentieafwijking van de ontvanger wordt tijdens het rijden geleerd en bewaard.

## Benodigdheden

- **Computer:** Raspberry Pi 4, Raspberry Pi Zero 2 W of Orange Pi 3, met een 64-bit Linux
- **Ontvanger**, een van deze twee:

| Ontvanger | Bereik | Kanalen |
|---|---|---|
| Airspy Mini (6 MS/s) | 380,0–385,0 MHz | alle 200 |
| Nooelec RTL-SDR v5 (2,56 MS/s) | 2,5 MHz naar keuze | 100 |

- **Antenne** geschikt voor ongeveer 380–385 MHz
- **Telefoon** met Android 8 of nieuwer, voor het balkje
- Optioneel: twee leds en een actieve pieper

## Installeren op de Pi

Je kunt op de Pi zelf bouwen, zoals hieronder. Voor een Pi Zero 2 W is [bouwen op een pc](#cross-compilen-op-een-pc) handiger.

**1. Installeer de benodigde pakketten**

```bash
sudo apt update
sudo apt install -y git build-essential pkg-config libclang-dev libdbus-1-dev bluez rfkill \
    libsoapysdr-dev soapysdr-tools soapysdr-module-rtlsdr soapysdr-module-airspy gpiod
```

Installeer ook [Rust](https://rustup.rs) (1.75 of nieuwer).

**2. Haal de code op en bouw**

```bash
git clone https://github.com/pascal2313/Slot17-rust.git
cd Slot17-rust
cargo build --release --features soapy,gpio,ble
```

**3. Stel de rechten voor USB en GPIO in**

```bash
sudo cp deploy/slot17-blacklist-dvb.conf /etc/modprobe.d/
sudo cp deploy/99-slot17-sdr-gpio.rules /etc/udev/rules.d/
sudo groupadd -f gpio && sudo groupadd -f plugdev
sudo usermod -aG plugdev,gpio $USER
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**4. Installeer het programma en de configuratie**

```bash
sudo cp target/release/slot17-rust /usr/local/bin/
sudo mkdir -p /etc/slot17-rust
sudo cp config.example.toml /etc/slot17-rust/config.toml
sudo nano /etc/slot17-rust/config.toml
```

Zet in elk geval `driver` op `"airspy"` of `"rtlsdr"`. In het voorbeeld staat `"file"`, en dan leest het programma een bestand in plaats van je ontvanger. Zie [Instellen](#instellen).

**5. Stel Bluetooth in**

Zet dit in `/etc/bluetooth/main.conf`. `Client = false` voorkomt onnodige koppelvensters op je telefoon.

```ini
[Policy]
AutoEnable=true

[GATT]
Client = false
```

```bash
sudo rfkill unblock bluetooth && sudo systemctl restart bluetooth
```

**6. Start de service**

Heet je gebruiker geen `pi`? Pas dan eerst `User=` aan in `deploy/slot17-rust.service`.

```bash
sudo cp deploy/slot17-rust.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now slot17-rust.service
sudo journalctl -u slot17-rust.service -f
```

## De app met het balkje

Het balkje zweeft aan de rand van je scherm, boven op elke andere app. Je kunt dus gewoon je navigatie gebruiken en ziet toch of er een signaal is. Het is geen onderdeel van een navigatie-app en werkt ook zonder.

### Installeren

1. Download [`Slot17-Balk-1.14.0.apk`](Slot17-Balk-1.14.0.apk) op je telefoon en open het bestand.
2. Sta toe dat je apps uit deze bron installeert als Android daarom vraagt.

**Staat de originele Slot17-app al op je telefoon?** Verwijder die eerst. Beide apps hebben dezelfde interne naam (`nl.slot17.app`) maar een andere handtekening, en dan weigert Android de installatie. Je instellingen in de oude app gaan daarbij verloren.

### Koppelen met de Pi

Koppel in de app, **niet** in het Bluetooth-menu van Android.

1. Vraag op de Pi de koppelcode van 27 tekens op, nadat de service een keer is gestart:
   ```bash
   sudo cat /var/lib/slot17-rust/bluetooth_code.txt
   ```
2. Zet Bluetooth en Locatie aan op je telefoon en blijf in de buurt van de Pi.
3. Open in de app de instellingen en ga naar **Bluetooth to the car computer**.
4. Vul de code in bij **Code from the car computer** en tik op **Use the code**.

Een hotspot of server is niet nodig. Je telefoon houdt gewoon zijn eigen internet.

### Het balkje links zetten

Ga in de instellingen naar **Screen edge bar (over Waze)**:

| Instelling | Wat het doet |
|---|---|
| **Allow Slot17 over Waze / other apps** | Geeft toestemming om over andere apps te tekenen; zonder die toestemming zie je geen balkje |
| **Show LED bar on screen edge** | Zet het balkje aan of uit |
| **Only while car computer is live** | Toont het balkje alleen bij verbinding met de Pi |
| **Screen side** | Kies **Left edge** voor links; standaard staat het rechts |
| **Bar width** | Normaal, met het aantal dB eronder, of extra smal |

Je kunt het balkje ook omhoog, omlaag of naar de andere kant slepen. Dubbeltik erop om de app te openen.

### Wat je ziet

**Stip bovenaan**

| Kleur | Betekenis |
|---|---|
| Groen | Verbonden, alles werkt |
| Geel | Waarschuwing, stille ontvanger of geluid gedempt |
| Rood | Er is een probleem; open de app |
| Grijs | Geen verbinding met de Pi |

**De 10 segmenten.** Hoe meer er branden, hoe sterker het signaal.

| Kleur | Betekenis |
|---|---|
| Grijsblauw | Zwak signaal |
| Geel | Matig signaal |
| Rood | Sterk signaal |
| Violet | Radio op standby: staat aan, maar praat niet |

Een dikke witte rand betekent een zeer sterk signaal. Een blauwe rand betekent een kanaal voor luchtvaartuigen. De grenzen tussen de kleuren kun je in de app aanpassen.

### Goed om te weten

- **Updates:** de updatefunctie in de app verwijst naar het originele project. Die versie heeft een andere handtekening en installeert dus niet over deze app heen. Haal nieuwe versies hier op.
- **Internet:** de app kan ook met een Slot17-server werken, maar met deze detector is dat niet nodig. Supportpakketten in de app gaan naar het team van het originele project, niet naar deze repository.

## Instellen

Alle instellingen staan in `/etc/slot17-rust/config.toml`, met uitleg in [`config.example.toml`](config.example.toml). Herstart de service na een wijziging.

### Airspy Mini

```toml
[sdr]
driver = "airspy"
center_freq_hz = 382_500_000   # hele band: 380,0-385,0 MHz
sample_rate_hz = 6_000_000
airspy_lna_gain = 12
airspy_mixer_gain = 12
airspy_vga_gain = 12
bias_tee = false
```

> De Airspy Mini kan vastlopen als hij steeds opnieuw wordt geopend. Daarom start de service na een fout **niet** vanzelf opnieuw (`Restart=no`). Laat dat zo.

### Nooelec RTL-SDR v5

```toml
[sdr]
driver = "rtlsdr"
center_freq_hz = 381_250_000   # 380,0-382,5 MHz; gebruik 383_750_000 voor 382,5-385,0 MHz
sample_rate_hz = 2_560_000
rtlsdr_gain_db = 29.7
bias_tee = false               # laat uit bij een passieve antenne
```

### Gevoeligheid en drukke gebieden

```toml
[dsp]
threshold_db = 8.0                # 6 = gevoeliger, 10 = strenger (drukke stad)
max_candidates_per_window = 200   # hele band
max_bursts_per_candidate = 16
confirm_budget_s = 0.18           # maximale rekentijd per venster van 250 ms
```

Heb je nog een oude configuratie met `8` en `6` bij de twee `max_`-regels? Zet die dan op `200` en `16`, anders worden in drukke gebieden kanalen overgeslagen.

### Opties op de opdrachtregel

| Optie | Wat het doet |
|---|---|
| `-c`, `--config <bestand>` | Configuratiebestand |
| `--driver <file\|rtlsdr\|airspy>` | Kies de ontvanger |
| `-i`, `--input <bestand>` | Speel een opname af (`.iq`, `.c64` of `.u8`) |
| `--center-freq-hz`, `--sample-rate-hz` | Andere frequentie of samplesnelheid |
| `--threshold-db <dB>` | Andere detectiedrempel |
| `--bind <adres:poort>` | Ander adres voor de webpagina |
| `--no-web`, `--no-ble`, `--no-log` | Zet de webpagina, Bluetooth of het logboek uit |
| `--log-dir <map>` | Andere map voor het logboek |
| `--show-ble-code` | Toon de koppelcode en stop |

## Leds en pieper

Zet `enabled = true` onder `[gpio]`. De nummers hieronder zijn die uit de voorbeeldconfiguratie.

| Onderdeel | Lijn | Gedrag |
|---|---|---|
| Statusled | 17 | Korte puls elke 2 s: luistert. Snelle dubbele flits: gemiste samples of oversturing. Uit: gestopt |
| Burstled | 27 | Knippert sneller bij een sterker signaal (onder 20 dB, 20–35 dB, vanaf 35 dB) |
| Pieper (`buzzer_line`) | 22 | Enkele piep vanaf 18 dB, dubbele piep vanaf 35 dB |

De pieper staat standaard uit: haal het `#` voor `buzzer_line` weg. Sluit hem aan via een transistor of MOSFET, niet rechtstreeks op de pin. Op een Orange Pi vind je de juiste chip en lijnnummers met `gpioinfo`.

## Lokale webpagina

Open `http://<ip-van-de-pi>:5732/` voor de status van de detector, ontvanger, temperatuur, Bluetooth en het logboek. Je kunt er ook de drempel aanpassen, de pieper dempen en een testmelding geven.

- **Beveiliging:** standaard is er geen sleutel, en dan kan iedereen op hetzelfde netwerk erbij. Stel onder `[web]` een `viewer_key` in en open de pagina één keer met `/?key=JOUW_SLEUTEL`.
- **Uitzetten:** met `enabled = false` onder `[web]`. Bluetooth en de leds blijven werken.
- **Skipped / partly checked** hoort in een rustig gebied op `0 / 0` te staan. Loopt het op, dan komt de Pi rekentijd tekort.

Het balkje en de app gebruiken deze pagina niet; die werken via Bluetooth.

## Opnames maken

Met de recorder bewaar je het ruwe signaal rond een moment, om later na te gaan of er iets is gemist. Hij staat standaard uit. Zet `enabled = true` onder `[recorder]`.

De knoppen op de webpagina of een markering in de app bewaren standaard 30 seconden ervoor en 10 seconden erna. Het geheugengebruik is hoog: 24 MB per seconde bij 6 MS/s, dus ongeveer 1,4 GB bij `ring_s = 60`. Gebruik op een bord met 1 GB bijvoorbeeld `ring_s = 8`, en verlaag `pre_s` dan ook.

Opnames kunnen gevoelige gegevens bevatten. Zet ze niet in een openbare repository.

## Bouwen en testen

### Zonder ontvanger (Windows, macOS of Linux)

Op Linux heb je hiervoor ook `pkg-config` en `libdbus-1-dev` nodig.

```bash
cargo test
cargo bench --bench dsp_bench
cargo run --release -- --input pad/naar/opname.iq
```

### Cross-compilen op een pc

Voor een Pi of Orange Pi, met [cross](https://github.com/cross-rs/cross) en Docker:

```bash
cargo install cross --git https://github.com/cross-rs/cross
cross build --release --target aarch64-unknown-linux-gnu --features soapy,gpio,ble
```

Kopieer `target/aarch64-unknown-linux-gnu/release/slot17-rust` naar `/usr/local/bin/` op de Pi. Daar heb je geen Rust nodig, wel deze pakketten:

```bash
sudo apt install -y bluez rfkill libsoapysdr0.8 soapysdr-module-rtlsdr soapysdr-module-airspy gpiod
```

De bestanden uit `deploy/` en `config.example.toml` heb je op de Pi ook nodig. Volg daarna de installatie vanaf stap 3.

### De Android-app

Met JDK 17 of nieuwer en de Android SDK:

```bash
cd android
./gradlew :core:test :app:assembleDebug
```

Op Windows gebruik je `gradlew.bat`. De APK komt in `android/app/build/outputs/apk/debug/`.

Voor een ondertekende release bouw je `:app:assembleRelease` met deze omgevingsvariabelen: `SLOT17_KEYSTORE_PATH`, `SLOT17_KEYSTORE_PASSWORD`, `SLOT17_KEY_ALIAS` en `SLOT17_KEY_PASSWORD`. Zet de sleutel en het wachtwoord nooit in Git.

## Problemen oplossen

| Probleem | Controleer |
|---|---|
| Geen balkje | Toestemming om over andere apps te tekenen, en of de app verbinding heeft. Zet **Only while car computer is live** uit om te testen |
| Balkje staat rechts | Kies **Left edge** bij **Screen side**, of sleep het naar links |
| App installeert niet | Verwijder eerst de originele Slot17-app |
| Telefoon vindt de Pi niet | Bluetooth en Locatie aan op de telefoon; op de Pi `rfkill list` en `systemctl status bluetooth` |
| RTL-SDR wordt niet gevonden | Is de blacklist uit stap 3 geïnstalleerd? Herstart daarna de Pi |
| Service stopt | `sudo journalctl -u slot17-rust.service -n 50` |

## Herkomst en licentie

Dit is een fork en bewerking van [Slot17](https://github.com/efeorman/Slot17) van efeorman. De detector is herschreven in Rust. De Android-app is de originele app met het balkje als toevoeging.

Required Notice: Copyright 2026 efeorman (https://github.com/efeorman)

Licentie: [PolyForm Noncommercial 1.0.0](https://polyformproject.org/licenses/noncommercial/1.0.0), zie [LICENSE](LICENSE). Alleen niet-commercieel gebruik is toegestaan.
