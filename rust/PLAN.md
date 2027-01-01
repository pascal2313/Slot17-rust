# Slot17-Rust — Architectuur & Implementatieplan (`PLAN.md`)

Lichtgewicht, receive-only TETRA uplink burst-detector (op basis van publieke ETSI EN 300 392-2 trainingspatronen) in **Rust**, ontworpen om met minimale CPU- en RAM-footprint te draaien op een **Raspberry Pi Zero 2 W**, **Orange Pi 3** en **Raspberry Pi 4**.

> **Harde randvoorwaarden (overgenomen uit `Slot17-main` + 100% Standalone eis):**
> 1. **Strikt receive-only & eerlijke rapportage:** Alleen herkenning van publieke ETSI trainingssequenties (`CUB`, `NUB1`, `NUB2`). Geen inhoudsdecodering, geen decryptie, geen uitspraken over identiteit/afstand/richting.
> 2. **100% Lokaal & Standalone (géén externe servers/cloud):** Geen VPS-relay, geen Pushover, geen enkel uitgaand netwerkverkeer. Het systeem draait volledig zelfstandig in de auto met fysieke **LEDs én/of piezo-piepjes** via GPIO, en verbindt **direct via Bluetooth Low Energy (BLE) zonder Wi-Fi hotspot** (én optioneel via lokale Wi-Fi HTTP/SSE/WebSocket) met je telefoon (originele Slot17-app + toekomstige Android Waze-overlay).
> 3. **Één receiver-sessie per processtart:** Airspy Mini USB-firmware kan vastlopen bij herhaald openen/sluiten of `airspy_close()` races. De SDR wordt éénmaal geopend en nooit automatisch herstart (`Restart=no` in `systemd`).
> 4. **Monotone klokken:** Alle duur-, leeftijd- en window-berekeningen gebruiken `std::time::Instant` (Pi heeft geen RTC bij cold boot).
> 5. **Real-time DSP-discipline:** Strikt `f32` (en `i16`/`u8` aan de SDR-rand), **nul heap-allocaties** in de DSP hot loop, lock-free SPSC ringbuffers tussen OS-threads, en NEON-vriendelijke data-layouts.

---

## 1. Belangrijkste bevindingen uit `Slot17-main`

Uit analyse van de originele Python/Swift/Kotlin codebase komen vier cruciale ontwerpfeiten naar voren:

1. **Enkele RTL-SDR v5 vs. Airspy Mini (5 MHz TETRA-band):**
   - De TETRA uplink-band (`380.0–385.0 MHz`, center `382.5 MHz`) bevat **200 kanalen van 25 kHz** (`380.0125 + n * 0.025 MHz`).
   - De **Airspy Mini** pakt op `6.0 MS/s` (`int16` IQ) de volledige `5.0 MHz` (alle 200 kanalen) in één keer.
   - `Slot17-main` eiste voor RTL-SDR **verplicht 2 sticks** (`rtlsdr2` op `381.25` en `383.75 MHz`), omdat één RTL2832U maximaal `2.56 MS/s` stabiel levert. In **Slot17-Rust** maken we het aantal kanalen dynamisch op basis van de sample-rate van de bron: jouw huidige **enkele Nooelec RTL-SDR v5** werkt direct op `2.56 MS/s` (100 kanalen / `2.5 MHz` rond een vrij instelbare center-frequentie, bijv. `381.25 MHz`), en zodra je overstapt op de **Airspy Mini** (`6.0 MS/s` op `382.5 MHz`) schaalt exact dezelfde pipeline automatisch naar alle 200 kanalen.
2. **Waarom Python te zwaar was voor Pi Zero 2 W — en waar Rust het verschil maakt:**
   - Python/NumPy (`p0/channelize.py`, `p0/examine.py`, `p0/phy.py`) sloot de Pi Zero 2 W en Pi 3 expliciet uit: elke `250 ms` werd een `15 MB` `complex64` window gealloceerd, ~980× een 1920-punts FFT gedraaid, volledige rijen gesorteerd voor het 25e percentiel (`np.percentile`), en per kandidaat `6M -> 750k -> 75k -> 144k` polyphase resampling + 3 diagnostische Welch-FFT's uitgevoerd.
   - In Rust streamen we vaste micro-blokken (`2 × 1920 = 3840` samples = `0.64 ms` bij 6 MS/s) rechtstreeks uit L1-cache zonder grote window-kopieën, fuseren we `i16/u8 -> f32` + PPM-mixer + Hann-window in één SIMD-loop, gebruiken we $O(N)$ `select_nth_unstable_by` voor de P25 ruisvloer, vouwen we het 65-tap RRC ($\alpha = 0.35$) filter direct in een 2-traps polyphase decimator naar `144 kHz` (`8 sps`), en vervangen we per-symbool `atan2f` in de $\pi/4$-DQPSK correlator door exacte kwadrant-algebra (`w.re < w.im.abs()`).
   - **Alle false-match barrières blijven 100% behouden:** modulatie-coherentie `C_mod >= 0.15`, `CUB`/`NUB1`/`NUB2` drempels, verplichte **3-symbool `NUB_TAIL` check** (`< 1 : 113.000` false-match ratio), coherent fallback over 21 frequentie-offsets (`±1500 Hz`), `384.0 MHz` klok-spur filter, `4.6 kHz` bezettingsgraad-check en breedband-impuls coïncidentie-detectie.
3. **Originele Slot17-app protocol (SSE + HTTP i.p.v. WebSocket):**
   - De originele iOS- en Android-apps (`Protocol.swift` / `ServerClient.kt`) en `display/page.html` gebruiken **HTTP REST + Server-Sent Events (SSE)** op poort `5732` (`GET /api/state` elke 10s voor klok-offset bracketing + `GET /api/stream` SSE met strikt stijgende `server_mono_s` en `Cookie: s17=<viewer_key>`).
   - Door in `axum` zowel deze lichte SSE/REST endpoints als een nieuwe WebSocket stream (`GET /ws/overlay`) op dezelfde interne broadcast-bus aan te sluiten, werkt **zowel de originele Slot17-app** als jouw toekomstige **Android Waze-overlay** zonder extra overhead.

---

## 2. Voorgestelde Repository- & Mappenstructuur

We kiezen voor één strakke Cargo-package (`lib.rs` + `main.rs`) met strikt gescheiden top-level modules en Cargo feature-flags. Dit geeft volledige Link-Time Optimization (`lto = "fat"`) over de grens tussen SDR, ringbuffer en DSP, voorkomt boilerplate-glue tussen mini-crates, en compileert/test zonder C-dependencies op Windows/macOS voordat je cross-compileert naar ARM64 Linux.

```text
slot17-rust/
├── Cargo.toml
├── Cross.toml                   # Cross-compile config voor aarch64-unknown-linux-gnu
├── config.example.toml          # Voorbeeldconfiguratie (File, RTL-SDR v5, Airspy Mini, GPIO, Web)
├── PLAN.md
├── benches/
│   └── dsp_bench.rs             # Criterion benchmarks (channelizer, DDC+RRC, correlator)
├── deploy/
│   ├── slot17-rust.service      # Hardened systemd unit (Restart=no, plugdev, gpio, Nice=-5)
│   └── 99-slot17-sdr.rules      # Optionele udev referentie voor USB SDR + gpiochip rechten
├── web_static/
│   ├── index.html               # Minimale embedded status/log/config UI (vanilla HTML/CSS/JS)
│   └── app.js
├── src/
│   ├── main.rs                  # CLI entrypoint, thread-spawning & graceful shutdown
│   ├── lib.rs                   # Publieke module-exports voor tests & criterion benchmarks
│   ├── config/
│   │   └── mod.rs               # Sterk getypeerde TOML + CLI config & validatie
│   ├── sdr/
│   │   ├── mod.rs               # SdrSource trait, IqFormat (Cu8, Cs16, Cf32), SdrBlock
│   │   ├── file.rs              # Offline IQ-lezer (.iq int16, .c64 f32 + Slot17 .json sidecar, .u8)
│   │   └── soapy.rs             # Feature-flagged SoapySDR backend (RTL-SDR v5 & Airspy Mini)
│   ├── dsp/
│   │   ├── mod.rs               # Pre-allocated DspPipeline orchestrator (0 allocs in hot loop)
│   │   ├── channelizer.rs       # Block-FFT channelizer (f32, Hann, PPM-shift, P25 ruisvloer)
│   │   ├── ddc.rs               # Kandidaat-extractie: NCO mixer + polyphase FIR + RRC -> 144 kHz
│   │   ├── tetra.rs             # ETSI CUB/NUB1/NUB2 tabellen, pi/4-DQPSK & NUB_TAIL patronen
│   │   ├── correlator.rs        # NEON-vriendelijke diff + coherent correlator (kwadrant-algebra)
│   │   └── tracker.rs           # 250ms+64ms window dedup, spur/impulse gates & TDMA call_like
│   ├── gpio/
│   │   ├── mod.rs               # GpioController trait + patroon-state-machine (status & RSSI-blink)
│   │   ├── linux_cdev.rs        # Linux /dev/gpiochip* implementatie via gpiocdev
│   │   └── noop.rs              # Fallback/mock voor non-Linux dev & headless modus
│   └── web/
│       ├── mod.rs               # Axum router, Cookie s17 auth & embedded static files
│       ├── slot17_compat.rs     # Originele Slot17-app REST + SSE (/api/state, /api/stream, /api/op)
│       └── ws_overlay.rs        # Simpele JSON WebSocket stream (/ws/overlay) voor Waze-overlay
└── tests/
    ├── synthetic_tetra.rs       # Rust-port van tetra_gen.py + SNR/false-match regressietests
    └── fixture_compat.rs        # Validatie op originele Slot17 .c64 test-fixtures
```

### Thread- & Dataflow-architectuur

```text
[SDR OS-Thread]  --(rtrb SPSC: vaste Cs16/Cf32 chunks, 0 alloc)-->  [DSP OS-Thread (Nice -5)]
 (Soapy / File)                                                      (f32 FFT -> DDC -> Correlator)
                                                                               │
                       ┌───────────────────────────┬───────────────────────────┘
                       ▼ (crossbeam/atomic cmd)    ▼ (tokio::sync::broadcast / watch)
               [GPIO Timer Thread]          [Tokio 1-Thread Runtime: Axum]
               (/dev/gpiochip* LEDs)         ├── Embedded Web UI (/)
                                             ├── Slot17 App Compat (/api/state, /api/stream SSE)
                                             └── Waze Overlay Stream (/ws/overlay WebSocket)
```

*De SDR-reader en DSP-worker draaien op dedicated native OS-threads (`std::thread`) buiten Tokio, zodat webverkeer of JSON-serialisatie **nooit** jitter of dropped USB-samples veroorzaakt.*

---

## 3. Crate-keuzes & Motivatie

| Onderdeel | Crate(s) | Waarom deze keuze? |
|---|---|---|
| **Lock-free Ringbuffer** | `rtrb` | Wait-free SPSC ringbuffer met `read_chunk`/`write_chunk` slice-toegang: maakt batch-verwerking van `3840` samples direct uit de buffer mogelijk zonder tussentijdse kopieën of mutexes. |
| **FFT & Complexe getallen** | `rustfft`, `num-complex` | Pure Rust `f32` FFT met expliciete `process_with_scratch(&mut buf, &mut scratch)` API (gegarandeerd **0 heap-allocaties** in de loop) en ARM64 NEON optimalisaties voor samengestelde lengtes zoals `1920` ($2^7 \times 3 \times 5$) en `1024`. |
| **SDR Hardware** | `soapysdr` *(feature `soapy`)* | Uniforme abstractie over `SoapyRTLSDR` (Nooelec RTL-SDR v5) en `SoapyAirspy` (Airspy Mini) met native `Complex<i16>` (`CS16`) streaming zonder tussentijdse `f64`-conversies. Achter een Cargo-feature zodat offline builds en Windows-tests geen C-headers nodig hebben. |
| **GPIO (Pi & Orange Pi)** | `gpiocdev` *(Linux-only, feature `gpio`)* | Gebruikt de standaard Linux GPIO character device v2 ABI (`/dev/gpiochip*`) i.p.v. Pi-specifieke `/dev/gpiomem` libraries (`rppal`). Werkt daardoor ongewijzigd op zowel Broadcom (Pi 4 / Pi Zero 2 W) als Allwinner H6 (Orange Pi 3). |
| **Web, SSE & WebSocket** | `axum`, `tokio` *(single-thread `current_thread` of 1 worker)* | Lichtgewicht, robuust en ingebouwde ondersteuning voor zowel SSE (`axum::response::Sse` voor de originele Slot17-app) als WebSockets (`axum::extract::ws` voor de Waze-overlay). Statische UI wordt via `include_str!` / `include_bytes!` direct in de binary gebakken (geen extra frontend-buildstap of externe bestanden). |
| **Config & CLI** | `serde`, `serde_json`, `toml`, `clap` | Overzichtelijke `config.toml` met CLI-overrides (`--source file|rtlsdr|airspy`, `--input pad.iq`, `--center-freq`, `--gain`). JSON-serialisatie gebeurt uitsluitend op de web-thread bij daadwerkelijke updates. |
| **Systeemtelemetrie** | Direct `/proc/stat`, `/proc/meminfo`, `/sys/class/thermal` | Geen zware `sysinfo` crate nodig: ~40 regels Linux `/proc`-parsing elke 5 seconden leest exact het CPU-% van ons proces, CPU-temperatuur en vrij RAM met vrijwel nul overhead. |
| **Logging & Benchmarks** | `tracing`, `tracing-subscriber`, `criterion` | Minimale logging-overhead en reproduceerbare throughput/latency benchmarks voor elke DSP-stap. |

---

## 4. Fasering (`PLAN.md` Roadmap)

### Fase 1: Offline IQ-input + `f32` TETRA-DSP + Unit Tests + Benchmarks
**Doel:** Een 100% werkende, geteste en gebenchmarkte TETRA-detectie-engine die volledig offline (ook op Windows) draait zonder C-dependencies.
- Implementeer `config` (`config.toml` + `clap` CLI) en `SdrSource` trait met `FileSource` (ondersteuning voor Slot17 `.iq` `int16_iq_le`, `.c64` `complex64_le` + `.json` sidecar metadata, en ruwe `.u8` RTL-SDR captures).
- Bouw de pre-allocated `DspPipeline` (`f32`, zero-alloc):
  - **Stage 1 (`channelizer.rs`):** Streaming block-FFT (`1920`-pt @ `6.0 MS/s` voor 200 kanalen; `1024`-pt @ `2.56 MS/s` voor 100 kanalen), gefuseerde sample-conversie + PPM-correctie + Hann-window, $O(N)$ P25 ruisvloer, bezettingsgraad-gate (`>= 4.6 kHz`) en `384.0 MHz` spur-masker.
  - **Stage 2 (`ddc.rs`):** Gefuseerde NCO-mixer + 2-traps `f32` polyphase FIR + 65-tap RRC ($\alpha = 0.35$) naar `144 kHz` (`8 sps`), alléén voor actieve kandidaat-intervallen.
  - **Stage 3 (`tetra.rs` & `correlator.rs`):** ETSI `CUB` (15 sym), `NUB1` (11 sym) en `NUB2` (11 sym) differentiële $\pi/4$-DQPSK correlator over 8 timing-fases met takloze kwadrant-checks, `C_mod` pre-gate, verplichte 3-symbool `NUB_TAIL` verificatie en 21-frequentie coherent fallback.
  - **Stage 4 (`tracker.rs`):** `250 ms` + `64 ms` overlap window-deduplicatie, breedband-impuls coïncidentie-filter en TDMA `call_like` patroonherkenning.
- **Tests:**
  - Synthetische `f32` TETRA burst-generator in Rust (port van `p0/tetra_gen.py`) voor gevoeligheidstests over verschillende SNR-niveaus en frequentie-offsets.
  - False-match controle op pure AWGN-ruis, ongetrainde $\pi/4$-DQPSK bursts (incl. originele `tests/fixtures/random-nub-7130.c64` regressietest uit `Slot17-main`) en tijd-omgekeerde signalen.
- **Benchmarks (`criterion`):** Meet doorvoersnelheid (in `MS/s` en `% real-time budget`) van channelizer, DDC+RRC en correlator en controleer via assembly/profiling dat LLVM vectoriseert en dat er 0 allocaties plaatsvinden na `DspPipeline::new()`.

### Fase 2: Live SDR-ondersteuning (Nooelec RTL-SDR v5 & Airspy Mini)
**Doel:** Stabiele, drop-vrije live RF-inname via dezelfde `rtrb` SPSC ringbuffer.
- Implementeer `SoapySdrSource` (`src/sdr/soapy.rs` onder `--features soapy`) voor zowel `driver=rtlsdr` (Nooelec RTL-SDR v5, `2.56 MS/s`, handmatige gain, AGC uit, optionele bias-T & PPM) als `driver=airspy` (Airspy Mini, `6.0 MS/s`, `lna`/`mixer`/`vga` gains, packing uit, bias-T).
- Neem de **Airspy Mini sessie-beveiliging** over: sysfs USB-aanwezigheidscheck vóór openen, één sessie per processtart, `set_frequency` tijdens/na stream-setup waar nodig, en veilige shutdown zonder USB-wedging.
- Voeg ADC-clipping/saturatie-detectie, USB sample-drop detectie (met `60s` startup-grace) en automatische window-discard bij een discontinuïteit toe.

### Fase 3: Standalone GPIO (LEDs + Piezo-piepjes) + Lokale Axum Web-UI & Telefoon-API's
**Doel:** 100% zelfstandige lokale meldingen (fysiek én op je telefoon) zonder enige externe server of cloud-afhankelijkheid.
- **GPIO (`src/gpio/`):**
  - Configureerbare `gpiochip` (bijv. `/dev/gpiochip0`) en lijnnummers in `config.toml` voor Raspberry Pi én Orange Pi.
  - **Status-LED:** Uit = gestopt, langzaam pulseren/heartbeat = SDR luistert gezond, snel dubbel-knipperen = fout/sample-drops/clipping.
  - **Burst-LED:** Direct aan bij bevestigde TETRA-match met knipperfrequentie / hold-tijd geschaald op signaalsterkte (`snr_db`: bijv. `10–20 dB` = 2 Hz blink, `20–35 dB` = 6 Hz blink, `>= 35 dB` = strak aan / snelle strobe).
  - **Optionele Piezo-Buzzer (`buzzer_line`):** Voor 100% standalone gebruik zonder scherm of telefoon — korte lokale piep-patronen bij detecties boven `buzzer_min_snr_db` met cooldown zodat hij niet blijft loeien.
- **Lokale Web & Telefoon-API's (`src/web/` op `axum`, optioneel uit te zetten via `web.enabled = false`):**
  - **Minimale embedded Web-UI (`/`):** Compact single-page dashboard (`< 25 KB` vanilla HTML/CSS/JS, dark mode) met live ontvangerstatus, ruisvloer, CPU-% / temp / RAM, actieve kanalen, scrollende detectielog en veilige runtime-configuratie.
  - **Originele Slot17-app compatibiliteitslaag:** `GET /api/state`, `GET /api/stream` (SSE met strikt monotone `server_mono_s` en 2s keepalive), `POST /api/command` (`stop`), `POST /api/op` (`mark`, `doctor`, `logs`), `GET /api/config`, `GET /healthz` en `Cookie: s17=<viewer_key>` authenticatie.
  - **Waze-overlay WebSocket (`GET /ws/overlay`):** Lichtgewicht JSON push-stream voor je toekomstige Android-overlay:
    ```json
    {
      "type": "detection",
      "detected": true,
      "channel": 112,
      "freq_mhz": 382.8125,
      "snr_db": 26.4,
      "rssi_dbfs": -38.2,
      "training": "nub1",
      "call_like": true,
      "timestamp_ms": 1765649500123
    }
    ```
    *(inclusief periodieke `{"type": "heartbeat", "detected": false, ...}` en automatische decay zodat de overlay-LEDs op Android weten dat de verbinding leeft en netjes uitdoven).*

### Fase 4: ARM64 Cross-Compile (`aarch64-unknown-linux-gnu`) & `systemd` Deployment
**Doel:** Kant-en-klare, robuuste installatie voor in de auto op Pi 4, Pi Zero 2 W en Orange Pi 3.
- Configureer `Cross.toml` en Cargo release-profiel (`opt-level = 3`, `lto = "fat"`, `codegen-units = 1`, `strip = true`, `RUSTFLAGS="-C target-cpu=cortex-a53"` — optimaal voor zowel Pi Zero 2 W, Orange Pi 3 als compatibel met Pi 4 Cortex-A72) inclusief linken tegen ARM64 `libsoapysdr-dev`.
- Schrijf `deploy/slot17-rust.service`:
  - Draait onbevoorrecht onder eigen user met `SupplementaryGroups=plugdev gpio`.
  - `Restart=no` (beschermt Airspy Mini tegen USB-hang loops), `Nice=-5` (prioriteit voor USB/DSP boven achtergrondtaken), `RuntimeDirectory=slot17`, en minimale SD-kaart writes (`tmpfs` runtime status).
- Voeg een kort `README.md` deploy-stappenplan toe (benodigde `apt` pakketten `libsoapysdr0.8`, `soapysdr-module-rtlsdr`, `soapysdr-module-airspy`, DVB-T kernel driver blacklist voor RTL-SDR v5, en testprocedure op Pi 4 -> Pi Zero 2 W).
