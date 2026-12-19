<p align="center">
  <img src="assets/overture.png" alt="Endüstriyel ESP32-S3 IoT Kontrol Kartı — 4 Katmanlı KiCad 10 DIN-Ray Donanım" width="100%" />
</p>

<p align="center">
  <a href="manufacturing/esp32s3_industrial_iot_schematic.pdf">Şematik (PDF)</a>
  &nbsp;·&nbsp;
  <a href="mechanical/din_rail_enclosure_4mod.step">3B Kutu (STEP)</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/gerbers">Gerber &amp; Delik</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/esp32s3_industrial_iot_bom.csv">BOM</a>
  &nbsp;·&nbsp;
  <a href="manufacturing/esp32s3_industrial_iot_cpl.csv">CPL</a>
  &nbsp;·&nbsp;
  <a href="README.md">English</a>
</p>

---

**KiCad 10** ve **Build123d** ile uçtan uca tasarlanan endüstriyel **ESP32-S3** saha kontrol kartı — geniş giriş aralıklı **12–24 V** senkron buck güç katını, **3 kVDC** galvanik izoleli **RS485** ve **CAN-Bus** haberleşme hatlarını, **4×** çift yönlü optokuplörlü dijital girişi, **2× 10 A** röle çıkışını, çok kademeli **TVS** darbe/ESD korumasını ve **4 modüllü EN 60715 / EN 43880 DIN-ray** mekanik muhafazasını tek bir mimaride birleştirir. Her sinyal analitik güç hesabından sıfır uyarılı şematiğe, sıfır DRC hatalı dört katmanlı bakır yerleşimden çakışma testli 3B B-Rep kutu modeline kadar eksiksiz doğrulanmıştır.

<img src="assets/tr_I.svg" alt="I — Mimari ve Güç Katı" width="100%" />

Saha panolarındaki besleme hatları nadiren sabit kalır. Giriş katı; `1.5 A` sıfırlanabilir PPTC sigorta (`F1`), çift yönlü `SMBJ33CA` darbe bastırıcı (`D1`) ve `SS36` ters polarite diyotu (`D2`) üzerinden **10.8–30 V DC** (nominal **12–24 V**) gerilim kabul ederek ekranlı `22 µH` Bourns `SRN6045TA` endüktörlü (`L1`) Texas Instruments **`LMR36510ADDA`** (`4.2–65 V`, `400 kHz`) senkron buck regülatörünü besler. İkinci kademede yer alan **`AMS1117-3.3`** LDO (`U2`), anahtarlama gürültüsünü **ESP32-S3-WROOM-1** RF bloğundan izole ederken; yazılım yükleme ve hata ayıklama erişimi **`PRTR5V0U2X`** ESD korumalı USB Type-C portu (`J2`) üzerinden sağlanır.

<p align="center">
  <a href="manufacturing/esp32s3_industrial_iot_schematic.pdf">
    <img src="assets/schematic_overview.png" alt="A2 Altı Bloklu Endüstriyel Şematik" width="100%" />
  </a>
</p>

| Alt Sistem | Topoloji / Yarı İletken | Analitik Boyutlandırma ve Çalışma Zarfları |
| :--- | :--- | :--- |
| **Endüstriyel Giriş** | `F1` (`1.5 A` PPTC) · `D1` (`SMBJ33CA`) · `D2` (`SS36`) | `10.8–30 V DC` sürekli (`600 W` geçici darbe sönümleme, ters polarite korumalı) |
| **5 V Ana Buck Hattı** | `LMR36510ADDA` (`400 kHz`) + `22 µH` `SRN6045TA` | `5.02 V @ 1.0 A` &nbsp;·&nbsp; $\Delta I_L = 0.464\text{ A}_{\text{pp}}$ &nbsp;·&nbsp; `2.11×` $I_{\text{sat}}$ marjı &nbsp;·&nbsp; `5.62 mVpp` ripple |
| **3.3 V RF & Lojik Hattı** | `AMS1117-3.3` + `22 µF` düşük ESR MLCC grubu | `3.30 V @ 0.40 A` &nbsp;·&nbsp; $P_D = 0.78\text{ W}$ &nbsp;·&nbsp; `45 °C` pano ortamında $T_j = 91.8\text{ }^\circ\text{C}$ |
| **Kablosuz & İşlemci** | `ESP32-S3-WROOM-1` + `PRTR5V0U2X` USB-C | Çift çekirdek Xtensa LX7 (`240 MHz`), Wi-Fi / BLE 5, doğal USB-JTAG/CDC, `RESET` & `BOOT` |

<img src="assets/tr_II.svg" alt="II — Galvanik İzolasyon" width="100%" />

Dört bakır katmanın tamamında kesintisiz uzanan üç ayrı bakırsız izolasyon kanalı (`3.6–4.0 mm` genişliğinde), kartı dört bağımsız galvanik bölgeye ayırarak toprak döngülerinin, kontaktör arklarının ve uzun saha kablolarındaki geçici darbelerin mikrodenetleyici çekirdeğine ulaşmasını engeller:

- **3 kVDC İzole RS485 ve CAN-Bus (`U5`, `U6`, `U7`)** &nbsp;·&nbsp; Kart üzerindeki **`CRE1S0505SC`** izole `5 V → +5VP` dönüştürücü izole saha adasını (`GND2`) besler. Bu ada üzerinde asimetrik **`SM712`** TVS (`D5`), `10 Ω` darbe dirençleri, fail-safe kutuplama ve `120 Ω` sonlandırma jumper'ı (`J7`) ile korunan **`ISO3082DW`** RS485 alıcı-vericisi (`J3`) ile **`PESD1CAN`** (`D6`) ve `120 Ω` jumper (`J8`) korumalı **`ISO1050DUB`** yüksek hızlı CAN alıcı-vericisi (`J4`) yer alır.
- **4× Çift Yönlü 12–24 V AC/DC Dijital Giriş (`U8–U11`)** &nbsp;·&nbsp; Anti-paralel LED yapılı dört **`TLP184`** optokuplör (`J5`), kablo değişikliği gerektirmeden hem **PNP (sourcing)** hem **NPN (sinking)** endüstriyel sensörleri kabul eder; her kanal `3.3 kΩ / 0.5 W` `1206` akım sınırlayıcı, arka yüz **`SMBJ36CA`** darbe diyotu (`D7–D10`), durum LED'i (`LD4–LD7`) ve donanımsal `1 kΩ / 100 nF` RC filtre ile donatılmıştır.
- **2× 10 A / 250 VAC Röle Çıkışı (`K1`, `K2`)** &nbsp;·&nbsp; İki adet **`Omron G5Q-1A`** SPST-NO endüstriyel röle (`J6`), `4.0 mm` kaçak akım mesafeli özel izolasyon kanalı üzerinden yüksek akımlı yükleri anahtarlar; **`AO3400A`** MOSFET bobin sürücüleri, `1N4148W` ters EMK diyotları, durum LED'leri (`LD8`, `LD9`) ve **`SMBJ36CA`** kontak ark bastırıcıları (`D13`, `D14`) içerir.

<img src="assets/tr_III.svg" alt="III — Dört Katman Bakır" width="100%" />

**`72.0 × 90.0 mm`** dört katmanlı yığın üzerinde (`123` kılıf, `347` pin, `100` net, `1.111` oktilineer 45° yol segmenti, `218` via) kurgulanan yerleşimde; `5.08 mm` saha klemensleri pano kablo kanallarıyla doğrudan hizalanacak biçimde Kuzey (`J5`, `J6`) ve Güney (`J1`, `J3`, `J4`) kenarlarına yerleştirilmiş, Batı kenarı ise `ESP32-S3-WROOM-1` PCB anteni altında dört katman boyunca tamamen bakırsız bırakılmıştır.

<p align="center">
  <img src="assets/pcb_showcase.png" alt="4 Katmanlı Ön ve Arka 3B Işın İzlemeli PCB Görünümü" width="100%" />
</p>

| Katman / Net Sınıfı | Görev ve Referans Düzlemleri | İz Genişliği / Boşluk Kuralları |
| :--- | :--- | :--- |
| **`F.Cu`** *(Katman 1)* | Yüksek hızlı sinyaller, `USB_DIFF` (`90 Ω` diferansiyel çift), kısa buck anahtarlama halkası | `0.22–1.25 mm` bakır yollar |
| **`In1.Cu`** *(Katman 2)* | Bölünmüş kesintisiz referans düzlemleri: lojik **`GND`** ve izole saha **`GND2`** | `≥ 3.6 mm` bölgeler arası hendek |
| **`In2.Cu`** *(Katman 3)* | Bölünmüş güç düzlemleri: **`+3V3`** (MCU/lojik), **`+5V`** (bobin/LDO), **`+5VP`** (izole hat) | `0.30 mm` bakır dolgu boşluğu |
| **`B.Cu`** *(Katman 4)* | İkincil oktilineer yönlendirme, `GND`/`GND2` dolguları, arka yüz **`SMBJ`** TVS dizisi | `0.35 mm` kart kenarı çekilmesi |
| **Net Sınıfları** | `RELAY_10A` (`1.25 mm` / `0.40 mm`) · `POWER_HV` (`0.60 mm` / `0.30 mm`) · `POWER_5V` (`0.45 mm` / `0.25 mm`) | `0.60 / 0.30 mm` geçiş viaları |

<img src="assets/tr_IV.svg" alt="IV — DIN-Ray Mekaniği" width="100%" />

Kartın yalnızca elektriksel değil mekanik montaj bütünlüğünü de sağlamak amacıyla, **EN 60715** (`35 × 7.5 mm` şapka tipi DIN rayı) ve **EN 43880** (`4 Modül` kademeli pano profili, `76.8 × 99.8 × 49.0 mm` dış zarf) standartlarına tam uyumlu parametrik **Build123d / OpenCASCADE** kutu montajı ([din_rail_enclosure_4mod.py](mechanical/din_rail_enclosure_4mod.py)) geliştirilmiştir. Taban gövdesindeki dört adet `Ø7.2 mm` entegre kolon, KiCad üzerindeki `H1–H4` (`4.5 / 67.5 mm × 14.5 / 75.5 mm`) delikleriyle birebir örtüşür; arka yüzdeki `SMBJ` TVS diyotları için `6.2 mm` alt boşluk bırakır ve kart dört adet **ISO 4762 M3×6** imbus civata ile sabitlenir.

<p align="center">
  <img src="assets/enclosure_showcase.png" alt="4 Modüllü EN 60715 DIN-Ray Kutu ve Çeyrek Kesit Doğrulaması" width="100%" />
</p>

<img src="assets/tr_V.svg" alt="V — Doğrulama ve Üretim" width="100%" />

`manufacturing/` ve `mechanical/` dizinlerindeki tüm üretim çıktıları kaynak betiklerden deterministik olarak üretilmiş, doğrudan **KiCad 10** (`kicad-cli`) ve **OpenCASCADE** (`BRepCheck_Analyzer`) çekirdekleriyle doğrulanmıştır:

| Doğrulama Adımı | Komut / Çekirdek | Sonuç |
| :--- | :--- | :--- |
| **Şematik ERC** | `kicad-cli sch erc --severity-all` | **0 Hata · 0 Uyarı** (`erc_clean = true`) |
| **4 Katmanlı PCB DRC** | `kicad-cli pcb drc --refill-zones --schematic-parity --severity-all` | **0 İhlal · 0 Bağlantısız Pin · 0 Şematik Uyumsuzluğu** |
| **3B B-Rep & Montaj Testi** | OpenCASCADE `BRepCheck_Analyzer` + Çakışma Analizi | **7 / 7 Geçerli Gövde · `0.0 mm³` Çakışma · `0` Serbest Parça** |

```text
.
├── esp32s3_industrial_iot.kicad_pro       # KiCad 10 proje ve net sınıfı kuralları
├── esp32s3_industrial_iot.kicad_sch       # A2 6 bloklu şematik (123 komponent, 0 ERC)
├── esp32s3_industrial_iot.kicad_pcb       # 4 katmanlı 72×90 mm DIN-ray PCB (0 DRC, 0 bağlantısız pin)
├── sym-lib-table / fp-lib-table           # Deterministik KiCad 10 kütüphane tabloları
├── scripts/
│   ├── generate_schematic.py              # Programatik A2 şematik üreticisi
│   └── generate_pcb.py                    # Net sınıfı duyarlı 4 katman yerleşim ve oktilineer yönlendirici
├── manufacturing/
│   ├── esp32s3_industrial_iot_schematic.pdf
│   ├── esp32s3_industrial_iot_bom.csv     # Malzeme listesi (BOM)
│   ├── esp32s3_industrial_iot_cpl.csv     # Dizgi (Pick-and-Place) koordinatları (mm)
│   ├── esp32s3_industrial_iot_pcb.step    # 3B ECAD kart montajı (ISO 10303-21 STEP)
│   ├── pcb_top_3d.png / pcb_bottom_3d.png / pcb_iso_3d.png
│   └── gerbers/                           # RS-274X Gerber paketi (F/In1/In2/B.Cu, Mask, Paste, Silk) + Excellon .drl
└── mechanical/
    ├── din_rail_enclosure_4mod.py         # Parametrik Build123d EN 60715 / EN 43880 4 modül kutu
    ├── din_rail_enclosure_4mod.step       # Çok gövdeli 3B CAD montajı (taban, PCB, kapak, 4× M3×6 vida)
    └── din_rail_enclosure_4mod.stl        # Hızlı prototipleme / 3B baskı mesh çıktısı
```

```bash
# Şematik ERC kontrolü, PCB yeniden üretimi ve tam DRC + şematik eşleşme doğrulaması
python3 scripts/generate_schematic.py
kicad-cli sch erc --severity-all esp32s3_industrial_iot.kicad_sch

python3 scripts/generate_pcb.py
kicad-cli pcb drc --refill-zones --schematic-parity --severity-all esp32s3_industrial_iot.kicad_pcb
```

---

<sub>
  Tasarım ve mühendislik: <b><a href="https://github.com/emirezio">Emir Ghasemi</a></b> &nbsp;·&nbsp; <a href="https://emirezio.github.io/CV/">İnteraktif Özgeçmiş (CV)</a> &nbsp;·&nbsp; <a href="https://www.linkedin.com/in/emir-ghasemi-93b742416/">LinkedIn</a> &nbsp;·&nbsp; <a href="LICENSE">MIT Lisansı</a> altında yayımlanmıştır.
</sub>
