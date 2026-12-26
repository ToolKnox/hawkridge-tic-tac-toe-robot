# Sources for bought-part dimensions and rules

Hawkridge keeps saved copies of these pages with SHA-256 sums (fetched 2026-12-25; files marked O5 are
byte-identical copies of the files saved for an earlier Hawkridge robot). Only bought parts and rules are taken from these; every printed part, the firmware spec and the wiring are our
own. The comparable build in SCOUT.md (reserve R2) was not opened for geometry, code or text. S-ids shared with
O1-O8 keep their numbers. No file from these sources is shipped with the project.

| Id | What we use | Source (page) | File, sha256 (first 12) |
|---|---|---|---|
| S8 | KCD11 mini rocker: cut-out 9-9.1 x 13.7-14 mm (secondary source; O5 copy) | https://grabcad.com/library/rocker-switch-kcd1-11-2pin-15mm-x-10-5mm-1 | kcd1-11-grabcad.html, 8db1e0630a3e |
| S10 | ISO 273 clearance hole M3 3.4 (medium) (O5 copy) | https://kernelcad.com/blog/metric-clearance-holes/ | iso273-kernelcad.html, 42f10bec1159 |
| S11 | M3 heat-set insert pilot hole 4.0 mm (O5 copy) | CNC Kitchen, https://www.cnckitchen.com/blog/are-our-heat-set-insert-datasheets-wrong | cnckitchen-insert-holes.html, 0562c87968f9 |
| S17 | ESP32-S3-DevKitC-1 v1.1: PCB 62.74 x 25.40, header rows 1.27 mm in from the long edges, last pin 8.00 from the USB end, 2 x 22 pins (O5 copies) | Espressif drawings, https://dl.espressif.com/dl/schematics/esp_idf/DXF_ESP32-S3-DevKitC-1_V1.1_20220429.pdf , https://dl.espressif.com/dl/schematics/PCB_ESP32-S3-DevKitC-1_V1.1_20220429.pdf | esp32-s3-devkitc-1-v1.1-dims.pdf, 9d092400db6f ; esp32-s3-devkitc-1-v1.1-pcb.pdf, 3f67160841a5 |
| S17a | DevKitC-1 v1.1: RGB LED on GPIO38; GPIO35-37 used by octal PSRAM; USB, 5V pin and 3V3 pin power are mutually exclusive (hence the diode feed, see wiring) (O5 copy) | https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.1.html | esp32-s3-devkitc-1-user-guide-v1.1.html, 6f286cda1e32 |
| S17b | ESP32-S3: strapping pins GPIO0/3/45/46; ADC1 on GPIO1-10 (GPIO10 = ADC1_CH9); ADC attenuation 3 range 0-2900 mV (O5 copy) | https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf | esp32-s3-datasheet.pdf, 2d5a7cb7fd55 |
| S27 | MG90S micro servo: 13.4 g, A 32.5 (case bottom to spline tip), B 22.8 (length), C 28.4 (to cover top), D 12.4 (width), E 32.1 (over the ears), F 18.5 (ear underside); stall 1.8 kg.cm at 4.8 V (O5 copy) | Tower Pro product page, https://towerpro.com.tw/product/mg90s | mg90s-towerpro.html, dfc5cac65522 |
| S27a | MG90S drawing: ears at 21 mm (so 2.5 mm thick), 35.5 mm to the horn top; 4.8-6.0 V; 1.5 ms = middle, about 2 ms = +90, about 1 ms = -90 (O5 copy) | Tower Pro datasheet copy, https://www.electronicoscaldas.com/datasheet/MG90S_Tower-Pro.pdf (p. 1-2) | mg90s-datasheet.pdf, f9ab7305ef54 |
| S27b | MG90S shaft centre 5.8 mm from the case end (scaled from the datasheet drawing, +-0.5) (O5 copy) | kernelCAD envelope page, https://kernelcad.com/standards/mini-servo/mg90s-servo | mg90s-kernelcad.html, 8fd5fcb35c9c |
| S28 | ISO 4762 M3 socket head: dk 5.5, k 3.0, key 2.5 (table 1) | https://baouch.fr/telechargements/en/socket-head-cap-screw-dimensions-chart.pdf | iso4762-baouch.pdf, 4394e118efde |
| S29 | US index card 4 x 6 in = 101.6 x 152.4 mm; ISO A6 = 105 x 148 mm | https://en.wikipedia.org/wiki/Index_card ; https://en.wikipedia.org/wiki/ISO_216 | index-card-sizes-wikipedia.html, ac3a6946ca6a ; iso216-paper-sizes-wikipedia.html, 2c88399cb6a0 |
| S30 | 3x4 membrane keypad (Adafruit 419): 70 x 77 x 1 mm, cable + connector 85 mm, 7-pin 0.1 in connector, adhesive back | Adafruit product sheet, https://media.digikey.com/pdf/Data%20Sheets/Adafruit%20PDFs/419_Web.pdf | adafruit-419-keypad.pdf, b21572394394 |
| S30a | Generic 3x4 membrane keypad: pad 69.2 x 76.9 x 0.8 mm, cable 86 mm incl. connector, Dupont 7 pins, contact bounce <= 5 ms, 35 V 100 mA | https://38-3d.co.uk/collections/electronic-components-connectivity/products/3x4-membrane-keypad | keypad-3x4-38-3d.html, 4b2de5ba609b |
| S30b | Keypad pinout (PID 419): pins 1-4 = R1-R4, pins 5-7 = C1-C3, counted left to right with the keys facing you and the tail at the bottom | https://learn.adafruit.com/matrix-keypad/pinouts (picture https://cdn-learn.adafruit.com/assets/assets/000/089/977/medium800/raspberry_pi_PID419_Pinout.jpg) | adafruit-matrix-keypad-pinouts.html, 10a16a050b80 ; adafruit-419-pinout.jpg, 3650e734d1b3 |
| S31 | 5-port lever wire connector (AliExpress pick): 26.4 mm across the ports, 21.8 mm in the wire direction, 14.4 mm high; wire entries on the long side, levers on top (seller drawing in the listing photos; added on the package card) | AliExpress listing 3256812492727153, photo 4 (https://www.aliexpress.com/item/3256812492727153.html) | lever-5port-listing-drawing.jpg, 08f7a0fbaee4 |
| S31a | 5-port lever wire connector (Amazon pick): 29.9 mm across the ports, 17.7 mm in the wire direction, 9.9 mm high (seller drawing, photo 3); the CAD stand-in is the envelope of S31 and S31a, 29.9 x 21.8 x 14.4 | https://www.amazon.com/dp/B0F9X82NMF | lever-5port-amazon-B0F9X82NMF-photos.jpg, aae6caa0aa01 |

Assumed, not from a maker drawing (marked ASSUMED in `cad/params.py`, listed in `docs/risks.md`): MG90S main-case
top (22.7 mm), ear hole spacing (27.5 mm, scaled from S27a) and ear hole diameter (2.0 mm); the single-arm horn's
shape, hub (7 mm, 5 mm tall), arm thickness (1.6), tip radius (16 mm) and the two screw radii used (9 and 13 mm); the
servo M2 screw heads (3.8 x 1.4); the ESP32 module and USB-C receptacle envelopes and the 2.5 mm pin tails; the DC jack
panel hole (12 mm, DC-022 style) and body; the rocker body; the capacitor
size; the keypad tail width (20 mm); the marker (10 mm barrel, 140 mm long); the card thickness (0.25 mm); bought-part
masses other than the servo and the keypad.
