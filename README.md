# Byte & Bite: IoT smart restaurant

Hala Arafat · Halimeh Daas · Fatema Sarwa
University of Sharjah, IoT course, supervised by Dr. Bassel Soudan

A miniature smart restaurant on its own local network: QR-code table ordering, a kitchen touchscreen, an operator dashboard and an Autonomous Waiter Vehicle (AWV), all connected through one ESP32 gateway with AES-128-GCM encrypted MQTT.

## Demo video
Watch one full delivery on the real system: https://drive.google.com/file/d/1IBiBf91T6ef-rrPfRNpFEDTPnOMYIGc3/view?usp=sharing (also on the website's Demo video page).

## Website
Open `index.html` (or the GitHub Pages link) for the demo video, the presentation, the AWV build, the wiring diagrams, interface previews and the code.

## Code (`code/`)
| Folder | Board | What it does |
|---|---|---|
| `AWV/` | ESP32 on the vehicle | driving, sensors, RFID stops, load cell, safety, staff test page |
| `Gateway/` | ESP32 gateway | Wi-Fi access point, MQTT broker, order manager, web pages |
| `Kitchen_Display/` | ESP32 touch display | the cook's interface |

Each folder is one Arduino sketch. `secure_mqtt.h` must be identical on all three.
Passwords and the encryption key are placeholders: set your own before uploading.

---
Designed and built by our team: the system, hardware, wiring and every page, tested and tuned on the real AWV, with AI assistance for writing the code.
