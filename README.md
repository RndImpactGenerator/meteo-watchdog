# meteo-watchdog

Метеостанция и автоматическая перезагрузка роутера при потере связи на ESP8266 (esp12) и BME280. Работает с любым роутером с Wi‑Fi 2,4 ГГц; пошаговая настройка в руководстве приведена на примере Keenetic (включая опциональный удалённый доступ через KeenDNS).

## Что умеет

- Следит за Wi-Fi и интернетом, при долгом простое перезагружает роутер импульсом 12 сек.
- Измеряет температуру, давление (мм рт. ст.) и влажность через BME280.
- Показывает графики за 7 дней и журнал событий за 7 суток (страница `/`).
- Хранит `/help` — руководство пользователя (файл `data/manual.html`).

## Прототип

<p align="center">
  <img src="images/photo.jpg" width="600" alt="Фото устройства">
</p>

## Панель загрузки (режим точки доступа)

<p align="center">
  <img src="images/start_vebpanel.jpg" width="600" alt="Панель загрузки (режим точки доступа)">
</p>

## Основной экран

<p align="center">
  <img src="images/main_vebpanel.jpg" width="600" alt="Основной экран">
</p>

## Руководство
- Хранит `/help` — [руководство пользователя](data/manual.html) (`data/manual.html`).

<p align="center">
  <img src="images/manual_vebpanel.jpg" width="600" alt="Руководство">
</p>

## Пины (ESP8266)

| Функция | Пин |
|---|---|
| Реле | GPIO4 |
| Светодиод 1 | GPIO2 |
| Светодиод 2 | GPIO12 |
| Кнопка | GPIO5 |
| I²C SDA (BME280) | GPIO14 |
| I²C SCL (BME280) | GPIO13 |

## Прошивка

1. Открыть `meteo-watchdog.ino` в Arduino IDE.
2. Плата: **NodeMCU 1.0 (ESP-12E Module)** или любая совместимая с ESP8266.
3. Установить библиотеки: `ESP8266WiFi`, `ESP8266WebServer`, `NTPClient`, `Adafruit BME280 Library`, `Ticker`.
4. Залить скетч (обычная загрузка).
5. Залить LittleFS: `Ctrl+Shift+P` → **Upload LittleFS to Pico/ESP8266/ESP32** (нужно только чтобы работала страница `/help`).

## Лицензия

MIT — см. [LICENSE](LICENSE).  
Руководство пользователя — `data/manual.html` (отдаётся на `/help`).
