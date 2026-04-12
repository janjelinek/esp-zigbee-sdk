| Supported Targets | ESP32-H2 |
| ----------------- | -------- |

# Air Quality Sensor Example

Projekt je připravený pro stejné ESP32-H2 jako `mouse_trap_senzor`, ale místo spínače používá kombinovaný modul `ENS160 + AHT21`. Do Home Assistantu přes Zigbee posílá:

- teplotu
- relativní vlhkost
- eCO2
- TVOC

Současně rozsvěcí 3 LED podle kvality vzduchu:

- zelená = dobrý vzduch
- žlutá = zhoršený vzduch
- červená = špatný vzduch

## Nový projekt

Nová složka projektu je:

- `air_quality_sensor`

Hlavní zdroják je:

- `air_quality_sensor/main/esp_zb_air_quality.c`

## Zapojení ENS160 + AHT21 modulu

Modul má piny `VN`, `3V3`, `GND`, `SCL`, `SDA`, `ADD`, `CS`, `NT`.

Pro tento projekt počítám s I2C režimem:

- `3V3` -> `3V3` na ESP32-H2
- `GND` -> `GND`
- `SCL` -> `GPIO5`
- `SDA` -> `GPIO4`
- `CS` -> `3V3`
- `ADD` -> `GND`
- `NT` -> nechat nezapojené
- `VN` -> nechat nezapojené

Poznámky:

- `CS` musí být v I2C režimu v log. 1, proto ho připoj na `3V3`.
- `ADD` volí I2C adresu ENS160. V projektu je nastavená adresa `0x53`. Když by scan ukázal jinou adresu, změň `ENS160_I2C_ADDR` v [esp_zb_air_quality.c](/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor/main/esp_zb_air_quality.c).
- `VN` bývá na těchto modulech vstup napájení přes onboard regulátor. Když používáš přímo `3V3`, `VN` už nepřipojuj.
- `NT` je interrupt pin ENS160, v tomto projektu se nepoužívá.

## Zapojení LED

Výchozí piny v projektu:

- zelená LED -> `GPIO1`
- žlutá LED -> `GPIO2`
- červená LED -> `GPIO3`

Doporučení:

- každou LED připojit přes rezistor `220-470 ohm`
- anoda LED -> GPIO přes rezistor
- katoda LED -> GND

Pokud má tvoje deska jiné volné GPIO, změň jen konstanty `LED_GREEN_GPIO`, `LED_YELLOW_GPIO`, `LED_RED_GPIO` v [esp_zb_air_quality.c](/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor/main/esp_zb_air_quality.c).

## Co projekt dělá

- AHT21 měří teplotu a vlhkost.
- Tyto hodnoty se předávají do ENS160 jako kompenzace.
- ENS160 vrací `AQI`, `TVOC` a `eCO2`.
- Zigbee endpoint `1` publikuje:
  - `Temperature Measurement`
  - `Relative Humidity Measurement`
  - `Carbon Dioxide Measurement`
- Zigbee endpoint `2` publikuje `TVOC` jako `Analog Input`.

## Home Assistant

V Home Assistantu by ses měl dostat minimálně k entitám pro:

- teplotu
- vlhkost
- CO2

`TVOC` je vystavené přes `Analog Input`, protože to bývá v Zigbee/HA praktičtější než vendor-specific řešení. Podoba entity záleží na použité Zigbee integraci (`ZHA`, `Zigbee2MQTT`).

## Konfigurace projektu

Před buildem:

1. Nastav target: `idf.py set-target esp32h2`
2. V `idf.py menuconfig` nastav `Component config -> Zigbee -> ZB_ED_ROLE`

Doporučené mazání flash před prvním nahráním:

- `idf.py -p PORT erase-flash`

Build a flash:

- `idf.py -p PORT flash monitor`

## Důležité konstanty

V [esp_zb_air_quality.c](/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor/main/esp_zb_air_quality.c) můžeš snadno měnit:

- I2C piny
- LED piny
- periodu měření `SENSOR_POLL_INTERVAL_MS`
- Zigbee endpointy
- práh LED signalizace v `update_air_quality_leds()`

## Párování a factory reset

Stejně jako u původního projektu je tam tlačítko pro factory reset:

- `PAIRING_GPIO = GPIO10`
- podržení 3 sekundy vyvolá `esp_zb_factory_reset()`
