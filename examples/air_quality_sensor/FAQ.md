# FAQ

Krátký tahák k projektu `air_quality_sensor`.

## `idf.py` hlásí `"cmake" must be available on the PATH`

ESP-IDF prostředí se sice načetlo, ale v `~/.espressif/tools` chybí `cmake` a `ninja`.

Postup:

```zsh
cd /Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-idf
python3 tools/idf_tools.py install cmake ninja
source export.sh
```

Ověření:

```zsh
which cmake
which ninja
which idf.py
```

Pak znovu build/flash:

```zsh
cd /Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor
idf.py -p /dev/cu.usbmodemXXXX flash monitor
```

## `export.sh` nebo `idf.py build` hlásí chybějící Python env `idf5.3_py3.9_env`

Je to stará reference na už neexistující ESP-IDF Python environment.

Oprava:

```zsh
cd /Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-idf
python3 tools/idf_tools.py install-python-env --reinstall
source export.sh
```

## Jak správně načíst ESP-IDF prostředí

Z workspace:

```zsh
cd /Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples
source ../../../custom_zigbee/esp-idf/export.sh
cd air_quality_sensor
```

## Jak poznám, že Zigbee a senzory opravdu běží

V monitoru hledej:

- `Device started in non factory-reset mode`
- `I2C device detected at 0x38`
- `I2C device detected at 0x52`
- `Using ENS160 I2C address 0x52`
- `T=... C RH=... % eCO2=... ppm TVOC=... ppb AQI=...`

Pokud tam tohle je, firmware čidlo skutečně měří a problém je případně už jen v HA/Zigbee2MQTT.

## V logu je `No I2C devices detected on SDA=4 SCL=5`

To je hardware problém, ne Zigbee problém.

Zkontroluj:

- napájení modulu
- `GND`
- `SDA`/`SCL`
- stav `CS`
- jestli modul po zapojení nepřehřívá ESP

Pokud není vidět ani `0x38`, nekomunikuje celý modul.

## ENS160 se nedetekuje, ale AHT21 ano

Typicky uvidíš:

- `I2C device detected at 0x38`
- `ENS160 not detected at 0x52 or 0x53`

To znamená:

- AHT21 část žije
- ENS160 část nekomunikuje

Nejčastější příčiny:

- problém s `CS`
- problém s `ADD`
- vadný breakout modul

Poznámka z ladění: jeden kus modulu se pravděpodobně poškodil zapojením kolem `CS`, zatímco nový kus na stejném firmware fungoval.

## Jak napájet modul `ENS160 + AHT21`

Moduly z různých obchodů nejsou úplně konzistentní.

Ověřený praktický stav:

- některé kusy fungují lépe s napájením přes `VN`
- `CS` nesmí způsobovat přehřívání
- pokud `CS` natvrdo na `3V3` začne topit ESP nebo zmizí USB, je to špatně

Bezpečnější testovací varianta:

- `ESP 3V3 -> modul VN`
- `ESP GND -> modul GND`
- `GPIO5 -> SCL`
- `GPIO4 -> SDA`
- `ADD -> GND`
- `CS -> 3V3` přes rezistor

Po úplném odpojení a znovupřipojení napájení sleduj, jestli naskočí `0x52`.

## Přes USB to funguje jen někdy a ESP se odpojuje

To bývá:

- breadboard kontakt
- napájecí problém
- brownout
- problém kolem `CS`

V logu bývá:

- `Brownout detector was triggered`

To je elektrický problém, ne chyba Zigbee kódu.

## Zařízení se v HA páruje jako starý `mouse trap`

To je starý Zigbee stav nebo starý converter v Zigbee2MQTT.

Udělaj:

1. smazat staré zařízení v HA/Zigbee2MQTT
2. `idf.py -p PORT erase-flash`
3. znovu flashnout
4. znovu spárovat

## V HA chodí jen `co2`, ale `temperature`/`humidity`/`tvoc` jsou `null`

Historicky to bylo způsobené špatně nastaveným Zigbee reporting direction.

Ve firmware je správně:

- `ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI`

Současně:

- `co2` má navíc ruční report na coordinator
- `temperature` a `humidity` jedou standardním reportingem
- `tvoc` je na endpointu 2 jako `Analog Input`

Pokud `co2` chodí a ostatní ne:

1. ověř, že v monitoru jsou skutečná měření
2. restartuj Zigbee2MQTT
3. znovu načti external converter
4. případně zařízení znovu spáruj

## Kde je Zigbee2MQTT converter pro tento projekt

Lokálně v repo:

- `/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor/zigbee2mqtt/ens160_aq.mjs`

V HA patří do:

- `/config/zigbee2mqtt/external_converters/ens160_aq.mjs`

Po úpravě converteru restartuj Zigbee2MQTT addon.

## `tvoc` v HA pořád nechodí

Aktuální stav:

- firmware `TVOC` měří
- v logu je vidět `TVOC=... ppb`
- `TVOC` je publikované jako `Analog Input` na endpointu 2

Tohle je teď spíš Zigbee2MQTT kompatibilita než problém měření.

## Teplota nesedí

Na desce je kalibrační offset.

Aktuálně ve firmware:

- `TEMPERATURE_OFFSET_C = -3.7f`

Když bude třeba, uprav v:

- `/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/air_quality_sensor/main/esp_zb_air_quality.c`

Příklad:

- log ukazuje `18.7`
- referenční teploměr vedle ukazuje `22.3`
- je potřeba přidat cca `+3.6 C`

## Zařízení se připojí jen blízko coordinatoru

Ne každé Zigbee zařízení umí routovat.

Pokud jsou poblíž jen bateriová zařízení, bývají to `EndDevice`, ne `Router`.

Řešení:

- přidat do místnosti skutečný Zigbee router
- nebo použít Zigbee extender
- zařízení párovat ideálně tam, kde bude pak trvale umístěné
