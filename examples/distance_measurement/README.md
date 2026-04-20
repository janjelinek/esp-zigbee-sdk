| Supported Targets | ESP32-H2 |
| ----------------- | -------- |

# Distance Measurement

První krok pro nový projekt s `ESP32-H2` a `I26_TOF400C-VL53L1`. Tahle verze ještě nedělá Zigbee ani Home Assistant integraci. Jen inicializuje `VL53L1X`, spustí kontinuální měření a vypisuje výsledky do konzole přes `idf.py monitor`.

## Co projekt dělá

- inicializuje I2C na `GPIO4` a `GPIO5`
- nahraje základní konfiguraci `VL53L1X`
- spustí long-distance režim
- periodicky vypisuje:
  - vzdálenost v `mm`
  - stav měření
  - sílu signálu
  - ambient rate
  - počet aktivních SPAD

## Zapojení

Výchozí piny v projektu:

- `SDA` -> `GPIO4`
- `SCL` -> `GPIO5`
- `VCC` -> `3V3`
- `GND` -> `GND`

Volitelné:

- `XSHUT` není ve výchozím nastavení použitý
- `GPIO1/INT` není potřeba, projekt polluje registr přes I2C

Pokud budeš chtít používat `XSHUT`, změň `VL53L1X_XSHUT_GPIO` v [distance_measurement_main.c](/Users/janjelinek/Documents/projekty/HA/custom_zigbee/esp-zigbee-sdk/examples/distance_measurement/main/distance_measurement_main.c).

## Build a flash

1. `idf.py set-target esp32h2`
2. `idf.py -p PORT build`
3. `idf.py -p PORT flash monitor`

Projekt je nastavený tak, aby na `ESP32-H2` používal jako hlavní konzoli `USB Serial/JTAG`.
Pokud po resetu monitor hlásí chybu typu `Device not configured`, bývá to většinou problém USB spojení nebo enumerace zařízení, ne chyba samotného VL53L1X.

Spouštěj z adresáře:

- `distance_measurement`

## Očekávaný log

Po startu bys měl vidět něco ve stylu:

```text
I (...) DISTANCE_MEAS: VL53L1X sensor ID: 0xEEAC
I (...) DISTANCE_MEAS: Continuous ranging started
I (...) DISTANCE_MEAS: distance=734 mm status=valid(0) signal=1824 kcps ambient=96 kcps spads=128
```

## Další krok

Jakmile ověříme, že čidlo na tomhle modulu měří dostatečně stabilně a přesně, navážeme Zigbee/HA integrací podobně jako v `air_quality_sensor`.
