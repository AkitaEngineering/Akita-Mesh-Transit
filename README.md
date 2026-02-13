# Akita-Mesh-Transit
Akita Mesh Transit is an open-source bus-tracking system built for small fleets, campuses, and low-infrastructure deployments. It provides distributed *bus node* firmware (GPS + Meshtastic) and a *base station* (display + ETA logic) that communicate over Meshtastic / LoRa.

---

## Quick start — build & run ⚡
- Build the Base Station (default target):

  `pio run -e base_station`

- Build the Bus Node firmware:

  `pio run -e bus_node`

- Upload SPIFFS (copy files from `data/` to device filesystem):

  `pio run -e <env> --target buildfs`
  `pio run -e <env> --target uploadfs`

  Replace `<env>` with `base_station` or `bus_node`.

- Serial monitor (example):

  `pio device monitor -e bus_node -p COM3 -b 115200`

> Note: `pio run` without `-e` builds the `base_station` environment by default. Use `-e bus_node` to build the bus firmware.

---

## Configuration files (SPIFFS) 🔧
Files live in the `data/` directory and are copied to SPIFFS during `uploadfs`:

- `config.json` — Base station settings (`station_id`, `known_bus_ids`, ...)
- `config_bus.json` — Bus node settings (`bus_id`, `geofences`, `enable_ble_advertising`, optional UART pins)
- `eta_table.json` — ETA routing table used by the base station

Example templates are provided: `data/example_config.json`, `data/example_config_bus.json`, `data/example_eta_table.json`. Copy/edit them to `data/config*.json` before uploading.

### Important: auto-generated IDs
- If `bus_id` or `station_id` is missing or left as a placeholder, firmware auto-generates a deterministic ID from the device MAC and persists it to SPIFFS. This makes a device usable out-of-the-box; you can later edit the saved config and re-upload.

---

## Optional UART pin overrides
If your board uses non-default UART pins for GPS or Meshtastic, set these keys in `config_bus.json` or `config.json`:

```json
{
  "bus_id": "B123ABC",
  "gps_rx_pin": -1,
  "gps_tx_pin": -1,
  "meshtastic_rx_pin": -1,
  "meshtastic_tx_pin": -1,
  "oled_sda_pin": 17,
  "oled_scl_pin": 18,
  "enable_ble_advertising": true,
  "geofences": [ /* ... */ ]
}
```

Use `-1` to keep the board defaults.

---

## Meshtastic / Serial API notes 📡
- Firmware uses `Serial1` (UART1) for Meshtastic at `115200` by default.
- The code attempts to be compatible with multiple Meshtastic Serial-API variants (it sends both common `text` and `send.payload` styles and issues multiple `get_my_node_info` variants).
- Always verify the actual JSON exchanged by opening the serial monitor and adjust your Meshtastic firmware/config if necessary.

---

## Testing & verification ✅
- After upload, open the serial monitor; look for these startup messages:
  - Bus node: "Bus Node: Mounting SPIFFS..." and "Akita Bus Node ID: Bxxxxx Initializing"
  - Base station: "Mounting SPIFFS..." and "Akita Base Station ID: <n> Initializing"
- Check that generated IDs were written to SPIFFS (edit `config*.json` in `data/` and re-upload if you want a custom ID).
- Use BLE scanning on the base station and watch for `!BUS:` messages from bus nodes in the serial log.

---

## Troubleshooting & tips ⚠️
- Build errors: verify PlatformIO packages and `board` in `platformio.ini` fit your hardware.
- SPIFFS mount fails: reformat SPIFFS (the code attempts to format on mount failure) and re-upload `data/` files.
- Meshtastic communication problems: confirm UART wiring/baud and the Meshtastic firmware Serial API version.

---

## Contributing
- This repo contains two firmware targets under `src/`:
  - `src/base_station/` — base station app
  - `src/bus_node/` — bus node app

To build a single target use `pio run -e base_station` or `pio run -e bus_node`.

---

If you want, I can add a troubleshooting checklist or example `config_bus.json` snippets to this README.
