<div align="center">
    <h1>SPL-Meter</h1>
</div>

Sound Pressure Level meter firmware for an ESP-based board with an MS5611 sensor and SH1106 OLED.

## First-time setup

1. Flash `SPL-Meter.ino` to your board and power it on.
2. Connect your phone or computer to the device access point:
    - SSID: `SPL-Meter`
    - Password: `password`
3. The WiFiManager portal should open automatically.
4. Enter your local Wi-Fi credentials and save.

## Button controls

- Single click: navigate through menu tabs.
- Double click on `Config` or `Measure`: enter the selected tab, then double click again to go back to the menu.
- Double click on `Reboot` or `Format`: run the action immediately.

## Connect after Wi-Fi setup

After local Wi-Fi is configured and connected:

1. Open the `Config` tab on the device.
2. Check the local IP address shown on screen.
3. From a phone/computer connected to the same Wi-Fi network, open that IP in a browser.

## Change default AP credentials later

You can change the access point SSID and password in the WiFiManager portal fields:

- `Access Point SSID`
- `Access Point Password`

## OTA update

This device is capable of OTA (Over-the-Air) firmware updates.
When the WiFiManager config portal is active, use the `Update` page to upload new firmware over Wi-Fi.
