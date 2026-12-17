# R24BBD1-example
Example code for R24BBD1 mmWave radar sensor, connected to XIAO esp32-c3 


Sensor manual is available [https://files.seeedstudio.com/wiki/mmWave-radar/MR24BSD1_User_Manual.pdf]

## Wi-Fi provisioning

The device uses the [esp32-provisioning](https://github.com/Robot-Programming/esp32-provisioning)
`wifi_provisioning` component, pulled in via the IDF Component Manager
(`main/idf_component.yml`). On boot it tries to connect using Wi-Fi
credentials stored in NVS; if none are set, or the connection keeps failing,
it starts an open AP named `MR24BSD1-Setup` with a captive portal so new
credentials can be entered from a phone or PC. The device reboots once new
credentials are submitted.
