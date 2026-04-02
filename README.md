# Pothole-in-One  

A hardware + cloud workflow for reporting potholes to the NYC DOT instantly from your car dashboard using a single button press.

Instead of remembering locations and filling out long NYC DOT forms later, this project captures GPS coordinates in real time and automates the entire reporting process using LoRaWAN and an agentic browser API.

---

This project combines:

- **Heltec ESP32 LoRa v3 board** to transmit GPS coordinates over LoRaWAN
- **HiLetGo GY-NEO6MV2 GPS module** for location capture
- **The Things Network** to receive LoRa uplinks and trigger remote webhooks
- **Anchor Browser**'s agentic AI to submit the pothole request via the [NYC DOT webform](https://a841-dotvweb01.nyc.gov/potholeformph/ViewController/CreateComplaint.aspx).
- **ntfy.sh** for confirmation notifications

Rough flow: Press a button on your dash → GPS location is sent over LoRa → address is resolved and sent to the agentic remote browser → DOT form is submitted → you get notified → pothole gets filled.

---

## Why?

The NYC DOT is surprisingly fast at fixing potholes, if you report them. But who's going to fill out their long form while driving? 

---

Learn more at [thingswemake.com/pothole-in-one/]().