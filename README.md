# Presence-Detection
A way to detect if there is a living being in the room using wifi signal disturbances to trigger devices.
ESP32-S3 WiFi CSI presence sensor -> light (or any other device you want to automate), with 433 MHz RF remote for sleep mode.
# Setup:
 the ESP8266 "CSI-Sensor" transmitter sits on the other side of the room. This S3
 joins its hotspot and pings it 50x/s; every reply gives a CSI reading (how the WiFi
 signal crossed the room). People change that signal.

 the csi-transmitter-esp8266 is for the esp32 that's gonna give us the wifi that we're gonna use (you can connect it to you're home router, but it wont be as precise as this setup), and the esp32-csi-idf for the main esp32-s3 board  
 
 Two detectors:
   * Motion   - fast fluctuation of the subcarrier amplitudes (walking, moving).
   * Breathing - a slow regular 0.15-0.5 Hz wave (9-30 breaths/min) in the last 20 s,
                 found with a small DFT. Keeps the light on for someone sitting still.
 Smart timer: light goes off 100 s after the last sign of a person; if the room has
 been busy (movement in 4 of the last 10 minutes) it waits 5 min instead.
# Instructions: 
 BOOT button:  short press = calibrate room (10 s to leave, 30 s scan)
               hold 3 s    = learn RF remote
               
 LED: green = light on | red blink = needs calibration | orange blink = leave now |
      orange = scanning | green blinks = done | red blinks = calibration failed |
      
 Serial (UART port) commands: c=calibrate l=learn s=sleep v=verbose t \<v\> b \<v\> d \<sec\> 
