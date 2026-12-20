Gesture Rover, ESP code (Arduino IDE)

F1_glove_final/F1_glove_final.ino
  Board: the glove (ACEBOTT QD023, ESP32). Board setting: ESP32 Dev Module.
  Sends to the rover NodeMCU, MAC 8C:AA:B5:0F:52:92, ESP-NOW channel 1.
  Steering: turn when the hand rolls past 20 degrees, back to centre inside 12.

F2_rover_bridge_nodemcu/F2_rover_bridge_nodemcu.ino
  Board: the NodeMCU on the rover (ESP8266). Board setting: NodeMCU 1.0 (ESP-12E Module).
  Receives the glove packets and sends 5-byte frames out of D4 to Nucleo D2 at 115200.
  Unplug the rover wires from the NodeMCU before uploading.
