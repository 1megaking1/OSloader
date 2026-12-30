# OSloader

Motor controller firmware for the open source mag loader: an Arduino Nano that drives the loader's
stepper motor through a TMC2209 driver, with a 16x2 LCD, a rotary encoder and a start button.

- The sketch: [`NerfMagLoader/NerfMagLoader.ino`](NerfMagLoader/NerfMagLoader.ino)
- Wiring, driver jumpers, settings and how it behaves: [`NerfMagLoader/README.md`](NerfMagLoader/README.md)

To flash it, open the sketch in the Arduino IDE, install `LiquidCrystal_I2C` from the Library Manager,
pick Arduino Nano as the board, and upload.
